{
  description = "K2-OpenKlipper declarative build, cross-compilation, hardening, and deployment flake";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs = { self, nixpkgs, rust-overlay }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" ];
      forAllSystems = f:
        nixpkgs.lib.genAttrs systems (system:
          f (import nixpkgs {
            inherit system;
            overlays = [ (import rust-overlay) ];
          }));

      # Native static ARMv7 musl helper binaries built from their own crates:
      #   k2pa     -> <bundle>/k2pa/k2pa          (PA calibration math, no NumPy in klippy)
      #   k2busd   -> <bundle>/k2busd/k2busd      (RS485 motor-bus daemon on /dev/ttyS5)
      #   k2relay  -> <bundle>/host/k2/k2relay    (External Host USB-gadget <-> UART relay)
      #   k2vision -> <bundle>/k2vision/k2vision  (Nozzle-camera capture & optical calibration)
      k2NativeCrates = [ "k2pa" "k2busd" "k2relay" "k2vision" ];

      mkHelpers = pkgs:
        let
          pythonTestEnv = pkgs.python3.withPackages (ps: [
            ps.cffi
            ps.pillow
            ps.jinja2
            ps.pyserial
            ps.numpy
          ]);

          # Shared Rust toolchain with host compiler + prebuilt armv7-unknown-linux-musleabihf
          # rust-std via rust-overlay, statically linked with zig cc (zero glibc / OpenSSL deps).
          rustToolchain = pkgs.rust-bin.stable.latest.default.override {
            targets = [ "armv7-unknown-linux-musleabihf" ];
          };
          rustPlatform = pkgs.makeRustPlatform {
            cargo = rustToolchain;
            rustc = rustToolchain;
          };

          zigArmMuslCc = pkgs.writeShellScriptBin "zig-arm-musl-cc" ''
            export ZIG_GLOBAL_CACHE_DIR="''${TMPDIR:-/tmp}/zig-global"
            export ZIG_LOCAL_CACHE_DIR="''${TMPDIR:-/tmp}/zig-local"
            args=()
            for a in "$@"; do
              case "$a" in
                --target=*|-march=*) ;;
                *) args+=("$a") ;;
              esac
            done
            exec ${pkgs.zig}/bin/zig cc -target arm-linux-musleabihf -mcpu=cortex_a7 "''${args[@]}"
          '';
          zigArmMuslCxx = pkgs.writeShellScriptBin "zig-arm-musl-cxx" ''
            export ZIG_GLOBAL_CACHE_DIR="''${TMPDIR:-/tmp}/zig-global"
            export ZIG_LOCAL_CACHE_DIR="''${TMPDIR:-/tmp}/zig-local"
            args=()
            for a in "$@"; do
              case "$a" in
                --target=*|-march=*) ;;
                *) args+=("$a") ;;
              esac
            done
            exec ${pkgs.zig}/bin/zig c++ -target arm-linux-musleabihf -mcpu=cortex_a7 "''${args[@]}"
          '';
          zigArmMuslAr = pkgs.writeShellScriptBin "zig-arm-musl-ar" ''
            exec ${pkgs.zig}/bin/zig ar "$@"
          '';

          mkK2RustSrc = { srcRoot, includeTests ? false }:
            pkgs.lib.fileset.toSource {
              root = srcRoot;
              fileset = pkgs.lib.fileset.unions (
                [
                  (srcRoot + "/Cargo.toml")
                  (srcRoot + "/Cargo.lock")
                  (srcRoot + "/src")
                  (pkgs.lib.fileset.maybeMissing (srcRoot + "/build.rs"))
                ]
                ++ pkgs.lib.optionals includeTests [
                  (pkgs.lib.fileset.maybeMissing (srcRoot + "/tests"))
                ]
              );
            };

          crateVersion = srcRoot:
            (builtins.fromTOML (builtins.readFile (srcRoot + "/Cargo.toml"))).package.version;

          # Cross-compile a standalone static ARMv7 Cortex-A7 hard-float musl binary.
          mkK2RustBin =
            { pname
            , srcRoot
            , version ? crateVersion srcRoot
            , binName ? pname
            , extraNativeBuildInputs ? [ ]
            }:
            rustPlatform.buildRustPackage {
              inherit pname version;
              src = mkK2RustSrc { inherit srcRoot; includeTests = false; };
              cargoLock.lockFile = srcRoot + "/Cargo.lock";

              nativeBuildInputs = [
                zigArmMuslCc
                zigArmMuslCxx
                zigArmMuslAr
              ] ++ extraNativeBuildInputs;

              dontUseCmakeConfigure = true;
              doCheck = false;

              CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_LINKER = "${zigArmMuslCc}/bin/zig-arm-musl-cc";
              CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_RUSTFLAGS = "-C target-feature=+crt-static -C link-self-contained=no";
              CC_armv7_unknown_linux_musleabihf = "${zigArmMuslCc}/bin/zig-arm-musl-cc";
              CXX_armv7_unknown_linux_musleabihf = "${zigArmMuslCxx}/bin/zig-arm-musl-cxx";
              AR_armv7_unknown_linux_musleabihf = "${zigArmMuslAr}/bin/zig-arm-musl-ar";

              buildPhase = ''
                runHook preBuild
                unset AWS_LC_SYS_USE_SYSTEM
                export HOME="$TMPDIR"
                export ZIG_GLOBAL_CACHE_DIR="$TMPDIR/zig-global"
                export ZIG_LOCAL_CACHE_DIR="$TMPDIR/zig-local"
                cargo build --release --offline --target armv7-unknown-linux-musleabihf
                runHook postBuild
              '';

              installPhase = ''
                runHook preInstall
                install -Dm755 "target/armv7-unknown-linux-musleabihf/release/${binName}" "$out/bin/${binName}"
                runHook postInstall
              '';
            };

          # Run host unit & integration tests (cargo test --offline) for a K2 Rust crate.
          # When installHostBin is true, also builds and installs $out/bin/<binName> for host Python tests.
          mkK2RustUnitTests =
            { pname
            , srcRoot
            , version ? crateVersion srcRoot
            , binName ? pname
            , extraNativeBuildInputs ? [ ]
            , installHostBin ? false
            }:
            rustPlatform.buildRustPackage {
              pname = "${pname}-unit-tests";
              inherit version;
              src = mkK2RustSrc { inherit srcRoot; includeTests = true; };
              cargoLock.lockFile = srcRoot + "/Cargo.lock";
              nativeBuildInputs = extraNativeBuildInputs;
              dontUseCmakeConfigure = true;
              doCheck = false;
              buildPhase = ''
                runHook preBuild
                unset AWS_LC_SYS_USE_SYSTEM
                cargo test --offline
              ${pkgs.lib.optionalString installHostBin "cargo build --offline --bin ${binName}"}
                runHook postBuild
              '';
              installPhase = ''
                runHook preInstall
                ${if installHostBin then ''
                  install -Dm755 "target/debug/${binName}" "$out/bin/${binName}"
                '' else ''
                  touch "$out"
                ''}
                runHook postInstall
              '';
            };

          # Verify ELF32 ARM EABI5 hard-float VFP + 0 NEEDED libs (static musl).
          mkK2ArmMuslAbiCheck = { name, binPath }:
            pkgs.runCommand "k2-${name}-abi" {
              nativeBuildInputs = [ pkgs.python3 pkgs.binutils ];
            } ''
              python3 ${./nix/verify-arm-musl.py} ${binPath}
              touch "$out"
            '';
        in
        {
          inherit
            pythonTestEnv
            rustToolchain
            rustPlatform
            zigArmMuslCc
            zigArmMuslCxx
            zigArmMuslAr
            mkK2RustSrc
            mkK2RustBin
            mkK2RustUnitTests
            mkK2ArmMuslAbiCheck
            ;
        };
    in
    {
      packages = forAllSystems (pkgs:
        let
          helpers = mkHelpers pkgs;

          # Static ARMv7 Cortex-A7 Rust binary for k2cam (V4L2 H.264 -> WebRTC WHEP).
          k2cam = helpers.mkK2RustBin {
            pname = "k2cam";
            version = "0.1.0";
            srcRoot = ./k2cam;
            extraNativeBuildInputs = [ pkgs.cmake pkgs.gnumake ];
          };

          nativeBins = pkgs.lib.genAttrs k2NativeCrates (name:
            helpers.mkK2RustBin {
              pname = name;
              srcRoot = ./. + "/${name}";
            });

          nativeBinFlags = pkgs.lib.concatMapStringsSep " "
            (name: "--${name} ${nativeBins.${name}}/bin/${name}")
            k2NativeCrates;

          # Cross-compile Klipper's chelper/c_helper.so for Allwinner T113
          # (ARMv7-A Cortex-A7 hard-float) pinned to glibc 2.28 (<= K2's glibc 2.29).
          c-helper = pkgs.stdenvNoCC.mkDerivation {
            pname = "k2-klipper-c-helper";
            version = "d7cea5b";
            src = pkgs.lib.fileset.toSource {
              root = ./.;
              fileset = pkgs.lib.fileset.unions [
                (pkgs.lib.fileset.maybeMissing ./upstream/klipper/klippy)
                ./patches/klipper
                ./nix/verify-c-helper.py
              ];
            };

            nativeBuildInputs = [
              pkgs.zig
              pkgs.gnupatch
              pkgs.python3
              pkgs.binutils
            ];

            dontConfigure = true;
            dontStrip = true;
            dontPatchELF = true;

            buildPhase = ''
              runHook preBuild
              if [ ! -f upstream/klipper/klippy/klippy.py ]; then
                echo "ERROR: upstream/klipper submodule missing from flake source." >&2
                echo "Hint: evaluate with '.?submodules=1' (e.g. nix build '.?submodules=1#c-helper')." >&2
                exit 1
              fi

              export HOME="$TMPDIR"
              export ZIG_GLOBAL_CACHE_DIR="$TMPDIR/zig-global"
              export ZIG_LOCAL_CACHE_DIR="$TMPDIR/zig-local"

              cp -r upstream/klipper/klippy "$TMPDIR/klippy"
              chmod -R u+w "$TMPDIR/klippy"
              for pf in patches/klipper/*.patch; do
                [ -f "$pf" ] || continue
                patch -d "$TMPDIR/klippy" -p1 --batch --forward --no-backup-if-mismatch -F 0 -i "$PWD/$pf"
              done

              # Extract SOURCE_FILES directly from patched chelper/__init__.py
              SRCS=$(python3 - "$TMPDIR/klippy/chelper/__init__.py" <<'PY'
              import ast, sys
              tree = ast.parse(open(sys.argv[1]).read())
              for node in tree.body:
                  if isinstance(node, ast.Assign):
                      for t in node.targets:
                          if isinstance(t, ast.Name) and t.id == "SOURCE_FILES":
                              print(" ".join(ast.literal_eval(node.value)))
                              raise SystemExit(0)
              raise SystemExit("SOURCE_FILES not found in chelper/__init__.py")
              PY
              )

              mkdir -p "$TMPDIR/out"
              (
                cd "$TMPDIR/klippy/chelper"
                # shellcheck disable=SC2086
                zig cc \
                  -target arm-linux-gnueabihf.2.28 \
                  -mcpu=cortex_a7 \
                  -Wall -Wno-unknown-attributes -g -O2 -shared -fPIC \
                  $SRCS \
                  -o "$TMPDIR/out/c_helper.so" \
                  -lm -lpthread
              )
              python3 nix/verify-c-helper.py "$TMPDIR/out/c_helper.so"
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              install -Dm755 "$TMPDIR/out/c_helper.so" "$out/lib/c_helper.so"
              runHook postInstall
            '';
          };

          # Build Hark K2 edition of Mainsail from pinned git submodule source.
          mainsail = pkgs.buildNpmPackage {
            pname = "mainsail-hark";
            version = "2.18.2-hark.3";
            src = ./upstream/mainsail;

            nodejs = pkgs.nodejs_22;
            npmDepsHash = "sha256-fQnAVwBME4oJ15sOmZAr4qwxSpA5qqr8zJxEsVVGwSg=";
            npmFlags = [ "--ignore-scripts" ];

            env = {
              CYPRESS_INSTALL_BINARY = "0";
              NODE_OPTIONS = "--max-old-space-size=4096";
            };

            buildPhase = ''
              runHook preBuild
              ./node_modules/.bin/vite build
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              mkdir -p "$out"
              cp -r dist/. "$out/"
              cp ${./system/mainsail-meta/.version} "$out/.version"
              cp ${./system/mainsail-meta/release_info.json} "$out/release_info.json"
              runHook postInstall
            '';
          };

          # Pinned upstream Moonraker v0.9.3 (API 1.4.0, pure Python, runs on
          # stock /usr/share/moonraker-env Python 3.9 without modifying stock
          # /usr/share/moonraker).
          moonraker = pkgs.stdenvNoCC.mkDerivation {
            pname = "moonraker-upstream";
            version = "0.9.3";
            src = pkgs.fetchFromGitHub {
              owner = "Arksine";
              repo = "moonraker";
              rev = "71f9e677b81afcc6b99dd5002f595025c38edc7b";
              hash = "sha256-g6YnDrQqA1ZvSbIjcjCMQqpko3pwe8yfFqSopDGB3Wg=";
            };

            nativeBuildInputs = [
              pkgs.gnupatch
              pkgs.python3
            ];

            dontConfigure = true;
            dontBuild = true;
            dontFixup = true;

            installPhase = ''
              runHook preInstall
              mkdir -p "$out"
              cp -r moonraker "$out/moonraker"
              chmod -R u+w "$out/moonraker"
              for pf in ${./patches/moonraker}/*.patch; do
                [ -f "$pf" ] || continue
                patch -d "$out" -p1 --batch --forward --no-backup-if-mismatch -F 0 -i "$pf"
              done
              printf 'v0.9.3-k2-open\n' > "$out/moonraker/.version"
              python3 -m compileall -q "$out/moonraker"
              find "$out/moonraker" -name '__pycache__' -type d -exec rm -rf {} +
              runHook postInstall
            '';
          };

          mkBundle = { includeTests ? false }:
            pkgs.stdenvNoCC.mkDerivation {
              pname = if includeTests then "k2-openklipper-test-tree" else "k2-openklipper-bundle";
              version = pkgs.lib.strings.trim (builtins.readFile ./VERSION);
              src = self;

              nativeBuildInputs = [
                pkgs.python3
                pkgs.gnupatch
              ];

              dontConfigure = true;
              dontBuild = true;
              dontFixup = true;

              installPhase = ''
                runHook preInstall
                if [ ! -f upstream/klipper/klippy/klippy.py ]; then
                  echo "ERROR: submodules missing from flake source. Use '.?submodules=1'." >&2
                  exit 1
                fi
                python3 tools/assemble.py \
                  --source-root "$PWD" \
                  --out "$out" \
                  --c-helper "${c-helper}/lib/c_helper.so" \
                  --k2cam "${k2cam}/bin/k2cam" \
                  ${pkgs.lib.optionalString (!includeTests) nativeBinFlags} \
                  --mainsail "${mainsail}" \
                  --moonraker "${moonraker}" \
                  ${pkgs.lib.optionalString (!includeTests) "--no-tests"}
                runHook postInstall
              '';
            };

          bundle = mkBundle { includeTests = false; };
          # The test-tree omits the native ARM helpers: host Python tests get
          # host-built binaries via K2PA_BIN / K2BUSD_BIN / K2RELAY_BIN instead.
          test-tree = mkBundle { includeTests = true; };

          # Phase 2: Mainline Linux 6.18 LTS kernel + sun8i-t113i-creality-k2plus.dtb
          # packaged as a stock-compatible Android bootimg v2 (<= 16 MiB).
          kernel-k2plus = import ./nix/kernel-k2plus.nix {
            inherit pkgs;
            dtsFile = ./kernel/sun8i-t113i-creality-k2plus.dts;
            configFragment = ./kernel/k2plus.config;
            mkbootimgScript = ./kernel/mkbootimg.py;
            patchesDir = ./patches/kernel;
          };

          # Phase 3 kernel targeting rootfsA (/dev/mmcblk0p6) so Phase 1 rootfsB stays untouched.
          kernel-k2plus-phase3 = import ./nix/kernel-k2plus.nix {
            inherit pkgs;
            dtsFile = ./kernel/sun8i-t113i-creality-k2plus.dts;
            configFragment = ./kernel/k2plus.config;
            mkbootimgScript = ./kernel/mkbootimg.py;
            patchesDir = ./patches/kernel;
            rootDev = "/dev/mmcblk0p6";
          };

          # Phase 3: Minimal declarative Nix-built ARMv7 zstd SquashFS OS
          # (BusyBox + s6-svscan + Dropbear + nginx + Python 3.12 + K2-OpenKlipper bundle).
          rootfs-k2plus = import ./nix/rootfs-k2plus.nix {
            inherit pkgs bundle;
            osDir = ./os;
            systemBinDir = ./system/bin;
          };

          kernel-k2plus-slotA = kernel-k2plus-phase3;
          kernel-k2plus-slotB = kernel-k2plus;

          # QEMU ARMv7 Cortex-A7 `virt` 6.18 test kernel sharing K2 Plus OS features.
          kernel-qemu-arm = import ./nix/kernel-qemu-arm.nix {
            inherit pkgs;
          };
        in
        {
          inherit
            c-helper
            k2cam
            mainsail
            moonraker
            bundle
            test-tree
            kernel-k2plus
            kernel-k2plus-phase3
            kernel-k2plus-slotA
            kernel-k2plus-slotB
            rootfs-k2plus
            kernel-qemu-arm
            ;
          default = bundle;
        } // nativeBins
      );

      checks = forAllSystems (pkgs:
        let
          packages = self.packages.${pkgs.stdenv.hostPlatform.system};
          helpers = mkHelpers pkgs;

          # cargo test --offline per crate; also installs a host-built binary
          # used by the Python suite (unit-tests) via K2*_BIN env vars.
          nativeUnitTests = pkgs.lib.genAttrs k2NativeCrates (name:
            helpers.mkK2RustUnitTests {
              pname = name;
              srcRoot = ./. + "/${name}";
              installHostBin = true;
            });

          nativeChecks = pkgs.lib.listToAttrs (pkgs.lib.concatMap
            (name: [
              { name = "${name}-unit-tests"; value = nativeUnitTests.${name}; }
              {
                name = "${name}-abi";
                value = helpers.mkK2ArmMuslAbiCheck {
                  inherit name;
                  binPath = "${packages.${name}}/bin/${name}";
                };
              }
            ])
            k2NativeCrates);

          hostBinEnv = pkgs.lib.listToAttrs (map
            (name: {
              name = "${pkgs.lib.toUpper name}_BIN";
              value = "${nativeUnitTests.${name}}/bin/${name}";
            })
            k2NativeCrates);

          # Bundle-relative paths that install.sh / start.sh / Klipper extras rely on.
          bundleLayout = [
            "k2cam/k2cam"
            "k2pa/k2pa"
            "k2busd/k2busd"
            "k2vision/k2vision"
            "host/k2/k2relay"
            "system/k2cam.init"
            "system/k2busd.init"
            "system/bin/sudo"
            "system/bin/systemctl"
            "system/bin/shutdown"
            "system/bin/systemd-detect-virt"
            "moonraker/moonraker/moonraker.py"
            "host/k2/start.sh"
            "host/k2/relay.py"
          ];
        in
        nativeChecks // {
          k2cam-unit-tests = helpers.mkK2RustUnitTests {
            pname = "k2cam";
            version = "0.1.0";
            srcRoot = ./k2cam;
            extraNativeBuildInputs = [ pkgs.cmake pkgs.gnumake ];
          };

          k2cam-abi = helpers.mkK2ArmMuslAbiCheck {
            name = "k2cam";
            binPath = "${packages.k2cam}/bin/k2cam";
          };

          unit-tests = pkgs.runCommand "k2-openklipper-unit-tests" ({
            nativeBuildInputs = [ helpers.pythonTestEnv pkgs.bash ];
          } // hostBinEnv) ''
            cp -r ${packages.test-tree} "$TMPDIR/tree"
            chmod -R u+w "$TMPDIR/tree"
            cd "$TMPDIR/tree"
            python3 -m unittest discover -s tests -v
            touch "$out"
          '';

          bundle-layout = pkgs.runCommand "k2-bundle-layout" {} ''
            for f in ${pkgs.lib.concatStringsSep " " bundleLayout}; do
              if [ ! -f "${packages.bundle}/$f" ]; then
                echo "FAIL: bundle/$f missing" >&2
                exit 1
              fi
              if [ ! -x "${packages.bundle}/$f" ] && [ "$f" != host/k2/relay.py ]; then
                echo "FAIL: bundle/$f is not executable" >&2
                exit 1
              fi
            done
            touch "$out"
          '';

          c-helper-abi = pkgs.runCommand "k2-klipper-c-helper-abi" {
            nativeBuildInputs = [ pkgs.python3 pkgs.binutils ];
          } ''
            python3 ${./nix/verify-c-helper.py} ${packages.c-helper}/lib/c_helper.so
            touch "$out"
          '';

          k2plus-cfg-sync = pkgs.runCommand "k2plus-cfg-sync" {
            nativeBuildInputs = [ pkgs.python3 pkgs.diffutils ];
          } ''
            mkdir -p "$TMPDIR/repo/config" "$TMPDIR/repo/tools/k2plus"
            cp ${./config/mainline_stage2.cfg} "$TMPDIR/repo/config/mainline_stage2.cfg"
            cp ${./tools/k2plus/make_k2plus_cfg.py} "$TMPDIR/repo/tools/k2plus/make_k2plus_cfg.py"
            python3 "$TMPDIR/repo/tools/k2plus/make_k2plus_cfg.py"
            diff -u ${./config/mainline_stage2_k2plus.cfg} "$TMPDIR/repo/config/mainline_stage2_k2plus.cfg"
            touch "$out"
          '';

          bundle-no-nix-shebangs = pkgs.runCommand "k2-bundle-no-nix-shebangs" {} ''
            for f in \
              install.sh \
              uninstall.sh \
              switch-to-mainline.sh \
              switch-to-stock.sh \
              system/harden-open.sh \
              system/wifi-open.init \
              system/tune-open.init \
              system/k2cam.init \
              system/k2busd.init \
              system/moonraker-mainline.init \
              system/helixscreen.init \
              system/helixscreen/hooks-k2-openklipper.sh \
              system/bin/sudo \
              system/bin/systemctl \
              system/bin/shutdown \
              system/bin/systemd-detect-virt \
              host/k2/start.sh \
              harkscreen/start.sh; do
              if [ ! -f "${packages.bundle}/$f" ]; then
                echo "FAIL: bundle/$f missing" >&2
                exit 1
              fi
              if grep -q '/nix/store/' "${packages.bundle}/$f"; then
                echo "FAIL: /nix/store/ path leaked into bundle/$f" >&2
                exit 1
              fi
            done
            touch "$out"
          '';

          shellcheck = pkgs.runCommand "k2-openklipper-shellcheck" {
            nativeBuildInputs = [ pkgs.shellcheck ];
          } ''
            shellcheck -S warning \
              ${./system/harden-open.sh} \
              ${./system/wifi-open.init} \
              ${./system/tune-open.init} \
              ${./system/k2cam.init} \
              ${./system/k2busd.init} \
              ${./system/bin/sudo} \
              ${./system/bin/systemctl} \
              ${./system/bin/shutdown} \
              ${./system/bin/systemd-detect-virt} \
              ${./host/k2/start.sh} \
              ${./os/init} \
              ${./os/bin/k2-power} \
              ${./os/bin/udhcpc-script} \
              ${./os/bin/k2-v4l-hotplug} \
              ${./os/bin/k2-usb-mount} \
              ${./os/bin/get_sn_mac.sh} \
              ${./os/s6/services/getty/run} \
              ${./os/s6/services/net-eth0/run} \
              ${./os/s6/services/net-wlan0/run} \
              ${./os/s6/services/dropbear/run} \
              ${./os/s6/services/ntpd/run} \
              ${./os/s6/services/nginx/run} \
              ${./os/s6/services/k2busd/run} \
              ${./os/s6/services/klipper/run} \
              ${./os/s6/services/moonraker/run} \
              ${./os/s6/services/k2cam/run} \
              ${./os/s6/services/helixscreen/run} \
              ${./os/s6/services/tune-irq/run}
            shellcheck -S error \
              ${./install.sh} \
              ${./uninstall.sh} \
              ${./switch-to-mainline.sh} \
              ${./switch-to-stock.sh} \
              ${./harkscreen/start.sh} \
              ${./system/storage-links.sh}
            touch "$out"
          '';

          stripped-img-tests = pkgs.runCommand "k2-stripped-img-tests" {
            nativeBuildInputs = [
              pkgs.python3
              pkgs.cpio
              pkgs.squashfsTools
            ];
          } ''
            mkdir -p "$TMPDIR/repo"
            cp -r ${./nix} "$TMPDIR/repo/nix"
            cp -r ${./system} "$TMPDIR/repo/system"
            cp -r ${./kernel} "$TMPDIR/repo/kernel"
            mkdir -p "$TMPDIR/repo/tests"
            cp ${./tests/test_stripped_img.py} "$TMPDIR/repo/tests/test_stripped_img.py"
            cp ${./tests/test_kernel_bootimg.py} "$TMPDIR/repo/tests/test_kernel_bootimg.py"
            chmod -R u+w "$TMPDIR/repo"
            cd "$TMPDIR/repo"
            python3 -m unittest tests/test_stripped_img.py tests/test_kernel_bootimg.py -v
            touch "$out"
          '';

          phase3-os-tests = pkgs.runCommand "k2-phase3-os-tests" {
            nativeBuildInputs = [ pkgs.python3 pkgs.stdenv.cc ];
          } ''
            mkdir -p "$TMPDIR/repo/tests" "$TMPDIR/repo/nix"
            cp -r ${./os} "$TMPDIR/repo/os"
            cp ${./nix/deploy-os.py} "$TMPDIR/repo/nix/deploy-os.py"
            cp ${./nix/check-printer.py} "$TMPDIR/repo/nix/check-printer.py"
            cp ${./tests/test_phase3_os.py} "$TMPDIR/repo/tests/test_phase3_os.py"
            chmod -R u+w "$TMPDIR/repo"
            cc -O2 -Wall -Wextra -Werror \
              -o "$TMPDIR/repo/os/bin/systemctl" \
              "$TMPDIR/repo/os/src/systemctl.c"
            cd "$TMPDIR/repo"
            python3 -m unittest tests/test_phase3_os.py -v
            touch "$out"
          '';
        }
      );

      apps = forAllSystems (pkgs:
        let
          packages = self.packages.${pkgs.stdenv.hostPlatform.system};
          nixDir = ./nix;
          mkPyApp = name: relScript: runtimeDeps: extraEnv:
            let
              bin = pkgs.writeShellApplication {
                inherit name;
                runtimeInputs = [ pkgs.python3 ] ++ runtimeDeps;
                text = ''
                  ${extraEnv}
                  exec python3 ${nixDir}/${relScript} "$@"
                '';
              };
            in
            {
              type = "app";
              program = "${bin}/bin/${name}";
            };
        in
        {
          inspect-img = mkPyApp "inspect-img" "inspect-img.py" [
            pkgs.cpio
            pkgs.squashfsTools
          ] "";

          check-printer = mkPyApp "check-printer" "check-printer.py" [
            pkgs.openssh
            pkgs.sshpass
          ] "";

          deploy = mkPyApp "deploy" "deploy.py" [
            pkgs.openssh
            pkgs.sshpass
            pkgs.rsync
          ] ''
            export OKL_BUNDLE_DIR="${packages.bundle}"
          '';

          deploy-os = mkPyApp "deploy-os" "deploy-os.py" [
            pkgs.openssh
            pkgs.sshpass
          ] ''
            export OKL_ROOTFS_SQFS="${packages.rootfs-k2plus}/rootfs-k2plus.sqfs"
            export OKL_BOOT_SLOTA="${packages.kernel-k2plus-slotA}/boot.img"
            export OKL_BOOT_SLOTB="${packages.kernel-k2plus-slotB}/boot.img"
          '';

          rollback = mkPyApp "rollback" "rollback.py" [
            pkgs.openssh
            pkgs.sshpass
          ] "";

          build-stripped-img = mkPyApp "build-stripped-img" "build-stripped-img.py" [
            pkgs.cpio
            pkgs.squashfsTools
          ] ''
            export OKL_WIFI_OPEN_INIT="${./system/wifi-open.init}"
            export OKL_TUNE_OPEN_INIT="${./system/tune-open.init}"
          '';

          qemu-test =
            let
              bin = pkgs.writeShellApplication {
                name = "qemu-test";
                runtimeInputs = [
                  pkgs.python3
                  pkgs.qemu
                  pkgs.e2fsprogs
                  pkgs.openssh
                  pkgs.sshpass
                  pkgs.openssl
                ];
                text = ''
                  exec python3 ${./tests/test_phase3_qemu.py} \
                    --kernel "${packages.kernel-qemu-arm}/zImage" \
                    --rootfs "${packages.rootfs-k2plus}/rootfs-k2plus.sqfs" \
                    --qemu "${pkgs.qemu}/bin/qemu-system-arm" \
                    "$@"
                '';
              };
            in
            {
              type = "app";
              program = "${bin}/bin/qemu-test";
            };
        }
      );

      devShells = forAllSystems (pkgs:
        let
          helpers = mkHelpers pkgs;
        in
        {
          default = pkgs.mkShell {
            packages = [
              helpers.pythonTestEnv
              helpers.rustToolchain
              pkgs.zig
              pkgs.binutils
              pkgs.gnupatch
              pkgs.squashfsTools
              pkgs.cpio
              pkgs.openssh
              pkgs.sshpass
              pkgs.rsync
              pkgs.shellcheck
              pkgs.git
              pkgs.jq
              pkgs.nodejs_22
            ];
            shellHook = ''
              echo "K2-OpenKlipper Nix devShell ready (Phase 3 mainline 6.18.64-k2plus + Nix/s6 OS)."
              echo "  nix flake check '.?submodules=1'"
              echo "  nix run '.?submodules=1#qemu-test'"
              echo "  nix run '.?submodules=1#check-printer' -- --host 192.168.1.194"
              echo "  nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194 --dry-run"
            '';
          };
        }
      );
    };
}
