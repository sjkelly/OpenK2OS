{
  description = "K2-OpenKlipper declarative build, cross-compilation, and A/B OS deployment flake";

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

      # Workspace crates cross-compiled into a single static ARMv7 Cortex-A7 musl
      # multi-call binary (k2bin) and ARMv7 glibc CFFI shared libraries:
      #   k2bin     -> Multi-call static ARMv7 musl binary dispatching all tools via argv[0]
      #   k2init    -> Pure-Rust PID-1 supervisor & service control (s6-svscan, s6-svc, s6-svstat, systemctl)
      #   k2klippy  -> Pure-Rust Klipper host daemon
      #   k2busd    -> RS485 motor/CFS daemon & background poller (/dev/ttyS5)
      #   k2cam     -> V4L2 H.264 -> WebRTC WHEP camera daemon
      #   k2gcode   -> Streaming G-code object preprocessor & metadata/thumbnail extractor
      #   k2pa      -> PA & Welch FFT input-shaper solver CLI (no NumPy in klippy)
      #   k2raker   -> Pure-Rust Moonraker API 1.4.0 + Mainsail UI/proxy daemon
      #   k2vision  -> Nozzle-camera capture & optical calibration CLI
      #   k2chelper -> Pure-Rust replacement for Klipper chelper/c_helper.so (.so)
      #   k2fast    -> CPU1 CFFI motion, arc, bed-mesh & lookahead accelerator (.so)
      #   k2prtouch -> CPU1 CFFI PRTouch strain-gauge & LIS2DW accelerator (.so)
      k2RustBinCrates = [ "k2busd" "k2cam" "k2gcode" "k2init" "k2klippy" "k2pa" "k2raker" "k2vision" ];
      k2RustLibCrates = [ "k2chelper" "k2fast" "k2prtouch" ];
      k2RustPureLibCrates = [ "k2foc-core" "k2foc-fw" ];
      k2RustCrates = [ "k2bin" ] ++ k2RustBinCrates ++ k2RustLibCrates ++ k2RustPureLibCrates;
      workspaceVersion = (builtins.fromTOML (builtins.readFile ./Cargo.toml)).workspace.package.version;

      mkHelpers = pkgs:
        let
          fs = pkgs.lib.fileset;
          noBytecode = dir:
            fs.difference dir (fs.fileFilter (f: f.hasExt "pyc" || f.hasExt "pyo") dir);
          cleanTree = dir:
            fs.toSource {
              root = dir;
              fileset = noBytecode dir;
            };

          appSource = fs.toSource {
            root = ./.;
            fileset = fs.unions [
              ./VERSION
              ./K2-BUILD-MANIFEST
              ./COPYING
              ./k2cam/k2cam.cfg.example
              ./patches/klipper
              ./tools/assemble.py
              ./tools/k2plus/make_k2plus_cfg.py
              ./tools/motor/k2foc_image.py
              (noBytecode ./config)
              (noBytecode ./k2-extras)
              (fs.maybeMissing ./upstream/klipper/klippy)
            ];
          };

          pythonTestEnv = pkgs.python3.withPackages (ps: [
            ps.cffi
            ps.greenlet
            ps.pillow
            ps.jinja2
            ps.pyserial
            ps.numpy
            ps.coverage
          ]);

          rustToolchain = pkgs.rust-bin.stable.latest.default.override {
            targets = [
              "armv7-unknown-linux-musleabihf"
              "riscv32imafc-unknown-none-elf"
            ];
          };
          rustCovToolchain = rustToolchain.override {
            extensions = [ "llvm-tools" ];
          };
          rustPlatform = pkgs.makeRustPlatform {
            cargo = rustToolchain;
            rustc = rustToolchain;
          };

          mkZigArmWrapper = name: mode:
            pkgs.writeShellScriptBin name ''
              export ZIG_GLOBAL_CACHE_DIR="''${TMPDIR:-/tmp}/zig-global"
              export ZIG_LOCAL_CACHE_DIR="''${TMPDIR:-/tmp}/zig-local"
              args=()
              for a in "$@"; do
                case "$a" in
                  --target=*|-march=*|-mfpu=*) ;;
                  *) args+=("$a") ;;
                esac
              done
              exec ${pkgs.zig}/bin/zig ${mode} -target arm-linux-musleabihf -mcpu=cortex_a7 -mfpu=neon-vfpv4 "''${args[@]}" -fno-sanitize=all
            '';

          zigArmMuslCc = mkZigArmWrapper "zig-arm-musl-cc" "cc";
          zigArmMuslCxx = mkZigArmWrapper "zig-arm-musl-cxx" "c++";
          zigArmMuslAr = pkgs.writeShellScriptBin "zig-arm-musl-ar" ''
            exec ${pkgs.zig}/bin/zig ar "$@"
          '';

          mkRustWorkspaceSrc = includeTests:
            fs.toSource {
              root = ./.;
              fileset = fs.unions (
                [
                  ./Cargo.toml
                  ./Cargo.lock
                  ./k2-extras/hark_orca_ids.json
                ]
                ++ pkgs.lib.optionals includeTests [
                  (noBytecode ./config)
                  ./tools/pa/pa_cal.cfg
                  (noBytecode ./os/etc/helixscreen)
                ]
                ++ pkgs.lib.concatMap
                  (name:
                    let dir = ./. + "/${name}"; in
                    [
                      (dir + "/Cargo.toml")
                      (dir + "/src")
                      (fs.maybeMissing (dir + "/build.rs"))
                      (fs.maybeMissing (dir + "/exports.map"))
                      (fs.maybeMissing (dir + "/memory.x"))
                    ]
                    ++ pkgs.lib.optionals includeTests [
                      (fs.maybeMissing (dir + "/tests"))
                    ])
                  k2RustCrates
              );
            };
        in
        {
          inherit
            appSource
            cleanTree
            pythonTestEnv
            rustToolchain
            rustCovToolchain
            rustPlatform
            zigArmMuslCc
            zigArmMuslCxx
            zigArmMuslAr
            mkRustWorkspaceSrc
            ;
        };
    in
    {
      packages = forAllSystems (pkgs:
        let
          fs = pkgs.lib.fileset;
          helpers = mkHelpers pkgs;

          # Build and ABI-verify the multi-call static ARMv7 Cortex-A7 musl binary (k2bin)
          # and 3 ARMv7 glibc CFFI shared libraries in one derivation.
          k2-bins = helpers.rustPlatform.buildRustPackage {
            pname = "k2-openklipper-bins";
            version = workspaceVersion;
            src = helpers.mkRustWorkspaceSrc false;
            cargoLock.lockFile = ./Cargo.lock;

            nativeBuildInputs = [
              helpers.zigArmMuslCc
              helpers.zigArmMuslCxx
              helpers.zigArmMuslAr
              pkgs.zig
              pkgs.cmake
              pkgs.gnumake
              pkgs.python3
              pkgs.binutils
            ];

            dontUseCmakeConfigure = true;
            doCheck = false;

            # Link k2bin with rust-lld + Rust's self-contained upstream musl libc.a (futex-backed
            # mallocng) rather than zig-cc's libzigc.a SmpAllocator (whose non-futex `while (true)
            # tryLock()` userspace spinlock priority-inverts SCHED_FIFO threads on a single CPU).
            CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_LINKER = "rust-lld";
            CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_RUSTFLAGS = "-C target-cpu=cortex-a7 -C target-feature=+crt-static -C link-self-contained=yes";
            CC_armv7_unknown_linux_musleabihf = "${helpers.zigArmMuslCc}/bin/zig-arm-musl-cc";
            CXX_armv7_unknown_linux_musleabihf = "${helpers.zigArmMuslCxx}/bin/zig-arm-musl-cxx";
            AR_armv7_unknown_linux_musleabihf = "${helpers.zigArmMuslAr}/bin/zig-arm-musl-ar";

            buildPhase = ''
              runHook preBuild
              unset AWS_LC_SYS_USE_SYSTEM
              export HOME="$TMPDIR"
              export ZIG_GLOBAL_CACHE_DIR="$TMPDIR/zig-global"
              export ZIG_LOCAL_CACHE_DIR="$TMPDIR/zig-local"
              cargo build --release --offline -p k2bin --bin k2bin --target armv7-unknown-linux-musleabihf

              mkdir -p "$TMPDIR/cffi-libs"
              for lib in ${pkgs.lib.concatStringsSep " " k2RustLibCrates}; do
                CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_RUSTFLAGS="" \
                  cargo rustc --release --offline -p "$lib" \
                  --target armv7-unknown-linux-musleabihf \
                  --crate-type staticlib \
                  -- -C target-cpu=cortex-a7 -C relocation-model=pic
                zig cc \
                  -target arm-linux-gnueabihf.2.28 \
                  -mcpu=cortex_a7 -mfpu=neon-vfpv4 \
                  -O3 -shared -fPIC \
                  -Wl,-s -Wl,--gc-sections \
                  -Wl,--version-script="$lib/exports.map" \
                  -Wl,--whole-archive "target/armv7-unknown-linux-musleabihf/release/lib''${lib}.a" -Wl,--no-whole-archive \
                  -o "$TMPDIR/cffi-libs/lib''${lib}.so" \
                  -lm -lc -lpthread
              done
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              install -Dm755 "target/armv7-unknown-linux-musleabihf/release/k2bin" "$out/bin/k2bin"
              python3 ${./nix/verify-arm-musl.py} "$out/bin/k2bin"
              for bin in k2host ${pkgs.lib.concatStringsSep " " k2RustBinCrates}; do
                ln -s k2bin "$out/bin/$bin"
              done

              for lib in ${pkgs.lib.concatStringsSep " " k2RustLibCrates}; do
                install -Dm755 "$TMPDIR/cffi-libs/lib''${lib}.so" "$out/lib/lib''${lib}.so"
              done
              python3 - "$out/lib"/lib*.so <<'PY'
              import re, subprocess, sys
              allowed = {"libc.so.6", "libm.so.6", "libpthread.so.0", "ld-linux-armhf.so.3"}
              for so in sys.argv[1:]:
                  hdr = subprocess.check_output(["readelf", "-h", so], text=True)
                  for pat in (r"Class:\s+ELF32", r"Type:\s+DYN", r"Machine:\s+ARM", r"hard-float ABI"):
                      if not re.search(pat, hdr):
                          sys.exit(f"ABI FAIL ({pat}) in {so}:\n{hdr}")
                  dyn = subprocess.check_output(["readelf", "-d", so], text=True)
                  needed = set(re.findall(r"\(NEEDED\)\s+Shared library:\s+\[([^\]]+)\]", dyn))
                  if not needed <= allowed:
                      sys.exit(f"ABI FAIL: disallowed NEEDED {needed - allowed} in {so}")
                  ver = subprocess.check_output(["readelf", "--version-info", so], text=True)
                  for maj, min_ in re.findall(r"GLIBC_(\d+)\.(\d+)", ver):
                      if (int(maj), int(min_)) > (2, 29):
                          sys.exit(f"ABI FAIL: GLIBC_{maj}.{min_} > 2.29 in {so}")
                  syms = subprocess.check_output(["readelf", "-Ws", "--dyn-syms", so], text=True)
                  if "rust_eh_personality" in syms or "_Unwind_Resume" in syms:
                      sys.exit(f"ABI FAIL: leaked unwind symbol in {so}")
                  print(f"ABI CHECK PASS (ARMv7 CFFI DYN): {so}")
              PY
              # Pure-Rust c_helper.so replacement must satisfy every Klipper CFFI symbol & ABI check.
              python3 ${./nix/verify-c-helper.py} "$out/lib/libk2chelper.so"
              runHook postInstall
            '';
          };

          # Pure-Rust replacement for Klipper's chelper/c_helper.so (k2chelper)
          # cross-compiled for Allwinner T113-i (ARMv7 Cortex-A7, glibc <= 2.29).
          c-helper = pkgs.runCommand "k2-klipper-c-helper" {
            nativeBuildInputs = [
              pkgs.python3
              pkgs.binutils
            ];
          } ''
            install -Dm755 "${k2-bins}/lib/libk2chelper.so" "$out/lib/c_helper.so"
            python3 ${./nix/verify-c-helper.py} "$out/lib/c_helper.so"
          '';

          # Zero-dependency #![no_std] pure-Rust RV32IMAFC (QingKe V4F / WCH CH32V303CBT6)
          # FOC servo firmware for C30 axis (`023`, 50 mOhm) and extruder (`022`, 20 mOhm) boards.
          k2foc-fw = helpers.rustPlatform.buildRustPackage {
            pname = "k2foc-fw";
            version = workspaceVersion;
            src = helpers.mkRustWorkspaceSrc false;
            cargoLock.lockFile = ./Cargo.lock;

            nativeBuildInputs = [
              pkgs.llvmPackages.bintools
              pkgs.binutils
              pkgs.python3
            ];

            dontUseCmakeConfigure = true;
            dontStrip = true;
            dontPatchELF = true;
            doCheck = false;

            buildPhase = ''
              runHook preBuild
              export HOME="$TMPDIR"
              cargo build --release --offline -p k2foc-fw --target riscv32imafc-unknown-none-elf
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              mkdir -p "$out/share/k2foc"
              for spec in \
                "k2foc_023_axis:k2foc-023-axis.bin:k2foc_03_023" \
                "k2foc_022_extruder:k2foc-022-extruder.bin:k2foc_03_022"; do
                IFS=":" read -r bin_name out_bin tag <<< "$spec"
                elf_src="target/riscv32imafc-unknown-none-elf/release/$bin_name"
                elf_dst="$out/share/k2foc/''${bin_name}.elf"
                raw_bin="$TMPDIR/''${bin_name}.raw.bin"
                stamped_bin="$out/share/k2foc/$out_bin"

                install -Dm644 "$elf_src" "$elf_dst"
                llvm-objcopy -O binary "$elf_src" "$raw_bin"
                python3 ${./tools/motor/k2foc_image.py} stamp "$raw_bin" "$stamped_bin" --tag "$tag"
                python3 ${./nix/verify-ch32v303-fw.py} "$elf_dst" "$stamped_bin" "$tag"
              done
              python3 ${./tools/motor/k2foc_image.py} inspect "$out/share/k2foc/k2foc-023-axis.bin" --json > "$out/share/k2foc/k2foc-023-axis.manifest.json"
              python3 ${./tools/motor/k2foc_image.py} inspect "$out/share/k2foc/k2foc-022-extruder.bin" --json > "$out/share/k2foc/k2foc-022-extruder.manifest.json"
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
              chmod -R u+w "$out"
              find "$out" -type f \( \
                -name "*.html" -o -name "*.js" -o -name "*.mjs" -o -name "*.css" \
                -o -name "*.json" -o -name "*.svg" -o -name "*.wasm" -o -name "*.txt" \
                -o -name "*.xml" -o -name "*.webmanifest" \
              \) -exec gzip -9 -f -n {} +
              cp ${./os/etc/mainsail-meta/.version} "$out/.version"
              cp ${./os/etc/mainsail-meta/release_info.json} "$out/release_info.json"
              chmod u+w "$out/.version" "$out/release_info.json"
              gzip -9 -f -k -n "$out/release_info.json"
              runHook postInstall
            '';
          };

          # Assembled K2-OpenKlipper runtime application tree (/opt/k2-openklipper).
          bundle = pkgs.stdenvNoCC.mkDerivation {
            pname = "k2-openklipper-bundle";
            version = pkgs.lib.strings.trim (builtins.readFile ./VERSION);
            src = helpers.appSource;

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
                --no-python-klippy \
                --bins-dir "${k2-bins}/bin" \
                --mainsail "${mainsail}"

              for f in \
                k2bin/k2bin \
                k2klippy/k2klippy \
                k2init/k2init \
                k2raker/k2raker \
                k2cam/k2cam \
                k2busd/k2busd \
                k2gcode/k2gcode \
                k2pa/k2pa \
                k2vision/k2vision; do
                if [ ! -x "$out/$f" ]; then
                  echo "FAIL: bundle/$f missing or not executable" >&2
                  exit 1
                fi
              done
              if [ ! -f "$out/mainsail/index.html.gz" ] || [ -f "$out/mainsail/index.html" ]; then
                echo "FAIL: bundle/mainsail/index.html.gz missing or uncompressed duplicate remained" >&2
                exit 1
              fi
              if [ -e "$out/klippy" ] || [ -e "$out/k2fast" ] || [ -e "$out/k2prtouch" ]; then
                echo "FAIL: Python klippy or CFFI .so directories remained in zero-Python runtime bundle" >&2
                exit 1
              fi
              runHook postInstall
            '';
          };

          # Mainline Linux 6.18 LTS kernel compiled once with both Slot A (/dev/mmcblk0p6)
          # and Slot B (/dev/mmcblk0p7) Android bootimg v2 images.
          kernel-k2plus = import ./nix/kernel-k2plus.nix {
            inherit pkgs;
          };

          # Pinned static ARMv7 HelixScreen touchscreen UI bundled into /opt/helixscreen.
          helixscreen = import ./nix/helixscreen.nix {
            inherit pkgs;
          };

          # Declarative Nix-built ARMv7 zstd SquashFS OS
          # (BusyBox + pure-Rust k2init/k2klippy/k2raker/k2cam/k2busd + Dropbear + HelixScreen; zero Python).
          rootfs-k2plus = import ./nix/rootfs-k2plus.nix {
            inherit pkgs bundle helixscreen;
          };

          # Ready-to-flash Creality USB stick swupdate OTA .img (`CR0CN240110C10_R_*_ota_img_V1.2.0.0.img`)
          # for zero-SSH installation directly from the stock Creality touchscreen.
          usb-ota-img = import ./nix/usb-ota-img.nix {
            inherit pkgs kernel-k2plus rootfs-k2plus;
          };

          # QEMU ARMv7 Cortex-A7 `virt` 6.18 test kernel matching K2 Plus OS features.
          kernel-qemu-arm = import ./nix/kernel-qemu-arm.nix {
            inherit pkgs;
          };
        in
        {
          inherit
            c-helper
            k2-bins
            k2foc-fw
            mainsail
            helixscreen
            bundle
            kernel-k2plus
            rootfs-k2plus
            usb-ota-img
            kernel-qemu-arm
            ;
          default = usb-ota-img;
        }
      );

      checks = forAllSystems (pkgs:
        let
          helpers = mkHelpers pkgs;

          # Run host unit & integration tests across the Cargo workspace and
          # install host-runnable binaries for the Python test suite.
          rust-tests = helpers.rustPlatform.buildRustPackage {
            pname = "k2-openklipper-rust-tests";
            version = workspaceVersion;
            src = helpers.mkRustWorkspaceSrc true;
            cargoLock.lockFile = ./Cargo.lock;

            nativeBuildInputs = [
              pkgs.cmake
              pkgs.gnumake
            ];
            dontUseCmakeConfigure = true;
            doCheck = false;

            buildPhase = ''
              runHook preBuild
              unset AWS_LC_SYS_USE_SYSTEM
              cargo test --workspace --offline
              cargo build --workspace --offline
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              install -Dm755 "target/debug/k2bin" "$out/bin/k2bin"
              for bin in ${pkgs.lib.concatStringsSep " " k2RustBinCrates}; do
                install -Dm755 "target/debug/$bin" "$out/bin/$bin"
              done
              for lib in ${pkgs.lib.concatStringsSep " " k2RustLibCrates}; do
                install -Dm755 "target/debug/lib''${lib}.so" "$out/lib/lib''${lib}.so"
              done
              runHook postInstall
            '';
          };

          hostBinEnv = (pkgs.lib.listToAttrs (map
            (name: {
              name = "${pkgs.lib.toUpper name}_BIN";
              value = "${rust-tests}/bin/${name}";
            })
            k2RustBinCrates)) // (pkgs.lib.listToAttrs (map
            (name: {
              name = "${pkgs.lib.toUpper name}_LIB";
              value = "${rust-tests}/lib/lib${name}.so";
            })
            k2RustLibCrates));
        in
        {
          inherit rust-tests;
          k2foc-fw = self.packages.${pkgs.stdenv.hostPlatform.system}.k2foc-fw;

          # Host Python test suite assembled directly without forcing ARMv7
          # cross-compilation (k2-bins/c-helper) or Node.js Mainsail builds.
          unit-tests = pkgs.runCommand "k2-openklipper-unit-tests" ({
            nativeBuildInputs = [
              helpers.pythonTestEnv
              pkgs.bash
              pkgs.cpio
              pkgs.gnupatch
              pkgs.stdenv.cc
            ];
          } // hostBinEnv) ''
            if [ ! -f "${helpers.appSource}/upstream/klipper/klippy/klippy.py" ]; then
              echo "ERROR: submodules missing from flake source. Use '.?submodules=1'." >&2
              exit 1
            fi
            python3 "${helpers.appSource}/tools/assemble.py" \
              --source-root "${helpers.appSource}" \
              --out "$TMPDIR/tree" \
              --c-helper "$K2CHELPER_LIB" \
              --bins-dir "${rust-tests}/bin" \
              --libs-dir "${rust-tests}/lib" \
              --keep-chelper-c-sources \
              --skip-k2plus-regen

            cp -r ${helpers.cleanTree ./tests} "$TMPDIR/tree/tests"
            cp -r ${helpers.cleanTree ./os} "$TMPDIR/tree/os"
            cp -r ${helpers.cleanTree ./kernel} "$TMPDIR/tree/kernel"
            cp -r ${helpers.cleanTree ./nix} "$TMPDIR/tree/nix"
            cp -r ${helpers.cleanTree ./tools} "$TMPDIR/tree/tools"
            cp -r ${helpers.cleanTree ./orca} "$TMPDIR/tree/orca"
            cp -r ${helpers.cleanTree ./docs} "$TMPDIR/tree/docs"
            chmod -R u+w "$TMPDIR/tree"

            mkdir -p "$TMPDIR/tree/os/bin"
            ln -sfn "${rust-tests}/bin/k2bin" "$TMPDIR/tree/os/bin/systemctl"

            cd "$TMPDIR/tree"
            python3 -m unittest discover -s tests -v
            touch "$out"
          '';

          shellcheck = pkgs.runCommand "k2-openklipper-shellcheck" {
            nativeBuildInputs = [ pkgs.shellcheck ];
          } ''
            shellcheck -S warning \
              ${./os/init} \
              ${./os/bin/get_sn_mac.sh} \
              ${./os/bin/k2-power} \
              ${./os/bin/k2-usb-mount} \
              ${./os/bin/k2-v4l-hotplug} \
              ${./os/bin/storage-links.sh} \
              ${./os/bin/udhcpc-script} \
              ${./os/bin/wpa-udhcpc-action} \
              ${./os/etc/helixscreen/hooks-k2-openklipper.sh} \
              ${./os/s6/services/dropbear/run} \
              ${./os/s6/services/getty/run} \
              ${./os/s6/services/helixscreen/run} \
              ${./os/s6/services/k2cam/run} \
              ${./os/s6/services/k2host/run} \
              ${./os/s6/services/net-eth0/run} \
              ${./os/s6/services/net-wlan0/run} \
              ${./os/s6/services/ntpd/run}
            touch "$out"
          '';
        }
      );

      apps = forAllSystems (pkgs:
        let
          helpers = mkHelpers pkgs;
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
          check-printer = mkPyApp "check-printer" "check-printer.py" [
            pkgs.openssh
            pkgs.sshpass
          ] "";

          deploy-os = mkPyApp "deploy-os" "deploy-os.py" [
            pkgs.openssh
            pkgs.sshpass
          ] ''
            export OKL_ROOTFS_SQFS="${packages.rootfs-k2plus}/rootfs-k2plus.sqfs"
            export OKL_BOOT_SLOTA="${packages.kernel-k2plus}/boot-slotA.img"
            export OKL_BOOT_SLOTB="${packages.kernel-k2plus}/boot-slotB.img"
          '';

          coverage =
            let
              bin = pkgs.writeShellApplication {
                name = "k2-coverage";
                runtimeInputs = [
                  helpers.pythonTestEnv
                  helpers.rustCovToolchain
                  pkgs.cargo-llvm-cov
                  pkgs.cmake
                  pkgs.gnumake
                  pkgs.gnupatch
                  pkgs.cpio
                  pkgs.bash
                  pkgs.git
                  pkgs.stdenv.cc
                ];
                text = ''
                  exec python3 ${./tools/coverage.py} "$@"
                '';
              };
            in
            {
              type = "app";
              program = "${bin}/bin/k2-coverage";
            };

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
              helpers.rustCovToolchain
              pkgs.cargo-llvm-cov
              pkgs.cmake
              pkgs.gnumake
              pkgs.cpio
              pkgs.zig
              pkgs.binutils
              pkgs.llvmPackages.bintools
              pkgs.gnupatch
              pkgs.squashfsTools
              pkgs.openssh
              pkgs.sshpass
              pkgs.shellcheck
              pkgs.git
              pkgs.jq
              pkgs.nodejs_22
            ];
            shellHook = ''
              echo "K2-OpenKlipper Nix devShell ready (mainline 6.18.64-k2plus + Pure-Rust Zero-Python K2OS)."
              echo "  Tests:    nix flake check '.?submodules=1'  |  nix run '.?submodules=1#qemu-test'"
              echo "  Coverage: python3 tools/coverage.py          |  python3 tools/coverage.py --check"
              echo "  USB .img: nix build '.?submodules=1#usb-ota-img'"
              echo "  Deploy:   nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194 --dry-run"
            '';
          };
        }
      );
    };
}
