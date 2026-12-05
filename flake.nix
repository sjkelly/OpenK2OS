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
    in
    {
      packages = forAllSystems (pkgs:
        let
          pythonTestEnv = pkgs.python3.withPackages (ps: [
            ps.cffi
            ps.pillow
            ps.jinja2
            ps.pyserial
          ]);

          # Static ARMv7 Cortex-A7 Rust binary for k2cam (V4L2 H.264 -> WebRTC WHEP).
          # Uses official prebuilt armv7-unknown-linux-musleabihf rust-std via rust-overlay
          # and links statically with zig cc (zero glibc / OpenSSL dependencies).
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

          k2camSrc = pkgs.lib.fileset.toSource {
            root = ./k2cam;
            fileset = pkgs.lib.fileset.unions [
              ./k2cam/Cargo.toml
              ./k2cam/Cargo.lock
              ./k2cam/src
            ];
          };

          k2cam = rustPlatform.buildRustPackage {
            pname = "k2cam";
            version = "0.1.0";
            src = k2camSrc;
            cargoLock.lockFile = ./k2cam/Cargo.lock;

            nativeBuildInputs = [
              pkgs.cmake
              pkgs.gnumake
              zigArmMuslCc
              zigArmMuslCxx
              zigArmMuslAr
            ];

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
              install -Dm755 target/armv7-unknown-linux-musleabihf/release/k2cam "$out/bin/k2cam"
              runHook postInstall
            '';
          };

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
                  --mainsail "${mainsail}" \
                  ${pkgs.lib.optionalString (!includeTests) "--no-tests"}
                runHook postInstall
              '';
            };

          bundle = mkBundle { includeTests = false; };
          test-tree = mkBundle { includeTests = true; };
        in
        {
          inherit c-helper k2cam mainsail bundle test-tree;
          default = bundle;
        }
      );

      checks = forAllSystems (pkgs:
        let
          packages = self.packages.${pkgs.stdenv.hostPlatform.system};
          rustToolchain = pkgs.rust-bin.stable.latest.default;
          rustPlatform = pkgs.makeRustPlatform {
            cargo = rustToolchain;
            rustc = rustToolchain;
          };
          k2camSrc = pkgs.lib.fileset.toSource {
            root = ./k2cam;
            fileset = pkgs.lib.fileset.unions [
              ./k2cam/Cargo.toml
              ./k2cam/Cargo.lock
              ./k2cam/src
            ];
          };
          pythonTestEnv = pkgs.python3.withPackages (ps: [
            ps.cffi
            ps.pillow
            ps.jinja2
            ps.pyserial
          ]);
        in
        {
          k2cam-unit-tests = rustPlatform.buildRustPackage {
            pname = "k2cam-unit-tests";
            version = "0.1.0";
            src = k2camSrc;
            cargoLock.lockFile = ./k2cam/Cargo.lock;
            nativeBuildInputs = [ pkgs.cmake pkgs.gnumake ];
            dontUseCmakeConfigure = true;
            doCheck = false;
            buildPhase = ''
              runHook preBuild
              unset AWS_LC_SYS_USE_SYSTEM
              cargo test --offline
              runHook postBuild
            '';
            installPhase = ''
              touch "$out"
            '';
          };

          k2cam-abi = pkgs.runCommand "k2-k2cam-abi" {
            nativeBuildInputs = [ pkgs.python3 pkgs.binutils ];
          } ''
            python3 ${./nix/verify-k2cam.py} ${packages.k2cam}/bin/k2cam
            touch "$out"
          '';

          unit-tests = pkgs.runCommand "k2-openklipper-unit-tests" {
            nativeBuildInputs = [ pythonTestEnv pkgs.bash ];
          } ''
            cp -r ${packages.test-tree} "$TMPDIR/tree"
            chmod -R u+w "$TMPDIR/tree"
            cd "$TMPDIR/tree"
            python3 -m unittest discover -s tests -v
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
              system/moonraker-mainline.init \
              harkscreen/start.sh; do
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
              ${./system/k2cam.init}
            shellcheck -S error \
              ${./install.sh} \
              ${./uninstall.sh} \
              ${./switch-to-mainline.sh} \
              ${./switch-to-stock.sh} \
              ${./harkscreen/start.sh} \
              ${./system/storage-links.sh}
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

          rollback = mkPyApp "rollback" "rollback.py" [
            pkgs.openssh
            pkgs.sshpass
          ] "";

          build-stripped-img = mkPyApp "build-stripped-img" "build-stripped-img.py" [
            pkgs.cpio
            pkgs.squashfsTools
          ] ''
            export OKL_WIFI_OPEN_INIT="${./system/wifi-open.init}"
          '';
        }
      );

      devShells = forAllSystems (pkgs:
        let
          pythonTestEnv = pkgs.python3.withPackages (ps: [
            ps.cffi
            ps.pillow
            ps.jinja2
            ps.pyserial
          ]);
        in
        {
          default = pkgs.mkShell {
            packages = [
              pythonTestEnv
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
              echo "K2-OpenKlipper Nix devShell ready."
              echo "  nix flake check '.?submodules=1'"
              echo "  nix build '.?submodules=1#bundle'"
              echo "  nix run '.?submodules=1#check-printer' -- --host 192.168.1.146"
              echo "  nix run '.?submodules=1#deploy' -- --host 192.168.1.146 --dry-run"
            '';
          };
        }
      );
    };
}
