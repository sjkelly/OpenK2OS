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

      # Workspace crates cross-compiled into static ARMv7 Cortex-A7 musl binaries:
      #   k2busd   -> RS485 motor-bus daemon (/dev/ttyS5)
      #   k2cam    -> V4L2 H.264 -> WebRTC WHEP camera daemon
      #   k2pa     -> PA calibration math CLI (no NumPy in klippy)
      #   k2vision -> Nozzle-camera capture & optical calibration CLI
      k2RustCrates = [ "k2busd" "k2cam" "k2pa" "k2vision" ];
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
              (noBytecode ./config)
              (noBytecode ./k2-extras)
              (fs.maybeMissing ./upstream/klipper/klippy)
            ];
          };

          pythonTestEnv = pkgs.python3.withPackages (ps: [
            ps.cffi
            ps.pillow
            ps.jinja2
            ps.pyserial
            ps.numpy
          ]);

          rustToolchain = pkgs.rust-bin.stable.latest.default.override {
            targets = [ "armv7-unknown-linux-musleabihf" ];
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
                  --target=*|-march=*) ;;
                  *) args+=("$a") ;;
                esac
              done
              exec ${pkgs.zig}/bin/zig ${mode} -target arm-linux-musleabihf -mcpu=cortex_a7 "''${args[@]}"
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
                ]
                ++ pkgs.lib.concatMap
                  (name:
                    let dir = ./. + "/${name}"; in
                    [
                      (dir + "/Cargo.toml")
                      (dir + "/src")
                      (fs.maybeMissing (dir + "/build.rs"))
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

          # Build and ABI-verify all 4 static ARMv7 Cortex-A7 musl binaries in one derivation.
          k2-bins = helpers.rustPlatform.buildRustPackage {
            pname = "k2-openklipper-bins";
            version = workspaceVersion;
            src = helpers.mkRustWorkspaceSrc false;
            cargoLock.lockFile = ./Cargo.lock;

            nativeBuildInputs = [
              helpers.zigArmMuslCc
              helpers.zigArmMuslCxx
              helpers.zigArmMuslAr
              pkgs.cmake
              pkgs.gnumake
              pkgs.python3
              pkgs.binutils
            ];

            dontUseCmakeConfigure = true;
            doCheck = false;

            CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_LINKER = "${helpers.zigArmMuslCc}/bin/zig-arm-musl-cc";
            CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_RUSTFLAGS = "-C target-feature=+crt-static -C link-self-contained=no";
            CC_armv7_unknown_linux_musleabihf = "${helpers.zigArmMuslCc}/bin/zig-arm-musl-cc";
            CXX_armv7_unknown_linux_musleabihf = "${helpers.zigArmMuslCxx}/bin/zig-arm-musl-cxx";
            AR_armv7_unknown_linux_musleabihf = "${helpers.zigArmMuslAr}/bin/zig-arm-musl-ar";

            buildPhase = ''
              runHook preBuild
              unset AWS_LC_SYS_USE_SYSTEM
              export HOME="$TMPDIR"
              export ZIG_GLOBAL_CACHE_DIR="$TMPDIR/zig-global"
              export ZIG_LOCAL_CACHE_DIR="$TMPDIR/zig-local"
              cargo build --release --offline --workspace --target armv7-unknown-linux-musleabihf
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              for bin in ${pkgs.lib.concatStringsSep " " k2RustCrates}; do
                install -Dm755 "target/armv7-unknown-linux-musleabihf/release/$bin" "$out/bin/$bin"
              done
              python3 ${./nix/verify-arm-musl.py} "$out"/bin/*
              runHook postInstall
            '';
          };

          # Cross-compile Klipper's chelper/c_helper.so for Allwinner T113-i (ARMv7 Cortex-A7).
          c-helper = pkgs.stdenvNoCC.mkDerivation {
            pname = "k2-klipper-c-helper";
            version = "d7cea5b";
            src = fs.toSource {
              root = ./.;
              fileset = fs.unions [
                (fs.maybeMissing ./upstream/klipper/klippy)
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
              cp ${./os/etc/mainsail-meta/.version} "$out/.version"
              cp ${./os/etc/mainsail-meta/release_info.json} "$out/release_info.json"
              runHook postInstall
            '';
          };

          # Pinned upstream Moonraker v0.9.3 (API 1.4.0, pure Python on K2OS Python 3.12).
          moonraker = pkgs.stdenvNoCC.mkDerivation {
            pname = "moonraker-upstream";
            version = "0.9.3";
            src = pkgs.fetchFromGitHub {
              owner = "Arksine";
              repo = "moonraker";
              rev = "71f9e677b81afcc6b99dd5002f595025c38edc7b";
              hash = "sha256-g6YnDrQqA1ZvSbIjcjCMQqpko3pwe8yfFqSopDGB3Wg=";
            };

            nativeBuildInputs = [ pkgs.python3 ];

            dontConfigure = true;
            dontBuild = true;
            dontFixup = true;

            installPhase = ''
              runHook preInstall
              mkdir -p "$out"
              cp -r moonraker "$out/moonraker"
              chmod -R u+w "$out/moonraker"
              printf 'v0.9.3-k2-open\n' > "$out/moonraker/.version"

              # Fix upstream dual-NIC cold-boot race in ZeroconfRegistrar where
              # machine:net_state_changed (e.g. eth0 DHCP lease arriving ~45 ms after
              # wlan0) invokes async_update_service(self.service_info) concurrently
              # while async_register_service(self.service_info) is still probing mDNS,
              # sending python-zeroconf into an infinite conflict-rename spin.
              python3 - "$out/moonraker/components/zeroconf.py" <<'PY'
              from pathlib import Path
              import sys

              p = Path(sys.argv[1])
              s = p.read_text(encoding="utf-8")

              old_init = """        self.bound_all = addr in ["0.0.0.0", "::"]
                      if self.bound_all:
                          self.server.register_event_handler(
                              "machine:net_state_changed", self._update_service)"""
              # Dedent target to match file indentation (8 spaces inside __init__)
              old_init = (
                  '        self.bound_all = addr in ["0.0.0.0", "::"]\n'
                  '        if self.bound_all:\n'
                  '            self.server.register_event_handler(\n'
                  '                "machine:net_state_changed", self._update_service)'
              )
              new_init = (
                  '        self._zc_lock = asyncio.Lock()\n'
                  '        self._registered = False\n'
                  '        self._pending_network: Optional[Dict[str, Any]] = None\n'
                  '        self.bound_all = addr in ["0.0.0.0", "::"]\n'
                  '        if self.bound_all:\n'
                  '            self.server.register_event_handler(\n'
                  '                "machine:net_state_changed", self._update_service)'
              )
              assert old_init in s, "zeroconf.py __init__ target not found"
              s = s.replace(old_init, new_init, 1)

              old_reg = "        await self.runner.register_services([self.service_info])\n"
              new_reg = (
                  "        async with self._zc_lock:\n"
                  "            try:\n"
                  "                await asyncio.wait_for(\n"
                  "                    self.runner.register_services([self.service_info]),\n"
                  "                    timeout=8.0,\n"
                  "                )\n"
                  "                self._registered = True\n"
                  "            except Exception:\n"
                  "                logging.warning('Zeroconf register_services timed out or failed')\n"
                  "        if self._registered and self._pending_network is not None:\n"
                  "            pending = self._pending_network\n"
                  "            self._pending_network = None\n"
                  "            await self._update_service(pending)\n"
              )
              assert old_reg in s, "zeroconf.py register_services target not found"
              s = s.replace(old_reg, new_reg, 1)

              old_upd = (
                  "    async def close(self) -> None:\n"
                  "        await self.runner.unregister_services([self.service_info])\n"
                  "        if self.ssdp_server is not None:\n"
                  "            await self.ssdp_server.stop()\n"
                  "\n"
                  "    async def _update_service(self, network: Dict[str, Any]) -> None:\n"
                  "        if self.bound_all:\n"
                  "            addresses = [x for x in self._extract_ip_addresses(network)]\n"
                  "            self.service_info.addresses = addresses\n"
                  "            await self.runner.update_services([self.service_info])\n"
              )
              new_upd = (
                  "    async def close(self) -> None:\n"
                  "        self._registered = False\n"
                  "        if self.runner.aiozc is not None and hasattr(self, 'service_info'):\n"
                  "            try:\n"
                  "                await asyncio.wait_for(\n"
                  "                    self.runner.unregister_services([self.service_info]),\n"
                  "                    timeout=5.0,\n"
                  "                )\n"
                  "            except Exception:\n"
                  "                pass\n"
                  "        if self.ssdp_server is not None:\n"
                  "            await self.ssdp_server.stop()\n"
                  "\n"
                  "    async def _update_service(self, network: Dict[str, Any]) -> None:\n"
                  "        if not self.bound_all:\n"
                  "            return\n"
                  "        if not self._registered:\n"
                  "            self._pending_network = network\n"
                  "            return\n"
                  "        async with self._zc_lock:\n"
                  "            if not self._registered:\n"
                  "                return\n"
                  "            addresses = [x for x in self._extract_ip_addresses(network)]\n"
                  "            self.service_info.addresses = addresses\n"
                  "            try:\n"
                  "                await asyncio.wait_for(\n"
                  "                    self.runner.update_services([self.service_info]),\n"
                  "                    timeout=8.0,\n"
                  "                )\n"
                  "            except Exception:\n"
                  "                logging.warning('Zeroconf update_services timed out or failed')\n"
              )
              assert old_upd in s, "zeroconf.py close/_update_service target not found"
              s = s.replace(old_upd, new_upd, 1)
              p.write_text(s, encoding="utf-8")
              PY

              python3 -m compileall -q "$out/moonraker"
              find "$out/moonraker" -name '__pycache__' -type d -exec rm -rf {} +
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
                --c-helper "${c-helper}/lib/c_helper.so" \
                --bins-dir "${k2-bins}/bin" \
                --mainsail "${mainsail}" \
                --moonraker "${moonraker}"

              for f in \
                k2busd/k2busd \
                k2cam/k2cam \
                k2pa/k2pa \
                k2vision/k2vision \
                klippy/chelper/c_helper.so \
                moonraker/moonraker/moonraker.py; do
                if [ ! -x "$out/$f" ]; then
                  echo "FAIL: bundle/$f missing or not executable" >&2
                  exit 1
                fi
              done
              if [ ! -f "$out/mainsail/index.html" ]; then
                echo "FAIL: bundle/mainsail/index.html missing" >&2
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
          # (BusyBox + s6-svscan + Dropbear + nginx + Python 3.12 + HelixScreen + K2-OpenKlipper).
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
            mainsail
            moonraker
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
          packages = self.packages.${pkgs.stdenv.hostPlatform.system};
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
              cargo build --workspace --offline --bins
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              for bin in ${pkgs.lib.concatStringsSep " " k2RustCrates}; do
                install -Dm755 "target/debug/$bin" "$out/bin/$bin"
              done
              runHook postInstall
            '';
          };

          hostBinEnv = pkgs.lib.listToAttrs (map
            (name: {
              name = "${pkgs.lib.toUpper name}_BIN";
              value = "${rust-tests}/bin/${name}";
            })
            k2RustCrates);
        in
        {
          inherit rust-tests;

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
              --moonraker "${packages.moonraker}" \
              --skip-k2plus-regen

            cp -r ${helpers.cleanTree ./tests} "$TMPDIR/tree/tests"
            cp -r ${helpers.cleanTree ./os} "$TMPDIR/tree/os"
            cp -r ${helpers.cleanTree ./kernel} "$TMPDIR/tree/kernel"
            cp -r ${helpers.cleanTree ./nix} "$TMPDIR/tree/nix"
            cp -r ${helpers.cleanTree ./tools} "$TMPDIR/tree/tools"
            cp -r ${helpers.cleanTree ./orca} "$TMPDIR/tree/orca"
            cp -r ${helpers.cleanTree ./docs} "$TMPDIR/tree/docs"
            chmod -R u+w "$TMPDIR/tree"

            cc -O2 -Wall -Wextra -Werror \
              -o "$TMPDIR/tree/os/bin/systemctl" \
              "$TMPDIR/tree/os/src/systemctl.c"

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
              ${./os/bin/seed-k2cam-webcam} \
              ${./os/bin/shutdown} \
              ${./os/bin/storage-links.sh} \
              ${./os/bin/sudo} \
              ${./os/bin/systemd-detect-virt} \
              ${./os/bin/udhcpc-script} \
              ${./os/bin/wpa-udhcpc-action} \
              ${./os/etc/helixscreen/hooks-k2-openklipper.sh} \
              ${./os/s6/services/dropbear/run} \
              ${./os/s6/services/getty/run} \
              ${./os/s6/services/helixscreen/run} \
              ${./os/s6/services/k2busd/run} \
              ${./os/s6/services/k2cam/run} \
              ${./os/s6/services/klipper/run} \
              ${./os/s6/services/moonraker/run} \
              ${./os/s6/services/net-eth0/run} \
              ${./os/s6/services/net-wlan0/run} \
              ${./os/s6/services/nginx/run} \
              ${./os/s6/services/ntpd/run} \
              ${./os/s6/services/tune-irq/run}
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
              pkgs.openssh
              pkgs.sshpass
              pkgs.shellcheck
              pkgs.git
              pkgs.jq
              pkgs.nodejs_22
            ];
            shellHook = ''
              echo "K2-OpenKlipper Nix devShell ready (mainline 6.18.64-k2plus + Nix/s6 K2OS)."
              echo "  Tests:    nix flake check '.?submodules=1'  |  nix run '.?submodules=1#qemu-test'"
              echo "  USB .img: nix build '.?submodules=1#usb-ota-img'"
              echo "  Deploy:   nix run '.?submodules=1#deploy-os' -- --host 192.168.1.194 --dry-run"
            '';
          };
        }
      );
    };
}
