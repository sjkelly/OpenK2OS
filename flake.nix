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

      # 21-crate pure-Rust workspace spanning 5 target architectures:
      #   Host ARMv7 Cortex-A7 musl multi-call binary (`k2bin`, 13 crates, linked via rust-lld):
      #     k2bin     -> Multi-call static binary (`19` argv[0] names) + unified `k2host`
      #     k2init    -> Pure-Rust PID-1 supervisor (`s6-svscan`, `s6-svc`, `s6-svstat`, `systemctl`)
      #     k2klippy  -> Pure-Rust Klipper host daemon (`CPU1`, `SCHED_FIFO 50/80`)
      #     k2raker   -> Pure-Rust Moonraker API 1.4.0 + `.gz` sendfile Mainsail + UI IPC
      #     k2screen  -> Pure-Rust `/dev/fb0` Inter 4.1 touchscreen UI & `k2splash`
      #     k2busd    -> RS-485 arbiter (`CPU0`, `SCHED_FIFO 40`) & 4-family MCU DFU CLI
      #     k2cam     -> On-demand V4L2 H.264 -> pure-Rust WebRTC WHEP camera daemon
      #     k2gcode   -> Streaming G-code `EXCLUDE_OBJECT` preprocessor & thumbnail extractor
      #     k2pa      -> Load-cell rheology & Welch FFT input-shaper solver
      #     k2vision  -> `20.6 um/px` coaxial-LED nozzle-camera CV & calibration engine
      #     k2chelper -> `#![no_std]` kinematics (`SyncedVe` PA), `trapq`, `stepcompress`, `serialqueue`
      #     k2fast    -> `4,096+` 7-segment S-curve planner, arc coalescing & `24 V` FOC envelope
      #     k2prtouch -> NEON `CS1237` load-cell & `1,600 Hz` `LIS2DW` DSP
      #   Bare-metal `#![no_std]` MCU firmware (8 crates -> 6 stamped `.bin` images for all 10 MCUs):
      #     k2mcu-core / k2mcu-fw   -> `thumbv7em-none-eabi` GD32F303 `mcu` & `nozzle_mcu`
      #     k2foc-core / k2foc-fw   -> `riscv32imafc-unknown-none-elf` CH32V303 `023` & `022` FOC servos
      #     k2belt-core / k2belt-fw -> `riscv32e-unknown-none-elf` CH32V003 X/Y auto belt tensioners
      #     k2rfid-core / k2rfid-fw -> `thumbv8m.base-none-eabi` GD32E230 side-spool RFID reader
      k2RustBinCrates = [ "k2busd" "k2cam" "k2gcode" "k2init" "k2klippy" "k2pa" "k2raker" "k2screen" "k2vision" ];
      k2RustPureLibCrates = [
        "k2belt-core"
        "k2belt-fw"
        "k2chelper"
        "k2fast"
        "k2foc-core"
        "k2foc-fw"
        "k2mcu-core"
        "k2mcu-fw"
        "k2prtouch"
        "k2rfid-core"
        "k2rfid-fw"
      ];
      k2RustCrates = [ "k2bin" ] ++ k2RustBinCrates ++ k2RustPureLibCrates;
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
              ./COPYING
              ./k2cam/k2cam.cfg.example
              ./tools/assemble.py
              ./tools/k2plus/make_k2plus_cfg.py
              ./tools/motor/k2foc_image.py
              ./tools/mcu/k2mcu_image.py
              ./tools/belt/k2belt_image.py
              ./tools/rfid/k2rfid_image.py
              (noBytecode ./config)
            ];
          };

          pythonTestEnv = pkgs.python3.withPackages (ps: [
            ps.pillow
            ps.jinja2
            ps.coverage
          ]);

          rustToolchain = pkgs.rust-bin.stable.latest.default.override {
            targets = [
              "armv7-unknown-linux-musleabihf"
              "riscv32imafc-unknown-none-elf"
              "thumbv7em-none-eabi"
              "thumbv8m.base-none-eabi"
            ];
            extensions = [ "rust-src" ];
          };
          rustCovToolchain = rustToolchain.override {
            extensions = [ "llvm-tools" "rust-src" ];
          };
          rustPlatform = pkgs.makeRustPlatform {
            cargo = rustToolchain;
            rustc = rustToolchain;
          };

          mkRustWorkspaceSrc = includeTests:
            fs.toSource {
              root = ./.;
              fileset = fs.unions (
                [
                  ./Cargo.toml
                  ./Cargo.lock
                ]
                ++ pkgs.lib.optionals includeTests [
                  (noBytecode ./config)
                  ./tools/pa/pa_cal.cfg
                ]
                ++ pkgs.lib.concatMap
                  (name:
                    let dir = ./. + "/${name}"; in
                    [
                      (dir + "/Cargo.toml")
                      (dir + "/src")
                      (fs.maybeMissing (dir + "/build.rs"))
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
            mkRustWorkspaceSrc
            ;
        };
    in
    {
      packages = forAllSystems (pkgs:
        let
          fs = pkgs.lib.fileset;
          helpers = mkHelpers pkgs;

          # Build and ABI-verify the multi-call static ARMv7 Cortex-A7 musl binary (k2bin).
          k2-bins = helpers.rustPlatform.buildRustPackage {
            pname = "k2-openklipper-bins";
            version = workspaceVersion;
            src = helpers.mkRustWorkspaceSrc false;
            cargoLock.lockFile = ./Cargo.lock;

            nativeBuildInputs = [
              pkgs.python3
              pkgs.binutils
            ];

            doCheck = false;

            # Link pure-Rust k2bin with rust-lld + Rust's self-contained upstream musl libc.a
            # (futex-backed mallocng; zero C/CMake/Zig cross-compiler deps).
            CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_LINKER = "rust-lld";
            CARGO_TARGET_ARMV7_UNKNOWN_LINUX_MUSLEABIHF_RUSTFLAGS = "-C target-cpu=cortex-a7 -C target-feature=+crt-static -C link-self-contained=yes";

            buildPhase = ''
              runHook preBuild
              export HOME="$TMPDIR"
              cargo build --release --offline -p k2bin --bin k2bin --target armv7-unknown-linux-musleabihf
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              install -Dm755 "target/armv7-unknown-linux-musleabihf/release/k2bin" "$out/bin/k2bin"
              python3 ${./nix/verify-arm-musl.py} "$out/bin/k2bin"
              for bin in k2host ${pkgs.lib.concatStringsSep " " k2RustBinCrates}; do
                ln -s k2bin "$out/bin/$bin"
              done
              runHook postInstall
            '';
          };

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

          # Zero-dependency #![no_std] pure-Rust ARM Cortex-M4 (GD32F303RET6 / GD32F303CBT6)
          # Klipper step-generation firmware for K2/K2 Plus `mcu` (`mcu0`) and `nozzle_mcu` (`noz0`).
          k2mcu-fw = helpers.rustPlatform.buildRustPackage {
            pname = "k2mcu-fw";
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
              CARGO_TARGET_THUMBV7EM_NONE_EABI_RUSTFLAGS="-C target-cpu=cortex-m4" \
                cargo build --release --offline -p k2mcu-fw --target thumbv7em-none-eabi
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              mkdir -p "$out/share/k2mcu"
              for spec in \
                "k2mcu_main_gd32f303xe:k2mcu-main-gd32f303xe.bin:mcu0:k2mc_001_002" \
                "k2mcu_noz_gd32f303xb:k2mcu-noz-gd32f303xb.bin:noz0:k2nz_001_002"; do
                IFS=":" read -r bin_name out_bin target tag <<< "$spec"
                elf_src="target/thumbv7em-none-eabi/release/$bin_name"
                elf_dst="$out/share/k2mcu/''${bin_name}.elf"
                raw_bin="$TMPDIR/''${bin_name}.raw.bin"
                stamped_bin="$out/share/k2mcu/$out_bin"

                install -Dm644 "$elf_src" "$elf_dst"
                llvm-objcopy -O binary "$elf_src" "$raw_bin"
                python3 ${./tools/mcu/k2mcu_image.py} stamp "$raw_bin" "$stamped_bin" --target "$target" --tag "$tag"
                python3 ${./nix/verify-gd32f303-fw.py} "$elf_dst" "$stamped_bin" "$target" "$tag"
              done
              python3 ${./tools/mcu/k2mcu_image.py} inspect "$out/share/k2mcu/k2mcu-main-gd32f303xe.bin" --expected-target mcu0 --require-stamped --json > "$out/share/k2mcu/k2mcu-main-gd32f303xe.manifest.json"
              python3 ${./tools/mcu/k2mcu_image.py} inspect "$out/share/k2mcu/k2mcu-noz-gd32f303xb.bin" --expected-target noz0 --require-stamped --json > "$out/share/k2mcu/k2mcu-noz-gd32f303xb.manifest.json"
              runHook postInstall
            '';
          };

          # Offline RV32EC (`riscv32e-unknown-none-elf` + `+c`) sysroot (`libcore` +
          # `libcompiler_builtins`) built from the pinned `rust-src` component for `CH32V003`.
          rv32ec-sysroot = pkgs.runCommand "k2-rv32ec-sysroot" {
            nativeBuildInputs = [ helpers.rustToolchain ];
          } ''
            set -euo pipefail
            TC="${helpers.rustToolchain}"
            HOST_TARGET="${pkgs.stdenv.hostPlatform.rust.rustcTarget}"
            RUSTSRC="$TC/lib/rustlib/src/rust/library"
            mkdir -p "$out/lib/rustlib/riscv32e-unknown-none-elf/lib"
            ln -s "$TC/lib/rustlib/$HOST_TARGET" "$out/lib/rustlib/$HOST_TARGET"
            for f in "$TC/lib/"*.so*; do
              ln -s "$f" "$out/lib/$(basename "$f")" 2>/dev/null || true
            done

            RUSTC_BOOTSTRAP=1 rustc \
              --crate-name core --edition=2024 "$RUSTSRC/core/src/lib.rs" \
              --crate-type=rlib --target=riscv32e-unknown-none-elf \
              -C target-feature=+c -C opt-level=z -C panic=abort -C embed-bitcode=yes \
              -C metadata=k2beltcore -C extra-filename=-k2beltcore \
              --cap-lints=allow -Z force-unstable-if-unmarked \
              -o "$out/lib/rustlib/riscv32e-unknown-none-elf/lib/libcore-k2beltcore.rlib"

            RUSTC_BOOTSTRAP=1 rustc \
              --crate-name compiler_builtins --edition=2024 \
              "$RUSTSRC/compiler-builtins/compiler-builtins/src/lib.rs" \
              --crate-type=rlib --target=riscv32e-unknown-none-elf \
              -C target-feature=+c -C opt-level=z -C panic=abort -C embed-bitcode=yes \
              --cfg 'feature="compiler-builtins"' \
              --cfg 'feature="mem"' \
              --cfg 'feature="rustc-dep-of-std"' \
              --extern core="$out/lib/rustlib/riscv32e-unknown-none-elf/lib/libcore-k2beltcore.rlib" \
              -C metadata=k2beltcb -C extra-filename=-k2beltcb \
              --cap-lints=allow -Z force-unstable-if-unmarked \
              -o "$out/lib/rustlib/riscv32e-unknown-none-elf/lib/libcompiler_builtins-k2beltcb.rlib"
          '';

          # Zero-dependency #![no_std] pure-Rust RV32EC (WCH CH32V003 QingKe V2A)
          # auto belt tensioner firmware (`0x21` X / `0x22` Y, strictly <= 7,168 B).
          k2belt-fw = helpers.rustPlatform.buildRustPackage {
            pname = "k2belt-fw";
            version = workspaceVersion;
            src = helpers.mkRustWorkspaceSrc false;
            cargoLock.lockFile = ./Cargo.lock;
            auditable = false;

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
              CARGO_TARGET_RISCV32E_UNKNOWN_NONE_ELF_RUSTFLAGS="--sysroot=${rv32ec-sysroot} -C target-feature=+c -C opt-level=z" \
                cargo build --release --offline -p k2belt-fw --target riscv32e-unknown-none-elf
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              mkdir -p "$out/share/k2belt"
              elf_src="target/riscv32e-unknown-none-elf/release/k2belt_ch32v003"
              elf_dst="$out/share/k2belt/k2belt_ch32v003.elf"
              raw_bin="$TMPDIR/k2belt_ch32v003.raw.bin"
              stamped_bin="$out/share/k2belt/k2belt-ch32v003.bin"

              install -Dm644 "$elf_src" "$elf_dst"
              llvm-objcopy -O binary "$elf_src" "$raw_bin"
              python3 ${./tools/belt/k2belt_image.py} stamp "$raw_bin" "$stamped_bin" --tag k2b0_023_002
              python3 ${./nix/verify-ch32v003-fw.py} "$elf_dst" "$stamped_bin" k2b0_023_002
              python3 ${./tools/belt/k2belt_image.py} inspect "$stamped_bin" --require-stamped --json > "$out/share/k2belt/k2belt-ch32v003.manifest.json"
              runHook postInstall
            '';
          };

          # Zero-dependency #![no_std] pure-Rust ARM Cortex-M23 (GigaDevice GD32E230)
          # side-spool RFID reader firmware (`0x11`, FM175XX I2C + AES-128-ECB).
          k2rfid-fw = helpers.rustPlatform.buildRustPackage {
            pname = "k2rfid-fw";
            version = workspaceVersion;
            src = helpers.mkRustWorkspaceSrc false;
            cargoLock.lockFile = ./Cargo.lock;
            auditable = false;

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
              CARGO_TARGET_THUMBV8M_BASE_NONE_EABI_RUSTFLAGS="-C target-cpu=cortex-m23 -C opt-level=z" \
                cargo build --release --offline -p k2rfid-fw --target thumbv8m.base-none-eabi
              runHook postBuild
            '';

            installPhase = ''
              runHook preInstall
              mkdir -p "$out/share/k2rfid"
              elf_src="target/thumbv8m.base-none-eabi/release/k2rfid_gd32e230"
              elf_dst="$out/share/k2rfid/k2rfid_gd32e230.elf"
              raw_bin="$TMPDIR/k2rfid_gd32e230.raw.bin"
              stamped_bin="$out/share/k2rfid/k2rfid-gd32e230.bin"

              install -Dm644 "$elf_src" "$elf_dst"
              llvm-objcopy -O binary "$elf_src" "$raw_bin"
              python3 ${./tools/rfid/k2rfid_image.py} stamp "$raw_bin" "$stamped_bin" --tag k2r0_010_004
              python3 ${./nix/verify-gd32e230-fw.py} "$elf_dst" "$stamped_bin" k2r0_010_004
              python3 ${./tools/rfid/k2rfid_image.py} inspect "$stamped_bin" --require-stamped --json > "$out/share/k2rfid/k2rfid-gd32e230.manifest.json"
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
            ];

            dontConfigure = true;
            dontBuild = true;
            dontFixup = true;

            installPhase = ''
              runHook preInstall
              python3 tools/assemble.py \
                --source-root "$PWD" \
                --out "$out" \
                --bins-dir "${k2-bins}/bin" \
                --mainsail "${mainsail}" \
                --k2mcu-fw "${k2mcu-fw}/share/k2mcu" \
                --k2foc-fw "${k2foc-fw}/share/k2foc" \
                --k2belt-fw "${k2belt-fw}/share/k2belt" \
                --k2rfid-fw "${k2rfid-fw}/share/k2rfid" \
                --git-rev "${self.shortRev or self.dirtyShortRev or "dirty"}" \
                --kernel-version "6.18.64-k2plus"

              for f in \
                k2bin/k2bin \
                k2klippy/k2klippy \
                k2init/k2init \
                k2raker/k2raker \
                k2cam/k2cam \
                k2busd/k2busd \
                k2gcode/k2gcode \
                k2pa/k2pa \
                k2screen/k2screen \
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
              for fw in \
                firmware/k2mcu/k2mcu-main-gd32f303xe.bin \
                firmware/k2mcu/k2mcu-main-gd32f303xe.manifest.json \
                firmware/k2mcu/k2mcu-noz-gd32f303xb.bin \
                firmware/k2mcu/k2mcu-noz-gd32f303xb.manifest.json \
                firmware/k2foc/k2foc-023-axis.bin \
                firmware/k2foc/k2foc-023-axis.manifest.json \
                firmware/k2foc/k2foc-022-extruder.bin \
                firmware/k2foc/k2foc-022-extruder.manifest.json \
                firmware/k2belt/k2belt-ch32v003.bin \
                firmware/k2belt/k2belt-ch32v003.manifest.json \
                firmware/k2rfid/k2rfid-gd32e230.bin \
                firmware/k2rfid/k2rfid-gd32e230.manifest.json; do
                if [ ! -f "$out/$fw" ]; then
                  echo "FAIL: bundle/$fw missing from firmware payload" >&2
                  exit 1
                fi
              done
              if find "$out/firmware" -name "*.elf" | grep -q .; then
                echo "FAIL: raw .elf debug images must not be packed into runtime bundle" >&2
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

          # Declarative Nix-built 100% Pure-Rust + BusyBox ARMv7 zstd SquashFS OS
          # (k2init/k2klippy/k2raker/k2cam/k2busd/k2screen/k2splash + Dropbear + wpa_supplicant; zero Python, zero C++ UI).
          rootfs-k2plus = import ./nix/rootfs-k2plus.nix {
            inherit pkgs bundle;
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
            k2-bins
            k2foc-fw
            k2mcu-fw
            k2belt-fw
            k2rfid-fw
            mainsail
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
            K2FOC_FW_DIR = "${self.packages.${pkgs.stdenv.hostPlatform.system}.k2foc-fw}/share/k2foc";
            K2MCU_FW_DIR = "${self.packages.${pkgs.stdenv.hostPlatform.system}.k2mcu-fw}/share/k2mcu";
            K2BELT_FW_DIR = "${self.packages.${pkgs.stdenv.hostPlatform.system}.k2belt-fw}/share/k2belt";
            K2RFID_FW_DIR = "${self.packages.${pkgs.stdenv.hostPlatform.system}.k2rfid-fw}/share/k2rfid";

            doCheck = false;

            buildPhase = ''
              runHook preBuild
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
              runHook postInstall
            '';
          };

          hostBinEnv = {
            K2BIN_BIN = "${rust-tests}/bin/k2bin";
          } // (pkgs.lib.listToAttrs (map
            (name: {
              name = "${pkgs.lib.toUpper name}_BIN";
              value = "${rust-tests}/bin/${name}";
            })
            k2RustBinCrates));
        in
        {
          inherit rust-tests;
          k2foc-fw = self.packages.${pkgs.stdenv.hostPlatform.system}.k2foc-fw;
          k2mcu-fw = self.packages.${pkgs.stdenv.hostPlatform.system}.k2mcu-fw;
          k2belt-fw = self.packages.${pkgs.stdenv.hostPlatform.system}.k2belt-fw;
          k2rfid-fw = self.packages.${pkgs.stdenv.hostPlatform.system}.k2rfid-fw;

          # Host Python test suite assembled directly without forcing ARMv7
          # cross-compilation (k2-bins) or Node.js Mainsail builds.
          unit-tests = pkgs.runCommand "k2-openklipper-unit-tests" ({
            nativeBuildInputs = [
              helpers.pythonTestEnv
              pkgs.bash
              pkgs.cpio
            ];
          } // hostBinEnv) ''
            python3 "${helpers.appSource}/tools/assemble.py" \
              --source-root "${helpers.appSource}" \
              --out "$TMPDIR/tree" \
              --bins-dir "${rust-tests}/bin" \
              --k2mcu-fw "${self.packages.${pkgs.stdenv.hostPlatform.system}.k2mcu-fw}/share/k2mcu" \
              --k2foc-fw "${self.packages.${pkgs.stdenv.hostPlatform.system}.k2foc-fw}/share/k2foc" \
              --k2belt-fw "${self.packages.${pkgs.stdenv.hostPlatform.system}.k2belt-fw}/share/k2belt" \
              --k2rfid-fw "${self.packages.${pkgs.stdenv.hostPlatform.system}.k2rfid-fw}/share/k2rfid" \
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
              ${./os/bin/k2-flash-mcu} \
              ${./os/bin/k2-flash-fleet} \
              ${./os/bin/k2-fleet-autoheal} \
              ${./os/bin/k2-power} \
              ${./os/bin/k2-usb-mount} \
              ${./os/bin/k2-v4l-hotplug} \
              ${./os/bin/storage-links.sh} \
              ${./os/bin/udhcpc-script} \
              ${./os/bin/wpa-udhcpc-action} \
              ${./os/s6/services/dropbear/run} \
              ${./os/s6/services/getty/run} \
              ${./os/s6/services/k2screen/run} \
              ${./os/s6/services/k2cam/run} \
              ${./os/s6/services/k2host/run} \
              ${./os/s6/services/net-eth0/run} \
              ${./os/s6/services/net-wlan0/run} \
              ${./os/s6/services/ntpd/run}
            touch "$out"
          '';

          sysml-docs = pkgs.runCommand "k2-openklipper-sysml-docs" {
            nativeBuildInputs = [ pkgs.python3 ];
          } ''
            python3 ${./tools/check_sysml.py} --root ${self}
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
                  pkgs.cpio
                  pkgs.bash
                  pkgs.git
                ];
                text = ''
                  export K2FOC_FW_DIR="${packages.k2foc-fw}/share/k2foc"
                  export K2MCU_FW_DIR="${packages.k2mcu-fw}/share/k2mcu"
                  export K2BELT_FW_DIR="${packages.k2belt-fw}/share/k2belt"
                  export K2RFID_FW_DIR="${packages.k2rfid-fw}/share/k2rfid"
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
              pkgs.gnumake
              pkgs.cpio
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
              echo "  Deploy:   nix run '.?submodules=1#deploy-os' -- --host k2plus.localdomain --dry-run"
            '';
          };
        }
      );
    };
}
