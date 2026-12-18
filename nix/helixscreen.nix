{ pkgs
, hooksFile ? ../os/etc/helixscreen/hooks-k2-openklipper.sh
, printerDbFile ? ../os/etc/helixscreen/k2_openklipper.json
, keepLocales ? []
}:

let
  version = "1.1.2";
  arm = pkgs.pkgsCross.armv7l-hf-multiplatform;
  crossPrefix = arm.stdenv.cc.targetPrefix;

  buildPython = pkgs.python3.withPackages (ps: [
    ps.pillow
    ps.pypng
    ps.lz4
    ps.pyyaml
  ]);

  src = pkgs.fetchFromGitHub {
    owner = "prestonbrown";
    repo = "helixscreen";
    rev = "v${version}";
    fetchSubmodules = true;
    hash = "sha256-6UPCGnofZtTAudrLrTYY5ADDZZ43XMpSWwFU62bEhVw=";
  };

  # Stage 1: Pure C++/LVGL ARMv7 cross-compile (cached independently of K2OS hooks/JSON/assets).
  helixscreenBins = arm.stdenv.mkDerivation {
    pname = "helixscreen-k2-bins";
    inherit version src;

    dontConfigure = true;
    dontFixup = true;

    depsBuildBuild = [ pkgs.buildPackages.stdenv.cc ];
    nativeBuildInputs = [
      pkgs.autoconf
      pkgs.automake
      pkgs.libtool
      pkgs.pkg-config
      pkgs.flex
      pkgs.bison
      pkgs.git
      pkgs.gnumake
      pkgs.bash
      pkgs.binutils
      buildPython
    ];

    buildInputs = [
      arm.zlib
    ];

    postPatch = ''
      patchShebangs scripts lib
      substituteInPlace Makefile \
        --replace-fail "SHELL := /bin/bash" "SHELL := ${pkgs.bash}/bin/bash"
      # Build only helix-screen (k2splash replaces helix-splash; s6 replaces helix-watchdog)
      substituteInPlace mk/rules.mk \
        --replace-fail 'splash watchdog $(TARGET) strip $(EGL_RUNG_GOALS) $(IMPLIB_GOALS) bluetooth-plugin' '$(TARGET)'
      # Firmware (k2raker) natively implements HelixPrint; suppress install.sh probe warnings
      substituteInPlace src/system/helix_plugin_installer.cpp \
        --replace-fail 'bool HelixPluginInstaller::firmware_owns_plugin() const {' 'bool HelixPluginInstaller::firmware_owns_plugin() const { return true;' \
        --replace-fail 'spdlog::warn("[PluginInstaller] install.sh not found below exe dir {}", exe_dir);' 'spdlog::debug("[PluginInstaller] install.sh not found below exe dir {}", exe_dir);'
      # Fix upstream v1.1.2 !HELIX_HAS_TIMELAPSE_VIEWER stub block missing helix:: namespace & vtable slot
      substituteInPlace src/ui/ui_overlay_timelapse_videos.cpp \
        --replace-fail 'void init_global_timelapse_videos(IMoonrakerAPI* api)' 'void init_global_timelapse_videos(helix::IMoonrakerAPI* api)' \
        --replace-fail 'TimelapseVideosOverlay::TimelapseVideosOverlay(IMoonrakerAPI* api) : api_(api) {}' 'TimelapseVideosOverlay::TimelapseVideosOverlay(helix::IMoonrakerAPI* api) : api_(api) {} void TimelapseVideosOverlay::register_callbacks() {} void TimelapseVideosOverlay::open_video(const std::string&) {}'
    '';

    buildPhase = ''
      runHook preBuild
      export HOME="$TMPDIR"
      export PYTHON="${buildPython}/bin/python3"

      # Cap C++17 template compilation concurrency on memory-constrained hosts
      # (<12 GiB RAM -> max 3 concurrent g++ workers with DBGLEVEL=0 -> ~1.1 GiB peak).
      JOBS="$NIX_BUILD_CORES"
      MEM_KB=$(awk '/^MemTotal:/ { print $2 }' /proc/meminfo 2>/dev/null || echo 0)
      if [ "$MEM_KB" -gt 0 ] && [ "$MEM_KB" -lt 12582912 ] && [ "$JOBS" -gt 3 ]; then
        JOBS=3
      fi

      make -j"$JOBS" \
        NPROC="$JOBS" \
        OPT=s \
        DBGLEVEL=0 \
        DEPFLAGS="" \
        "emit-compile-command=" \
        SKIP_COMPILE_COMMANDS=1 \
        PLATFORM_TARGET=k2 \
        SKIP_OPTIONAL_DEPS=1 \
        NO_COLOR=1 \
        HELIX_PACKAGING=1 \
        ENABLE_MOCKS=no \
        ENABLE_SSL=no \
        ENABLE_REMOTE_CONTROL=no \
        ENABLE_DIAGNOSTIC_UPLOADS=no \
        ENABLE_SCREENSAVER=no \
        HELIX_HAS_PLUGINS=0 \
        HELIX_HAS_LABEL_PRINTER=0 \
        HELIX_HAS_IFS=0 \
        HELIX_HAS_ACE=0 \
        HELIX_HAS_QIDI=0 \
        HELIX_HAS_SNAPMAKER=0 \
        HELIX_HAS_TIMELAPSE_VIEWER=0 \
        HELIX_HAS_SIDE_BAND=0 \
        HELIX_HAS_IMAGE_TAGGER=0 \
        HELIX_HAS_HIDPI_FONTS=0 \
        FONT_TIERS="medium" \
        HELIX_GIT_HASH="v${version}-k2os" \
        CROSS_COMPILE="${crossPrefix}" \
        CC="${crossPrefix}gcc" \
        CXX="${crossPrefix}g++" \
        AR="${crossPrefix}ar" \
        RANLIB="${crossPrefix}ranlib" \
        STRIP="${crossPrefix}strip" \
        LD="${crossPrefix}ld" \
        TARGET_CFLAGS="-march=armv7-a -mtune=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard -Os -ffunction-sections -fdata-sections -fmerge-all-constants -fno-ident -Wno-psabi -w -DHELIX_RELEASE_BUILD -DHELIX_PLATFORM_K2" \
        TARGET_LDFLAGS="-Wl,--gc-sections -Wl,-O2 -Wl,--as-needed -Os -Wl,--dynamic-linker=/lib/ld-linux-armhf.so.3 -Wl,-rpath,/lib" \
        all

      "${crossPrefix}strip" --strip-unneeded build/k2/bin/helix-screen

      # Verify ARMv7 ELF32 ABI and ensure only base K2OS /lib shared libraries are required
      python3 - build/k2/bin/helix-screen <<'PY'
      import re, subprocess, sys
      allowed = {
          "libc.so.6",
          "libstdc++.so.6",
          "libgcc_s.so.1",
          "libm.so.6",
          "libpthread.so.0",
          "libdl.so.2",
          "librt.so.1",
          "libz.so.1",
          "ld-linux-armhf.so.3",
      }
      for path in sys.argv[1:]:
          out = subprocess.check_output(["${crossPrefix}readelf", "-h", "-l", "-d", path], text=True)
          if "ELF32" not in out or "Machine:                           ARM" not in out:
              sys.exit(f"ERROR: {path} is not an ARM ELF32 binary")
          if "/lib/ld-linux-armhf.so.3" not in out:
              sys.exit(f"ERROR: {path} does not use /lib/ld-linux-armhf.so.3 PT_INTERP")
          needed = set(re.findall(r"Shared library: \[([^\]]+)\]", out))
          unexpected = needed - allowed
          if unexpected:
              sys.exit(f"ERROR: {path} links unexpected shared libraries: {sorted(unexpected)}")
          print(f"Verified {path}: interp=/lib/ld-linux-armhf.so.3 needed={sorted(needed)}")
      PY
      runHook postBuild
    '';

    installPhase = ''
      runHook preInstall
      mkdir -p "$out/bin" "$out/translations"
      for b in helix-screen; do
        install -Dm755 "build/k2/bin/$b" "$out/bin/$b"
      done
      if [ -d ui_xml/translations ]; then
        cp -r ui_xml/translations/. "$out/translations/"
      fi
      runHook postInstall
    '';
  };
in
# Stage 2: Fast (~12s) LVGL asset pre-rendering, XML minification, & K2-OpenKlipper config staging.
pkgs.stdenvNoCC.mkDerivation {
  pname = "helixscreen-k2";
  inherit version src;

  dontConfigure = true;
  dontFixup = true;

  nativeBuildInputs = [
    pkgs.bash
    buildPython
  ];

  postPatch = ''
    patchShebangs scripts
    # Modern pypng removed the deprecated Reader.asRGBA8()/asRGB8() aliases
    substituteInPlace scripts/LVGLImage.py \
      --replace-fail ".asRGBA8()" ".asRGBA()"

    # Keep only Creality K2 family + generic fallback printer renders (saves ~14 MiB
    # of Voron/Bambu/Prusa/AD5M/K1/Snapmaker bitmaps and 10x image build time).
    for png in assets/images/printers/*.png; do
      [ -f "$png" ] || continue
      case "$(basename "$png")" in
        creality-k2*.png|generic*.png) ;;
        *) rm -f "$png" ;;
      esac
    done
  '';

  buildPhase = ''
    runHook preBuild
    export HOME="$TMPDIR"
    export PYTHON="${buildPython}/bin/python3"

    # Pre-render 800x480 ('medium') LVGL binary images so zero PNG decoding occurs at boot
    mkdir -p build/assets/images/prerendered build/assets/images/printers/prerendered
    OUTPUT_DIR=build/assets/images/prerendered TARGET_SIZES=medium ./scripts/regen_images.sh
    OUTPUT_DIR=build/assets/images/prerendered ./scripts/regen_placeholder_images.sh
    python3 scripts/gen_splash_3d.py --sizes medium
    OUTPUT_DIR=build/assets/images/printers/prerendered TARGET_SIZES=300 ./scripts/regen_printer_images.sh
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p "$out/bin" "$out/assets" "$out/config.ro/printer_database.d" "$out/platform"

    for b in helix-screen; do
      install -Dm755 "${helixscreenBins}/bin/$b" "$out/bin/$b"
    done

    # Stage generated locale packs + prune unreachable viewport layouts + minify LVGL XML
    cp -r ui_xml "$out/ui_xml"
    chmod -R u+w "$out/ui_xml"
    if [ -d "${helixscreenBins}/translations" ]; then
      mkdir -p "$out/ui_xml/translations"
      cp -r "${helixscreenBins}/translations/." "$out/ui_xml/translations/"
      chmod -R u+w "$out/ui_xml/translations"
    fi
    # Prune translation packs unless explicitly listed in keepLocales (built-in English stays intact).
    for xml_lang in "$out/ui_xml/translations"/*.xml; do
      [ -f "$xml_lang" ] || continue
      case " ${pkgs.lib.concatStringsSep " " keepLocales} " in
        *" $(basename "$xml_lang" .xml) "*) ;;
        *) rm -f "$xml_lang" ;;
      esac
    done
    rm -rf \
      "$out/ui_xml/glyphs_panel.xml" \
      "$out/ui_xml/micro" \
      "$out/ui_xml/micro_portrait" \
      "$out/ui_xml/portrait" \
      "$out/ui_xml/ultrawide"
    rm -f "$out/ui_xml"/*.c "$out/ui_xml"/*.h
    python3 scripts/minify_xml_tree.py "$out/ui_xml"

    # Stage runtime assets (excluding dev/test fixtures, source .ttf/.otf/.c fonts, and tracker audio)
    for d in config fonts images zoneinfo; do
      if [ -d "assets/$d" ]; then
        cp -r "assets/$d" "$out/assets/$d"
      fi
    done
    install -Dm644 assets/filaments.json "$out/assets/filaments.json"
    chmod -R u+w "$out/assets"

    mkdir -p "$out/assets/images/prerendered" "$out/assets/images/printers/prerendered"
    cp -r build/assets/images/prerendered/* "$out/assets/images/prerendered/"
    cp -r build/assets/images/printers/prerendered/* "$out/assets/images/printers/prerendered/"

    find "$out/assets/fonts" \( -name '*.c' -o -name '*.ttf' -o -name '*.otf' -o -name '.clang-format' \) -delete
    # Prune CJK .bin faces above HELIX_MAX_FONT_TIER=3 (medium) / HELIX_HAS_HIDPI_FONTS=0
    # (saves ~5.9 MiB of unreachable glyph bitmaps while preserving full zh/ja support).
    for cjk_unused in \
      noto_sans_cjk_28.bin noto_sans_cjk_32.bin noto_sans_cjk_40.bin noto_sans_cjk_48.bin noto_sans_cjk_64.bin \
      noto_sans_cjk_bold_32.bin noto_sans_cjk_bold_40.bin noto_sans_cjk_bold_48.bin noto_sans_cjk_bold_64.bin \
      noto_sans_cjk_light_14.bin noto_sans_cjk_light_18.bin noto_sans_cjk_light_20.bin \
      noto_sans_cjk_light_26.bin noto_sans_cjk_light_32.bin noto_sans_cjk_light_40.bin; do
      rm -f "$out/assets/fonts/cjk/$cjk_unused"
    done

    find "$out/assets" \( -name '*.icns' -o -name 'mdi-icon-metadata.json.gz' -o -name '.DS_Store' \) -delete
    rm -rf \
      "$out/assets/images/screensaver" \
      "$out/assets/images/orcaslicer test cube.PNG" \
      "$out/assets/images/README-gradient.md" \
      "$out/assets/images/helixscreen-logo-3d-dark.png" \
      "$out/assets/images/helixscreen-logo-3d-light.png" \
      "$out/assets/images/helixscreen-logo.png" \
      "$out/assets/images/helixscreen-alt-logo.png" \
      "$out/assets/images/helixscreen-logo-bounce.png" \
      "$out/assets/images/helix-icon.png"

    # Keep only Creality K2 presets and strip compiled-out vendor AMS artwork
    if [ -d "$out/assets/config/presets" ]; then
      for p in "$out/assets/config/presets"/*; do
        [ -e "$p" ] || continue
        case "$(basename "$p")" in
          k2*.json) ;;
          *) rm -rf "$p" ;;
        esac
      done
    fi
    rm -f "$out/assets/images/ams"/qidi_box* "$out/assets/images/ams"/quattro_box*

    python3 scripts/platform_manifest.py prune-assets k2 "$out"

    # Read-only default templates; /opt/helixscreen/config symlinks to writable /run/helixscreen/config
    for f in perf_budgets.json settings.json.template; do
      if [ -f "config/$f" ]; then
        install -Dm644 "config/$f" "$out/config.ro/$f"
      fi
    done
    if [ -d "config/klipper_includes" ]; then
      cp -r "config/klipper_includes" "$out/config.ro/klipper_includes"
    fi
    install -Dm644 "${printerDbFile}" "$out/config.ro/printer_database.d/k2_openklipper.json"
    # No-op config relink hook (s6 helixscreen/run already manages /run/helixscreen/config symlinks)
    printf '#!/bin/sh\nexit 0\n' > "$out/config.ro/restore-user-config.sh"
    chmod 755 "$out/config.ro/restore-user-config.sh"
    ln -s /run/helixscreen/config "$out/config"

    install -Dm755 "${hooksFile}" "$out/platform/hooks.sh"

    printf '{"project_name":"helixscreen","project_owner":"prestonbrown","version":"v%s","asset_name":"helixscreen-k2.zip","source_built":true}\n' "${version}" \
      > "$out/release_info.json"

    # Stamp immutable assets at epoch @1 so theme_token_scan's racy-stat guard trusts
    # cached XML parses on pass 1 even on offline cold boot before NTP syncs.
    find "$out" -exec touch -h -d "@1" {} +

    runHook postInstall
  '';
}
