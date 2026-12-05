{ pkgs
, src
, hooksFile
, k2OpenklipperPrinterDb
, settingsExample
, envExample
}:

let
  bootlinTarball = pkgs.fetchurl {
    url = "https://toolchains.bootlin.com/downloads/releases/toolchains/armv7-eabihf/tarballs/armv7-eabihf--musl--stable-2024.02-1.tar.bz2";
    hash = "sha256-iLXwQZDglZab1Ppf+0MiGB8jEbCeB11u4T106I57/zI=";
  };

  zlibTarball = pkgs.fetchurl {
    url = "https://github.com/madler/zlib/releases/download/v1.3.2/zlib-1.3.2.tar.gz";
    hash = "sha256-uzKaCizQJ00FUZ1hxmfAYuBpkNcuEl7i36jeZPARnRY=";
  };

  opensslTarball = pkgs.fetchurl {
    url = "https://www.openssl.org/source/openssl-1.1.1w.tar.gz";
    hash = "sha256-zzCYlQy02FOtlcCEHx+cbT3BAtzPys1SHZOSUgi3asg=";
  };

  # Bootlin armv7-eabihf musl GCC toolchain + static zlib & OpenSSL in sysroot
  # (mirrors upstream HelixScreen docker/Dockerfile.k2 reproducibly in Nix).
  armMuslToolchain = pkgs.stdenv.mkDerivation {
    pname = "k2-bootlin-arm-musl-toolchain";
    version = "2024.02-1";

    dontUnpack = true;
    dontConfigure = true;
    dontStrip = true;

    nativeBuildInputs = [
      pkgs.autoPatchelfHook
      pkgs.bzip2
      pkgs.gnutar
      pkgs.gzip
      pkgs.gnumake
      pkgs.perl
    ];

    buildInputs = [
      pkgs.stdenv.cc.cc.lib
      pkgs.zlib
      pkgs.libxcrypt-legacy
    ];

    # Only patch host x86_64 executables/libs in the toolchain; never touch ARM target sysroot ELFs.
    autoPatchelfIgnoreMissingDeps = [ ];

    buildPhase = ''
      runHook preBuild
      mkdir -p "$out"
      tar -xjf ${bootlinTarball} --strip-components=1 -C "$out"

      # Relocate Bootlin scripts & patch host ELF interpreters/rpaths before invoking the compiler.
      if [ -x "$out/relocate-sdk.sh" ]; then
        (cd "$out" && ./relocate-sdk.sh) || true
      fi

      # Patch host x86_64 ELF binaries & host libs (Bootlin ships gmp/mpfr/mpc/python3.11 in $out/lib).
      # Never touch ARM target sysroot ($out/arm-buildroot-linux-musleabihf/sysroot) or target lib/gcc/*.
      addAutoPatchelfSearchPath "$out/lib"
      for dir in "$out/lib" "$out/bin" "$out/libexec" "$out/arm-buildroot-linux-musleabihf/bin"; do
        [ -d "$dir" ] && autoPatchelf "$dir"
      done

      export PATH="$out/bin:$PATH"
      SYSROOT="$out/arm-buildroot-linux-musleabihf/sysroot/usr"

      # Build static zlib 1.3.2 into target sysroot
      mkdir -p "$TMPDIR/zlib"
      tar -xzf ${zlibTarball} --strip-components=1 -C "$TMPDIR/zlib"
      (
        cd "$TMPDIR/zlib"
        CHOST=arm-buildroot-linux-musleabihf \
        CC=arm-buildroot-linux-musleabihf-gcc \
        AR=arm-buildroot-linux-musleabihf-gcc-ar \
        RANLIB=arm-buildroot-linux-musleabihf-gcc-ranlib \
        ./configure --static --prefix="$SYSROOT"
        make -j"$NIX_BUILD_CORES"
        make install
      )

      # Build static OpenSSL 1.1.1w into target sysroot
      mkdir -p "$TMPDIR/openssl"
      tar -xzf ${opensslTarball} --strip-components=1 -C "$TMPDIR/openssl"
      (
        cd "$TMPDIR/openssl"
        perl ./Configure linux-armv4 no-shared no-tests \
          --cross-compile-prefix=arm-buildroot-linux-musleabihf- \
          --prefix="$SYSROOT"
        make -j"$NIX_BUILD_CORES"
        make install_sw
      )
      runHook postBuild
    '';

    installPhase = ''
      runHook preInstall
      runHook postInstall
    '';

    dontAutoPatchelf = true;
    dontFixup = true;
  };

  pythonImgEnv = pkgs.python3.withPackages (ps: [
    ps.pillow
    ps.pypng
    ps.lz4
  ]);

  helixVersion = pkgs.lib.strings.trim (builtins.readFile "${src}/VERSION.txt");
in
pkgs.stdenvNoCC.mkDerivation {
  pname = "helixscreen-k2";
  version = helixVersion;

  inherit src;

  nativeBuildInputs = [
    pythonImgEnv
    pkgs.bash
    pkgs.gnumake
    pkgs.cmake
    pkgs.autoconf
    pkgs.automake
    pkgs.libtool
    pkgs.m4
    pkgs.pkg-config
    pkgs.flex
    pkgs.bison
    pkgs.perl
    pkgs.file
    pkgs.which
    pkgs.findutils
    pkgs.gnused
    pkgs.gnugrep
    pkgs.gawk
    pkgs.coreutils
    pkgs.diffutils
    pkgs.patch
    pkgs.git
    pkgs.binutils
    pkgs.imagemagick
  ];

  dontConfigure = true;
  dontFixup = true;
  dontStrip = true;

  buildPhase = ''
    runHook preBuild
    export HOME="$TMPDIR"
    # Put Nix host tools (python3, autoreconf, pkg-config, etc.) ahead of Bootlin's
    # bundled host tools so only arm-buildroot-linux-musleabihf-* resolves from Bootlin.
    export PATH="$PATH:${armMuslToolchain}/bin"

    # Preserve target runtime script shebangs (#!/bin/sh) before patching build-time scripts for Nix sandbox.
    cp scripts/helix-launcher.sh "$TMPDIR/helix-launcher.sh"
    patchShebangs --build scripts/ lib/

    export CROSS_COMPILE=arm-buildroot-linux-musleabihf-
    export CC=arm-buildroot-linux-musleabihf-gcc
    export CXX=arm-buildroot-linux-musleabihf-g++
    export AR=arm-buildroot-linux-musleabihf-gcc-ar
    export RANLIB=arm-buildroot-linux-musleabihf-gcc-ranlib
    export STRIP=arm-buildroot-linux-musleabihf-strip
    export LD=arm-buildroot-linux-musleabihf-ld
    export PKG_CONFIG_LIBDIR="${armMuslToolchain}/arm-buildroot-linux-musleabihf/sysroot/usr/lib/pkgconfig"
    unset PKG_CONFIG_PATH

    make SHELL="${pkgs.bash}/bin/bash" \
      PLATFORM_TARGET=k2 \
      SKIP_OPTIONAL_DEPS=1 \
      CROSS_COMPILE=arm-buildroot-linux-musleabihf- \
      CC=arm-buildroot-linux-musleabihf-gcc \
      CXX=arm-buildroot-linux-musleabihf-g++ \
      AR=arm-buildroot-linux-musleabihf-gcc-ar \
      RANLIB=arm-buildroot-linux-musleabihf-gcc-ranlib \
      STRIP=arm-buildroot-linux-musleabihf-strip \
      LD=arm-buildroot-linux-musleabihf-ld \
      -j"$NIX_BUILD_CORES"

    # Pre-render LVGL binary splash + printer artwork for instant embedded startup.
    mkdir -p build/assets/images/prerendered build/assets/images/printers/prerendered
    OUTPUT_DIR=build/assets/images/prerendered TARGET_SIZES=medium bash ./scripts/regen_images.sh
    python3 scripts/gen_splash_3d.py --output-dir build/assets/images/prerendered --sizes medium
    OUTPUT_DIR=build/assets/images/printers/prerendered bash ./scripts/regen_printer_images.sh
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p "$out/bin" "$out/config/printer_database.d" "$out/platform" "$out/certs" "$out/assets"

    # Core static ARMv7 binaries + launcher (no ustreamer; k2cam owns the camera)
    install -Dm755 build/k2/bin/helix-screen "$out/bin/helix-screen"
    install -Dm755 build/k2/bin/helix-splash "$out/bin/helix-splash"
    install -Dm755 build/k2/bin/helix-watchdog "$out/bin/helix-watchdog"
    install -Dm755 "$TMPDIR/helix-launcher.sh" "$out/bin/helix-launcher.sh"

    # UI XML & config scaffolding
    cp -r ui_xml "$out/ui_xml"
    cp -r config/. "$out/config/"
    rm -f "$out/config/settings.json" "$out/config/settings-test.json" \
          "$out/config/helixconfig.json" "$out/config/helixconfig-test.json" \
          "$out/config/helixscreen-ustreamer-k2.sh" \
          "$out/config/k2-webserver.init" "$out/config/creality-backend.init" \
          "$out/config/helixscreen.service" "$out/config/helixscreen-update.service" \
          "$out/config/helixscreen-update.path"

    # Runtime assets (excluding dev/test/source fonts)
    for d in assets/*; do
      [ -d "$d" ] || continue
      case "$(basename "$d")" in
        test_gcodes|test_timelapse) continue ;;
      esac
      cp -r "$d" "$out/assets/"
    done
    [ -f assets/filaments.json ] && cp assets/filaments.json "$out/assets/"
    find "$out/assets/fonts" -name '*.c' -o -name '*.ttf' -o -name '*.otf' | xargs -r rm -f
    find "$out/assets" -name '*.icns' -o -name 'mdi-icon-metadata*' -o -name '.clang-format' -o -name '.DS_Store' | xargs -r rm -f

    # Pre-rendered LVGL .bin splash and printer artwork
    mkdir -p "$out/assets/images/prerendered" "$out/assets/images/printers/prerendered"
    cp -r build/assets/images/prerendered/. "$out/assets/images/prerendered/"
    cp -r build/assets/images/printers/prerendered/. "$out/assets/images/printers/prerendered/"

    # CA certificates bundle
    cp "${pkgs.cacert}/etc/ssl/certs/ca-bundle.crt" "$out/certs/ca-certificates.crt"

    # K2-OpenKlipper integration overlays (hooks, printer DB, default config examples)
    install -Dm755 ${hooksFile} "$out/platform/hooks.sh"
    install -Dm755 ${hooksFile} "$out/assets/config/platform/hooks-k2-openklipper.sh"
    install -Dm644 ${k2OpenklipperPrinterDb} "$out/config/printer_database.d/k2_openklipper.json"
    install -Dm644 ${settingsExample} "$out/config/settings.json.k2-openklipper"
    install -Dm644 ${envExample} "$out/config/helixscreen.env.k2-openklipper"

    # Clean release metadata
    cat > "$out/release_info.json" <<EOF
{
  "version": "${helixVersion}",
  "platform": "k2",
  "source": "K2-OpenKlipper Nix build"
}
EOF
    runHook postInstall
  '';
}
