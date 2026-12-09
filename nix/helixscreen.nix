{ pkgs
, hooksFile ? ../os/etc/helixscreen/hooks-k2-openklipper.sh
, printerDbFile ? ../os/etc/helixscreen/k2_openklipper.json
}:

let
  version = "1.1.2";
  releaseZip = pkgs.fetchurl {
    url = "https://github.com/prestonbrown/helixscreen/releases/download/v${version}/helixscreen-k2.zip";
    hash = "sha256-9CINX2qJYqwvqiYgmPyH9YKyURIcxajwV07dcLLqNK4=";
  };
in
pkgs.stdenvNoCC.mkDerivation {
  pname = "helixscreen-k2";
  inherit version;

  dontUnpack = true;
  dontConfigure = true;
  dontFixup = true;
  dontStrip = true;

  nativeBuildInputs = [
    pkgs.unzip
    pkgs.python3
    pkgs.binutils
  ];

  buildPhase = ''
    runHook preBuild
    mkdir -p "$TMPDIR/unpacked"
    unzip -q "${releaseZip}" -d "$TMPDIR/unpacked"

    # Verify static ARMv7 hard-float musl binaries (zero dynamic interpreter/libs)
    python3 ${./verify-arm-musl.py} \
      "$TMPDIR/unpacked/bin/helix-screen" \
      "$TMPDIR/unpacked/bin/helix-splash" \
      "$TMPDIR/unpacked/bin/helix-watchdog"
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p "$out/bin" "$out/config.ro/printer_database.d" "$out/platform"

    # Core binaries + launcher (omit ustreamer; k2cam owns the V4L2 H.264 camera)
    for b in helix-screen helix-splash helix-watchdog helix-launcher.sh; do
      install -Dm755 "$TMPDIR/unpacked/bin/$b" "$out/bin/$b"
    done

    # Runtime UI XML, LVGL assets, TLS roots, and release metadata
    cp -r "$TMPDIR/unpacked/ui_xml" "$out/ui_xml"
    cp -r "$TMPDIR/unpacked/assets" "$out/assets"
    cp -r "$TMPDIR/unpacked/certs" "$out/certs"
    install -Dm644 "$TMPDIR/unpacked/release_info.json" "$out/release_info.json"

    # Read-only default templates; /opt/helixscreen/config symlinks to writable
    # /run/helixscreen/config (populated at service start with symlinks into
    # /mnt/UDISK/printer_data_mainline/config/helixscreen for persistent settings).
    for f in perf_budgets.json settings.json.template; do
      if [ -f "$TMPDIR/unpacked/config/$f" ]; then
        install -Dm644 "$TMPDIR/unpacked/config/$f" "$out/config.ro/$f"
      fi
    done
    if [ -d "$TMPDIR/unpacked/config/klipper_includes" ]; then
      cp -r "$TMPDIR/unpacked/config/klipper_includes" "$out/config.ro/klipper_includes"
    fi
    install -Dm644 "${printerDbFile}" "$out/config.ro/printer_database.d/k2_openklipper.json"
    ln -s /run/helixscreen/config "$out/config"

    # K2-OpenKlipper platform hooks (Moonraker :7126 wait & RAM log defaults)
    install -Dm755 "${hooksFile}" "$out/platform/hooks.sh"
    runHook postInstall
  '';
}
