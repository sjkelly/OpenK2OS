{ pkgs
, kernel-k2plus
, rootfs-k2plus
, boardName ? "CR0CN240110C10"
, releaseStamp ? "202612090000"
, otaVersion ? "1.2.0.0"
}:

let
  version = pkgs.lib.strings.trim (builtins.readFile ../VERSION);
  imgFileName = "${boardName}_R_${releaseStamp}_ota_img_V${otaVersion}.img";
in
pkgs.stdenvNoCC.mkDerivation {
  pname = "k2plus-openklipper-usb-ota";
  inherit version;

  dontUnpack = true;
  dontConfigure = true;
  dontFixup = true;

  nativeBuildInputs = [
    pkgs.python3
    pkgs.cpio
  ];

  buildPhase = ''
    runHook preBuild
    mkdir -p "$out"
    python3 ${./mk-usb-ota.py} \
      --boot-slot-a "${kernel-k2plus}/boot-slotA.img" \
      --boot-slot-b "${kernel-k2plus}/boot-slotB.img" \
      --rootfs "${rootfs-k2plus}/rootfs-k2plus.sqfs" \
      --ota-version "${otaVersion}" \
      --out "$out/${imgFileName}"
    ln -s "${imgFileName}" "$out/k2plus-openklipper-usb-ota.img"
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    runHook postInstall
  '';
}
