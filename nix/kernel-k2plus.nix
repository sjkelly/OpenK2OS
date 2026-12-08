{ pkgs
, dtsFile
, configFragment
, mkbootimgScript
, kernelPkg ? pkgs.linux
, wirelessRegdb ? pkgs.wireless-regdb
}:

let
  crossPkgs = pkgs.pkgsCross.armv7l-hf-multiplatform;
  crossCC = crossPkgs.buildPackages.gcc;
  crossPrefix = "${crossPkgs.stdenv.cc.targetPrefix}";
in
pkgs.stdenv.mkDerivation {
  pname = "k2plus-mainline-kernel";
  version = "${kernelPkg.version}-k2plus";

  src = kernelPkg.src;

  nativeBuildInputs = [
    crossCC
    pkgs.bc
    pkgs.bison
    pkgs.flex
    pkgs.gnumake
    pkgs.kmod
    pkgs.openssl
    pkgs.perl
    pkgs.pkg-config
    pkgs.python3
    pkgs.dtc
  ];

  # Cross-compiling ARMv7 kernel with host gcc/tools for kconfig/scripts
  dontConfigure = true;
  dontFixup = true;
  dontStrip = true;

  buildPhase = ''
    runHook preBuild

    export ARCH=arm
    export CROSS_COMPILE=${crossPrefix}
    export KBUILD_BUILD_USER=k2openklipper
    export KBUILD_BUILD_HOST=nix
    export KBUILD_BUILD_TIMESTAMP="1970-01-01"

    # Install K2 Plus board DTS into mainline Allwinner DTS directory
    cp ${dtsFile} arch/arm/boot/dts/allwinner/sun8i-t113i-creality-k2plus.dts
    if ! grep -q 'sun8i-t113i-creality-k2plus.dtb' arch/arm/boot/dts/allwinner/Makefile; then
      printf '\ndtb-$(CONFIG_MACH_SUN8I) += sun8i-t113i-creality-k2plus.dtb\n' \
        >> arch/arm/boot/dts/allwinner/Makefile
    fi

    # Base sunxi_defconfig + K2 Plus fragment + built-in signed wireless-regdb
    # (7.3 KiB, enables cfg80211 country=US / 5 GHz active scan before /overlay mounts)
    make sunxi_defconfig
    scripts/kconfig/merge_config.sh -m .config ${configFragment}
    bash scripts/config --set-str EXTRA_FIRMWARE "regulatory.db regulatory.db.p7s"
    bash scripts/config --set-str EXTRA_FIRMWARE_DIR "${wirelessRegdb}/lib/firmware"
    make olddefconfig

    # Guardrail: fail the build immediately if any critical driver/option dropped out
    REQUIRED_OPTS=(
      "CONFIG_ARM_APPENDED_DTB=y"
      "CONFIG_ARM_PSCI=y"
      "CONFIG_ARM_PSCI_FW=y"
      "CONFIG_SMP=y"
      "CONFIG_PREEMPT=y"
      "CONFIG_SUN20I_D1_CCU=y"
      "CONFIG_SUN20I_D1_R_CCU=y"
      "CONFIG_PINCTRL_SUN20I_D1=y"
      "CONFIG_SERIAL_8250_DW=y"
      "CONFIG_SERIAL_8250_NR_UARTS=8"
      "CONFIG_SERIAL_8250_RUNTIME_UARTS=8"
      "CONFIG_MMC_SUNXI=y"
      "CONFIG_PWRSEQ_SIMPLE=y"
      "CONFIG_SQUASHFS=y"
      "CONFIG_SQUASHFS_ZLIB=y"
      "CONFIG_SQUASHFS_ZSTD=y"
      "CONFIG_OVERLAY_FS=y"
      "CONFIG_EXT4_FS=y"
      "CONFIG_BRCMFMAC=y"
      "CONFIG_BRCMFMAC_SDIO=y"
      "CONFIG_RFKILL=y"
      "# CONFIG_CFG80211_DEFAULT_PS is not set"
      'CONFIG_EXTRA_FIRMWARE="regulatory.db regulatory.db.p7s"'
      "CONFIG_DWMAC_SUN8I=y"
      "CONFIG_REALTEK_PHY=y"
      "CONFIG_FB_SIMPLE=y"
      "CONFIG_I2C_MV64XXX=y"
      "CONFIG_TOUCHSCREEN_GOODIX=y"
      "CONFIG_USB_VIDEO_CLASS=y"
      "CONFIG_USB_EHCI_HCD_PLATFORM=y"
      "CONFIG_USB_MUSB_SUNXI=y"
      "CONFIG_GPIO_SYSFS=y"
      "CONFIG_GPIO_SYSFS_LEGACY=y"
      "CONFIG_CGROUPS=y"
      "CONFIG_NAMESPACES=y"
      "CONFIG_ZRAM=y"
      "CONFIG_SUN8I_THERMAL=y"
      "CONFIG_SUNXI_WATCHDOG=y"
      "CONFIG_UNIX98_PTYS=y"
      "CONFIG_IKCONFIG=y"
      "CONFIG_IKCONFIG_PROC=y"
    )
    missing=0
    for opt in "''${REQUIRED_OPTS[@]}"; do
      if ! grep -Fxq "$opt" .config; then
        echo "ERROR: required kernel option missing from resolved .config: $opt" >&2
        grep -E "^#? ?''${opt%%=*}" .config >&2 || true
        missing=1
      fi
    done
    if [ "$missing" -ne 0 ]; then
      exit 1
    fi

    # Compile zImage and K2 Plus DTB
    make -j"$NIX_BUILD_CORES" zImage allwinner/sun8i-t113i-creality-k2plus.dtb

    # Memory-map guardrail: ensure decompressed vmlinux (_end - _text) + relocated
    # zImage + appended DTB stay safely below OP-TEE Secure RAM (0x41900000).
    python3 - <<'PY'
    import os, sys
    st = en = None
    with open("System.map") as f:
        for line in f:
            parts = line.split()
            if len(parts) >= 3:
                if parts[2] == "_text":
                    st = int(parts[0], 16)
                elif parts[2] == "_end":
                    en = int(parts[0], 16)
    if st is None or en is None:
        sys.exit("ERROR: could not find _text/_end in System.map")
    vmlinux_mem = en - st
    z_sz = os.path.getsize("arch/arm/boot/zImage")
    d_sz = os.path.getsize("arch/arm/boot/dts/allwinner/sun8i-t113i-creality-k2plus.dtb")
    reloc_top = 0x40008000 + vmlinux_mem + z_sz + d_sz + 0x100000
    optee_base = 0x41900000
    print(f"Memory-map check: vmlinux_mem={vmlinux_mem/1024/1024:.2f} MiB, zImage+DTB={(z_sz+d_sz)/1024/1024:.2f} MiB, reloc_top=0x{reloc_top:08x} vs OP-TEE=0x{optee_base:08x}")
    if reloc_top >= optee_base:
        sys.exit(f"ERROR: decompressed kernel + zImage relocation (0x{reloc_top:08x}) approaches OP-TEE (0x{optee_base:08x})!")
    PY

    # Package as stock-compatible Android bootimg v2 with appended DTB
    python3 ${mkbootimgScript} \
      --kernel arch/arm/boot/zImage \
      --dtb arch/arm/boot/dts/allwinner/sun8i-t113i-creality-k2plus.dtb \
      --append-dtb \
      --output "$TMPDIR/boot.img"

    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p "$out"
    install -Dm644 "$TMPDIR/boot.img" "$out/boot.img"
    install -Dm644 arch/arm/boot/zImage "$out/zImage"
    install -Dm644 arch/arm/boot/dts/allwinner/sun8i-t113i-creality-k2plus.dtb "$out/sun8i-t113i-creality-k2plus.dtb"
    install -Dm644 .config "$out/config"
    runHook postInstall
  '';
}
