{ pkgs
, dtsFile ? ../kernel/sun8i-t113i-creality-k2plus.dts
, configFragment ? ../kernel/k2plus.config
, mkbootimgScript ? ../kernel/mkbootimg.py
, patchesDir ? ../patches/kernel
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
    pkgs.gnupatch
    pkgs.kmod
    pkgs.lz4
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

    # Apply minimal zero-fuzz kernel patches (T113 cpux PLL bypass + sun20i PWM)
    ${pkgs.lib.optionalString (patchesDir != null) ''
      for pf in ${patchesDir}/*.patch; do
        [ -f "$pf" ] || continue
        echo "Applying kernel patch: $(basename "$pf")"
        patch -p1 --batch --forward --no-backup-if-mismatch -F 0 -i "$pf"
      done
    ''}

    # Install Slot A (rootfsA = /dev/mmcblk0p6) and Slot B (rootfsB = /dev/mmcblk0p7)
    # board DTS variants so one kernel build produces both A/B boot images.
    DTS_DIR=arch/arm/boot/dts/allwinner
    cp ${dtsFile} "$DTS_DIR/sun8i-t113i-creality-k2plus-slotB.dts"
    sed 's|root=/dev/mmcblk0p7|root=/dev/mmcblk0p6|g' \
      "$DTS_DIR/sun8i-t113i-creality-k2plus-slotB.dts" \
      > "$DTS_DIR/sun8i-t113i-creality-k2plus-slotA.dts"
    if ! grep -q 'sun8i-t113i-creality-k2plus-slotA.dtb' "$DTS_DIR/Makefile"; then
      printf '\ndtb-$(CONFIG_MACH_SUN8I) += sun8i-t113i-creality-k2plus-slotA.dtb sun8i-t113i-creality-k2plus-slotB.dtb\n' \
        >> "$DTS_DIR/Makefile"
    fi

    # Base sunxi_defconfig + K2 Plus fragment + built-in wireless-regdb
    # (~5 KiB baked read-only into kernel .rodata; enables cfg80211 country=US / 5 GHz
    # active scan before /overlay mounts without PKCS7/X.509/RSA/MPI keyring bloat)
    make sunxi_defconfig
    scripts/kconfig/merge_config.sh -m .config ${configFragment}
    bash scripts/config --set-str EXTRA_FIRMWARE "regulatory.db"
    bash scripts/config --set-str EXTRA_FIRMWARE_DIR "${wirelessRegdb}/lib/firmware"
    make olddefconfig

    # Guardrail: verify 100% of directives in kernel/k2plus.config (both
    # CONFIG_FOO=val and `# CONFIG_FOO is not set`) plus built-in regulatory.db
    # actually took effect in the resolved .config (zero silent Kconfig drops).
    python3 - "${configFragment}" <<'PY'
    import re, sys
    from pathlib import Path

    frag_lines = Path(sys.argv[1]).read_text().splitlines()
    resolved = Path(".config").read_text().splitlines()
    resolved_set = set(resolved)
    resolved_map = {}
    for ln in resolved:
        if ln.startswith("CONFIG_") and "=" in ln:
            resolved_map[ln.split("=", 1)[0]] = ln

    errors = []
    for lineno, raw in enumerate(frag_lines, 1):
        s = raw.strip()
        if not s:
            continue
        m_not = re.match(r"^# (CONFIG_[A-Z0-9_]+) is not set$", s)
        m_set = re.match(r"^(CONFIG_[A-Z0-9_]+)=(.+)$", s)
        if m_not:
            sym = m_not.group(1)
            if sym in resolved_map:
                errors.append(f"line {lineno}: requested `{s}` but resolved `{resolved_map[sym]}`")
        elif m_set:
            sym = m_set.group(1)
            if s not in resolved_set:
                act = resolved_map.get(sym, "<not enabled>")
                errors.append(f"line {lineno}: requested `{s}` but resolved `{act}`")

    req_fw = 'CONFIG_EXTRA_FIRMWARE="regulatory.db"'
    if req_fw not in resolved_set:
        errors.append(f"missing `{req_fw}` in resolved .config")

    if errors:
        for e in errors:
            print(f"ERROR: Kconfig drift: {e}", file=sys.stderr)
        sys.exit(1)
    print(f"Verified all Kconfig directives in {sys.argv[1]} against resolved .config.")
    PY

    # Compile zImage once (tuned for Cortex-A7's in-order dual-issue pipeline)
    # alongside both Slot A and Slot B K2 Plus DTBs
    make -j"$NIX_BUILD_CORES" \
      KCFLAGS="-mtune=cortex-a7" \
      zImage \
      allwinner/sun8i-t113i-creality-k2plus-slotA.dtb \
      allwinner/sun8i-t113i-creality-k2plus-slotB.dtb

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
    d_sz = max(
        os.path.getsize("arch/arm/boot/dts/allwinner/sun8i-t113i-creality-k2plus-slotA.dtb"),
        os.path.getsize("arch/arm/boot/dts/allwinner/sun8i-t113i-creality-k2plus-slotB.dtb"),
    )
    reloc_top = 0x40008000 + vmlinux_mem + z_sz + d_sz + 0x100000
    optee_base = 0x41900000
    margin_kib = (optee_base - reloc_top) / 1024
    print(f"Memory-map check: vmlinux_mem={vmlinux_mem/1024/1024:.2f} MiB, zImage+DTB={(z_sz+d_sz)/1024/1024:.2f} MiB, reloc_top=0x{reloc_top:08x} vs OP-TEE=0x{optee_base:08x} (margin={margin_kib:.0f} KiB)")
    if reloc_top + 0x100000 > optee_base:
        sys.exit(f"ERROR: decompressed kernel + zImage relocation (0x{reloc_top:08x}) leaves < 1 MiB margin below OP-TEE (0x{optee_base:08x})!")
    PY

    # Package Slot A and Slot B Android bootimg v2 images with appended DTBs
    for slot in slotA slotB; do
      python3 ${mkbootimgScript} \
        --kernel arch/arm/boot/zImage \
        --dtb "$DTS_DIR/sun8i-t113i-creality-k2plus-''${slot}.dtb" \
        --append-dtb \
        --output "$TMPDIR/boot-''${slot}.img"
    done

    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p "$out"
    install -Dm644 "$TMPDIR/boot-slotA.img" "$out/boot-slotA.img"
    install -Dm644 "$TMPDIR/boot-slotB.img" "$out/boot-slotB.img"
    ln -s boot-slotB.img "$out/boot.img"
    install -Dm644 arch/arm/boot/zImage "$out/zImage"
    install -Dm644 arch/arm/boot/dts/allwinner/sun8i-t113i-creality-k2plus-slotA.dtb "$out/sun8i-t113i-creality-k2plus-slotA.dtb"
    install -Dm644 arch/arm/boot/dts/allwinner/sun8i-t113i-creality-k2plus-slotB.dtb "$out/sun8i-t113i-creality-k2plus-slotB.dtb"
    ln -s sun8i-t113i-creality-k2plus-slotB.dtb "$out/sun8i-t113i-creality-k2plus.dtb"
    install -Dm644 .config "$out/config"
    runHook postInstall
  '';
}
