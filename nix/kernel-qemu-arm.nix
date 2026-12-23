{ pkgs
, kernelPkg ? pkgs.linux
}:

let
  crossPkgs = pkgs.pkgsCross.armv7l-hf-multiplatform;
  crossCC = crossPkgs.buildPackages.gcc;
  crossPrefix = crossPkgs.stdenv.cc.targetPrefix;

  # Minimal ARMv7 Cortex-A7 QEMU `virt` kernel config matching our K2 Plus
  # 6.18.64-k2plus OS/filesystem/network/scheduler feature set so we can boot
  # and end-to-end test the EXACT Phase 3 rootfs-k2plus.sqfs in QEMU.
  qemuConfig = pkgs.writeText "qemu-arm-virt-k2os.config" ''
    CONFIG_LOCALVERSION="-k2os-qemu"
    CONFIG_EXPERT=y
    CONFIG_MULTIUSER=y
    CONFIG_SYSVIPC=y
    CONFIG_POSIX_MQUEUE=y
    CONFIG_NO_HZ_IDLE=y
    CONFIG_RCU_EXPERT=y
    CONFIG_RCU_NOCB_CPU=y
    CONFIG_RT_MUTEXES=y
    CONFIG_RCU_BOOST=y
    CONFIG_HIGH_RES_TIMERS=y
    CONFIG_PREEMPT=y
    CONFIG_HZ_250=y
    CONFIG_IKCONFIG=y
    CONFIG_IKCONFIG_PROC=y
    CONFIG_PRINTK=y
    CONFIG_PRINTK_TIME=y
    CONFIG_LOG_BUF_SHIFT=16
    CONFIG_COMPAT_32BIT_TIME=y
    CONFIG_BUG=y
    # CONFIG_COREDUMP is not set
    CONFIG_FUTEX=y
    CONFIG_FUTEX_PI=y
    CONFIG_EPOLL=y
    CONFIG_SIGNALFD=y
    CONFIG_TIMERFD=y
    CONFIG_EVENTFD=y
    # CONFIG_AIO is not set
    # CONFIG_IO_URING is not set
    CONFIG_ADVISE_SYSCALLS=y
    CONFIG_SHMEM=y
    CONFIG_SWAP=y
    CONFIG_CGROUPS=y
    # CONFIG_MEMCG is not set
    # CONFIG_CGROUP_SCHED is not set
    CONFIG_CGROUP_PIDS=y
    # CONFIG_CGROUP_CPUACCT is not set
    CONFIG_NAMESPACES=y
    CONFIG_UTS_NS=y
    CONFIG_IPC_NS=y
    CONFIG_PID_NS=y
    CONFIG_NET_NS=y
    CONFIG_USER_NS=y
    CONFIG_SECCOMP=y
    CONFIG_BINFMT_ELF=y
    CONFIG_BINFMT_SCRIPT=y
    CONFIG_LD_DEAD_CODE_DATA_ELIMINATION=y
    CONFIG_INIT_STACK_NONE=y
    # CONFIG_SLUB_DEBUG is not set
    # CONFIG_CROSS_MEMORY_ATTACH is not set
    # CONFIG_KCMP is not set
    # CONFIG_CACHESTAT_SYSCALL is not set
    # CONFIG_UID16 is not set
    # CONFIG_COMPAT_BRK is not set
    # CONFIG_DEBUG_MEMORY_INIT is not set
    # CONFIG_RCU_TRACE is not set
    # CONFIG_DEBUG_MISC is not set
    # CONFIG_MODULES is not set

    # ARMv7 Cortex-A7 + QEMU virt machine (matching K2 Plus architecture tuning)
    CONFIG_MMU=y
    CONFIG_ARCH_MULTIPLATFORM=y
    CONFIG_ARCH_MULTI_V7=y
    CONFIG_ARCH_VIRT=y
    CONFIG_SMP=y
    # CONFIG_SMP_ON_UP is not set
    CONFIG_NR_CPUS=2
    CONFIG_THUMB2_KERNEL=y
    # CONFIG_CACHE_L2X0 is not set
    # CONFIG_ARM_ERRATA_643719 is not set
    # CONFIG_SCHED_SMT is not set
    # CONFIG_HARDEN_BRANCH_PREDICTOR is not set
    # CONFIG_HARDEN_BRANCH_HISTORY is not set
    # CONFIG_DEBUG_ALIGN_RODATA is not set
    # CONFIG_ARM_PAN is not set
    CONFIG_ARM_PSCI=y
    CONFIG_ARM_PSCI_FW=y
    CONFIG_AEABI=y
    CONFIG_VFP=y
    CONFIG_VFPv3=y
    CONFIG_NEON=y
    CONFIG_KERNEL_MODE_NEON=y
    # CONFIG_HIGHMEM is not set
    CONFIG_ARM_AMBA=y
    CONFIG_ARM_GIC=y
    CONFIG_ARM_ARCH_TIMER=y
    CONFIG_OF=y
    CONFIG_KERNEL_LZ4=y

    # Block, VirtIO MMIO (blk/net/rng), serial console (PL011), RTC (PL031)
    CONFIG_BLOCK=y
    CONFIG_BLK_DEV=y
    CONFIG_BLK_DEV_LOOP=y
    CONFIG_BLK_DEV_LOOP_MIN_COUNT=1
    CONFIG_ZRAM=y
    # CONFIG_ZRAM_BACKEND_ZSTD is not set
    CONFIG_ZRAM_BACKEND_LZ4=y
    CONFIG_ZRAM_DEF_COMP_LZ4=y
    CONFIG_EFI_PARTITION=y
    CONFIG_MSDOS_PARTITION=y
    CONFIG_VIRTIO_MENU=y
    CONFIG_VIRTIO=y
    CONFIG_VIRTIO_MMIO=y
    CONFIG_VIRTIO_MMIO_CMDLINE_DEVICES=y
    CONFIG_VIRTIO_BLK=y
    CONFIG_VIRTIO_NET=y
    CONFIG_HW_RANDOM=y
    CONFIG_HW_RANDOM_VIRTIO=y
    CONFIG_RTC_CLASS=y
    CONFIG_RTC_DRV_PL031=y
    CONFIG_TTY=y
    # CONFIG_VT is not set
    CONFIG_UNIX98_PTYS=y
    # CONFIG_LEGACY_PTYS is not set
    # CONFIG_LEGACY_TIOCSTI is not set
    CONFIG_SERIAL_AMBA_PL011=y
    CONFIG_SERIAL_AMBA_PL011_CONSOLE=y
    CONFIG_SERIAL_EARLYCON=y

    # Filesystems matching K2 Plus Phase 2/3
    CONFIG_DEVTMPFS=y
    CONFIG_DEVTMPFS_MOUNT=y
    CONFIG_PROC_FS=y
    CONFIG_SYSFS=y
    CONFIG_TMPFS=y
    # CONFIG_TMPFS_POSIX_ACL is not set
    # CONFIG_TMPFS_XATTR is not set
    CONFIG_EXT4_FS=y
    # CONFIG_EXT4_FS_POSIX_ACL is not set
    # CONFIG_EXT4_FS_SECURITY is not set
    CONFIG_OVERLAY_FS=y
    CONFIG_MISC_FILESYSTEMS=y
    CONFIG_SQUASHFS=y
    CONFIG_SQUASHFS_ZLIB=y
    CONFIG_SQUASHFS_ZSTD=y
    CONFIG_SQUASHFS_LZ4=y
    # CONFIG_SQUASHFS_XATTR is not set
    # CONFIG_SQUASHFS_FILE_CACHE is not set
    CONFIG_SQUASHFS_FILE_DIRECT=y
    # CONFIG_SQUASHFS_COMPILE_DECOMP_SINGLE is not set
    CONFIG_SQUASHFS_COMPILE_DECOMP_MULTI_PERCPU=y
    # CONFIG_DNOTIFY is not set
    CONFIG_INOTIFY_USER=y
    # CONFIG_FANOTIFY is not set
    # CONFIG_FHANDLE is not set
    CONFIG_FILE_LOCKING=y

    # Networking & crypto matching K2 Plus Phase 2 v8+
    CONFIG_NET=y
    CONFIG_PACKET=y
    CONFIG_UNIX=y
    CONFIG_INET=y
    CONFIG_IP_MULTICAST=y
    CONFIG_IP_ADVANCED_ROUTER=y
    CONFIG_IP_MULTIPLE_TABLES=y
    CONFIG_IPV6=y
    CONFIG_NETDEVICES=y
    CONFIG_NET_CORE=y
    CONFIG_TUN=y
    CONFIG_WIREGUARD=y
    # CONFIG_PTP_1588_CLOCK is not set
    CONFIG_NET_SCHED=y
    CONFIG_NET_SCH_FQ=y
    CONFIG_NET_SCH_FQ_CODEL=y
    CONFIG_NET_SCH_DEFAULT=y
    CONFIG_DEFAULT_FQ=y
    CONFIG_TCP_CONG_ADVANCED=y
    # CONFIG_TCP_CONG_BIC is not set
    # CONFIG_TCP_CONG_WESTWOOD is not set
    # CONFIG_TCP_CONG_HTCP is not set
    CONFIG_TCP_CONG_BBR=y
    CONFIG_DEFAULT_BBR=y
    CONFIG_CRYPTO=y
    CONFIG_CRYPTO_AES=y
    CONFIG_CRYPTO_SHA256=y
    # CONFIG_CRYPTO_USER_API_HASH is not set
    # CONFIG_CRYPTO_USER_API_SKCIPHER is not set
  '';
in
pkgs.stdenv.mkDerivation {
  pname = "k2os-qemu-arm-kernel";
  version = "${kernelPkg.version}-k2os-qemu";

  src = kernelPkg.src;

  nativeBuildInputs = [
    crossCC
    pkgs.bc
    pkgs.bison
    pkgs.flex
    pkgs.gnumake
    pkgs.gnupatch
    pkgs.lz4
    pkgs.perl
    pkgs.pkg-config
    pkgs.python3
  ];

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

    echo "Applying PSCI Thumb-2 SMP patch..."
    patch -p1 --batch --forward --no-backup-if-mismatch -F 0 \
      -i ${../patches/kernel/0005-arm-psci-use-secondary_startup_arm-for-thumb2.patch}

    make allnoconfig
    scripts/kconfig/merge_config.sh -m .config ${qemuConfig}
    make olddefconfig

    python3 - "${qemuConfig}" <<'PY'
    import re, sys
    from pathlib import Path

    frag_lines = Path(sys.argv[1]).read_text().splitlines()
    resolved = Path(".config").read_text().splitlines()
    resolved_set = set(resolved)
    resolved_map = {
        ln.split("=", 1)[0]: ln
        for ln in resolved
        if ln.startswith("CONFIG_") and "=" in ln
    }
    errors = []
    for lineno, raw in enumerate(frag_lines, 1):
        s = raw.strip()
        if not s:
            continue
        m_not = re.match(r"^# (CONFIG_[A-Z0-9_]+) is not set$", s)
        m_set = re.match(r"^(CONFIG_[A-Z0-9_]+)=(.+)$", s)
        if m_not and m_not.group(1) in resolved_map:
            errors.append(f"line {lineno}: requested `{s}` but resolved `{resolved_map[m_not.group(1)]}`")
        elif m_set and s not in resolved_set:
            errors.append(f"line {lineno}: requested `{s}` but resolved `{resolved_map.get(m_set.group(1), '<not enabled>')}`")
    if errors:
        for e in errors:
            print(f"ERROR: QEMU Kconfig drift: {e}", file=sys.stderr)
        sys.exit(1)
    print("Verified all QEMU Kconfig directives against resolved .config.")
    PY

    make -j"$NIX_BUILD_CORES" KCFLAGS="-mtune=cortex-a7" zImage
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p "$out"
    install -Dm644 arch/arm/boot/zImage "$out/zImage"
    install -Dm644 .config "$out/config"
    runHook postInstall
  '';
}
