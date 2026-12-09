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
    CONFIG_HIGH_RES_TIMERS=y
    CONFIG_PREEMPT=y
    CONFIG_HZ_250=y
    CONFIG_IKCONFIG=y
    CONFIG_IKCONFIG_PROC=y
    CONFIG_PRINTK=y
    CONFIG_PRINTK_TIME=y
    CONFIG_COMPAT_32BIT_TIME=y
    CONFIG_BUG=y
    CONFIG_ELF_CORE=y
    CONFIG_FUTEX=y
    CONFIG_EPOLL=y
    CONFIG_SIGNALFD=y
    CONFIG_TIMERFD=y
    CONFIG_EVENTFD=y
    CONFIG_AIO=y
    CONFIG_IO_URING=y
    CONFIG_ADVISE_SYSCALLS=y
    CONFIG_SHMEM=y
    CONFIG_SWAP=y
    CONFIG_CGROUPS=y
    CONFIG_MEMCG=y
    CONFIG_CGROUP_SCHED=y
    CONFIG_CGROUP_PIDS=y
    CONFIG_CGROUP_CPUACCT=y
    CONFIG_NAMESPACES=y
    CONFIG_UTS_NS=y
    CONFIG_IPC_NS=y
    CONFIG_PID_NS=y
    CONFIG_NET_NS=y
    CONFIG_USER_NS=y
    CONFIG_SECCOMP=y
    CONFIG_BINFMT_ELF=y
    CONFIG_BINFMT_SCRIPT=y
    CONFIG_MODULES=n

    # ARMv7 Cortex-A7 + QEMU virt machine
    CONFIG_MMU=y
    CONFIG_ARCH_MULTIPLATFORM=y
    CONFIG_ARCH_MULTI_V7=y
    CONFIG_ARCH_VIRT=y
    CONFIG_SMP=y
    CONFIG_SMP_ON_UP=y
    CONFIG_NR_CPUS=4
    CONFIG_ARM_PSCI=y
    CONFIG_ARM_PSCI_FW=y
    CONFIG_AEABI=y
    CONFIG_VFP=y
    CONFIG_VFPv3=y
    CONFIG_NEON=y
    CONFIG_KERNEL_MODE_NEON=y
    CONFIG_HIGHMEM=y
    CONFIG_ARM_AMBA=y
    CONFIG_ARM_GIC=y
    CONFIG_ARM_ARCH_TIMER=y
    CONFIG_OF=y
    CONFIG_KERNEL_LZ4=y

    # Block, VirtIO MMIO (blk/net/rng), serial console (PL011), RTC (PL031)
    CONFIG_BLOCK=y
    CONFIG_BLK_DEV=y
    CONFIG_BLK_DEV_LOOP=y
    CONFIG_ZRAM=y
    CONFIG_ZRAM_BACKEND_ZSTD=y
    CONFIG_ZRAM_DEF_COMP_ZSTD=y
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
    CONFIG_UNIX98_PTYS=y
    CONFIG_SERIAL_AMBA_PL011=y
    CONFIG_SERIAL_AMBA_PL011_CONSOLE=y
    CONFIG_SERIAL_EARLYCON=y

    # Filesystems matching K2 Plus Phase 2/3
    CONFIG_DEVTMPFS=y
    CONFIG_DEVTMPFS_MOUNT=y
    CONFIG_PROC_FS=y
    CONFIG_SYSFS=y
    CONFIG_TMPFS=y
    CONFIG_TMPFS_POSIX_ACL=y
    CONFIG_TMPFS_XATTR=y
    CONFIG_EXT4_FS=y
    CONFIG_EXT4_FS_POSIX_ACL=y
    CONFIG_EXT4_FS_SECURITY=y
    CONFIG_OVERLAY_FS=y
    CONFIG_MISC_FILESYSTEMS=y
    CONFIG_SQUASHFS=y
    CONFIG_SQUASHFS_ZLIB=y
    CONFIG_SQUASHFS_ZSTD=y
    CONFIG_SQUASHFS_LZ4=y
    CONFIG_SQUASHFS_XATTR=y
    # CONFIG_SQUASHFS_FILE_CACHE is not set
    CONFIG_SQUASHFS_FILE_DIRECT=y
    # CONFIG_SQUASHFS_COMPILE_DECOMP_SINGLE is not set
    CONFIG_SQUASHFS_COMPILE_DECOMP_MULTI_PERCPU=y
    CONFIG_INOTIFY_USER=y
    CONFIG_FANOTIFY=y
    CONFIG_FHANDLE=y
    CONFIG_FILE_LOCKING=y

    # Networking & crypto matching K2 Plus Phase 2 v8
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
    CONFIG_NET_SCHED=y
    CONFIG_NET_SCH_FQ=y
    CONFIG_NET_SCH_FQ_CODEL=y
    CONFIG_NET_SCH_DEFAULT=y
    CONFIG_DEFAULT_FQ=y
    CONFIG_TCP_CONG_ADVANCED=y
    CONFIG_TCP_CONG_BBR=y
    CONFIG_DEFAULT_BBR=y
    CONFIG_CRYPTO=y
    CONFIG_CRYPTO_AES=y
    CONFIG_CRYPTO_SHA256=y
    CONFIG_CRYPTO_USER_API=y
    CONFIG_CRYPTO_USER_API_HASH=y
    CONFIG_CRYPTO_USER_API_SKCIPHER=y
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
    pkgs.lz4
    pkgs.perl
    pkgs.pkg-config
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

    make allnoconfig
    scripts/kconfig/merge_config.sh -m .config ${qemuConfig}
    make olddefconfig

    REQUIRED_OPTS=(
      "CONFIG_ARCH_VIRT=y"
      "CONFIG_SMP=y"
      "CONFIG_ARM_PSCI=y"
      "CONFIG_COMPAT_32BIT_TIME=y"
      "CONFIG_PREEMPT=y"
      "CONFIG_HZ_250=y"
      "CONFIG_VIRTIO_MMIO=y"
      "CONFIG_VIRTIO_BLK=y"
      "CONFIG_VIRTIO_NET=y"
      "CONFIG_SERIAL_AMBA_PL011_CONSOLE=y"
      "CONFIG_SQUASHFS=y"
      "CONFIG_SQUASHFS_ZSTD=y"
      "CONFIG_SQUASHFS_FILE_DIRECT=y"
      "CONFIG_SQUASHFS_DECOMP_MULTI_PERCPU=y"
      "CONFIG_OVERLAY_FS=y"
      "CONFIG_EXT4_FS=y"
      "CONFIG_ZRAM=y"
      "CONFIG_ZRAM_DEF_COMP_ZSTD=y"
      "CONFIG_CGROUPS=y"
      "CONFIG_NAMESPACES=y"
      "CONFIG_SECCOMP=y"
      "CONFIG_IP_MULTICAST=y"
      "CONFIG_IP_ADVANCED_ROUTER=y"
      "CONFIG_IP_MULTIPLE_TABLES=y"
      "CONFIG_TUN=y"
      "CONFIG_WIREGUARD=y"
      "CONFIG_TCP_CONG_BBR=y"
      "CONFIG_DEFAULT_BBR=y"
      "CONFIG_DEFAULT_FQ=y"
      "CONFIG_BLK_DEV_LOOP=y"
    )
    missing=0
    for opt in "''${REQUIRED_OPTS[@]}"; do
      if ! grep -Fxq "$opt" .config; then
        echo "ERROR: required QEMU kernel option missing: $opt" >&2
        grep -E "^#? ?''${opt%%=*}" .config >&2 || true
        missing=1
      fi
    done
    [ "$missing" -eq 0 ] || exit 1

    make -j"$NIX_BUILD_CORES" zImage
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
