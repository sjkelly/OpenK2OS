{ pkgs
, bundle
, osDir ? ../os
, rootPasswordHash ? "!"
, authorizedKeys ? ""
}:

let
  arm = pkgs.pkgsCross.armv7l-hf-multiplatform;
  crossCC = arm.buildPackages.gcc;
  crossPrefix = arm.stdenv.cc.targetPrefix;

  # Build wpa_supplicant with built-in TLSv1/crypto + LibTomMath (zero OpenSSL dependency).
  wpaLean = (arm.wpa_supplicant.override {
    openssl = null;
    dbusSupport = false;
    withPcsclite = false;
    withReadline = false;
    wpa_supplicant_gui = null;
  }).overrideAttrs (old: {
    buildInputs = builtins.filter (p: p != null) old.buildInputs;
    extraConfig = ''
      CONFIG_TLS=internal
      CONFIG_CRYPTO=internal
      CONFIG_INTERNAL_LIBTOMMATH=y
      CONFIG_INTERNAL_LIBTOMMATH_FAST=y
      CONFIG_WPA_CLI_EDIT=y
      CONFIG_AP=y
      CONFIG_BGSCAN_LEARN=y
      CONFIG_BGSCAN_SIMPLE=y
      CONFIG_DEBUG_SYSLOG=y
      CONFIG_ELOOP=eloop
      CONFIG_EXT_PASSWORD_FILE=y
      CONFIG_HT_OVERRIDES=y
      CONFIG_IEEE80211AC=y
      CONFIG_IEEE80211AX=y
      CONFIG_IEEE80211N=y
      CONFIG_IEEE80211R=y
      CONFIG_IEEE80211W=y
      CONFIG_L2_PACKET=linux
      CONFIG_LIBNL32=y
      CONFIG_P2P=y
      CONFIG_TDLS=y
      CONFIG_VHT_OVERRIDES=y
      CONFIG_WNM=y
      CONFIG_WPS=y
      undefine CONFIG_CTRL_IFACE_DBUS
      undefine CONFIG_CTRL_IFACE_DBUS_NEW
      undefine CONFIG_CTRL_IFACE_DBUS_INTRO
      undefine CONFIG_IEEE80211BE
      undefine CONFIG_SAE
      undefine CONFIG_SAE_PK
      undefine CONFIG_MESH
      undefine CONFIG_OWE
      undefine CONFIG_DPP
      undefine CONFIG_DPP2
      undefine CONFIG_DPP3
      undefine CONFIG_EAP_PWD
      undefine CONFIG_EAP_TEAP
      undefine CONFIG_EAP_FAST
      undefine CONFIG_EAP_EKE
      undefine CONFIG_EAP_IKEV2
      undefine CONFIG_SUITEB
      undefine CONFIG_SUITEB192
      undefine CONFIG_PASN
    '';
  });

  # Omit FUSE and libarchive (mke2fs tarball seeding) so e2fsprogs does not pull
  # libarchive/libxml2/zstd/acl into the rootfs closure.
  e2fsLean = arm.e2fsprogs.override {
    withFuse = false;
    libarchive = null;
  };

  # Cross-compile genuine upstream U-Boot envtools (fw_printenv / fw_setenv)
  # directly without pulling in ubootTools' Python/cryptography/Sphinx host deps.
  fwEnvTools = pkgs.stdenv.mkDerivation {
    pname = "k2plus-uboot-envtools";
    version = pkgs.ubootTools.version;
    src = pkgs.ubootTools.src;

    nativeBuildInputs = [
      crossCC
      pkgs.gnumake
      pkgs.bison
      pkgs.flex
      pkgs.openssl
      pkgs.pkg-config
      pkgs.perl
      pkgs.bc
      pkgs.patchelf
    ];

    dontConfigure = true;
    dontFixup = true;

    buildPhase = ''
      runHook preBuild
      make tools-only_defconfig
      make -j"$NIX_BUILD_CORES" CROSS_COMPILE=${crossPrefix} NO_SDL=1 envtools
      runHook postBuild
    '';

    installPhase = ''
      runHook preInstall
      install -Dm755 tools/env/fw_printenv "$out/sbin/fw_printenv"
      "${crossPrefix}strip" --strip-unneeded "$out/sbin/fw_printenv"
      patchelf --shrink-rpath "$out/sbin/fw_printenv"
      ln -s fw_printenv "$out/sbin/fw_setenv"
      runHook postInstall
    '';
  };

  # Dropbear linked against libxcrypt-legacy (--enable-hashes=all) so migrated
  # stock Creality / OpenWrt $5$ (SHA-256) and $1$ (MD5) root shadow hashes authenticate.
  dropbearPkg = arm.dropbear.override { libxcrypt = arm.libxcrypt-legacy; };

  # Core runtime packages whose transitive Nix store closure is packed into SquashFS.
  # PID-1 supervision (k2init: s6-svscan/s6-svc/s6-svstat/systemctl), Klipper host
  # (k2klippy), Moonraker API/UI (k2raker), WHEP camera (k2cam), and RS485 bus (k2busd)
  # all live inside static ARMv7 musl k2bin — zero Python, zero Bash, zero OpenSSL, zero s6.
  runtimePackages = [
    arm.glibc
    arm.zlib
    arm.busybox
    dropbearPkg
    arm.iw
    wpaLean
    e2fsLean
    fwEnvTools
  ];

  closure = pkgs.closureInfo { rootPaths = runtimePackages; };
  version = pkgs.lib.strings.trim (builtins.readFile ../VERSION);
in
pkgs.stdenvNoCC.mkDerivation {
  pname = "k2plus-os-rootfs";
  inherit version;

  dontUnpack = true;
  dontConfigure = true;
  dontFixup = true;

  nativeBuildInputs = [
    pkgs.squashfsTools
    pkgs.python3
    pkgs.binutils
  ];

  buildPhase = ''
    runHook preBuild

    ROOT="$TMPDIR/rootfs"
    mkdir -p "$ROOT"/{bin,sbin,usr/bin,usr/sbin,usr/libexec,lib,usr/lib,etc,dev,proc,sys,run,tmp,overlay,mnt/UDISK,mnt/exUDISK,root,opt,nix/store}
    mkdir -p "$ROOT"/lib/firmware/brcm
    mkdir -p "$ROOT"/etc/{dropbear,sysctl.d,wifi/wpa_supplicant/sockets,s6/services,profile.d}
    chmod 1777 "$ROOT/tmp"
    chmod 700 "$ROOT/root" "$ROOT/etc/dropbear"
    # Upstream Dropbear reads /root/.ssh/authorized_keys while OpenWrt tooling uses
    # /etc/dropbear/authorized_keys; symlinking unifies both onto /overlay/k2os/upper/dropbear.
    ln -s /etc/dropbear "$ROOT/root/.ssh"

    # /var lives on RAM tmpfs (/run) so idle eMMC writes stay at 0
    ln -s run "$ROOT/var"

    # 1. Copy minimal ARMv7 Nix runtime closure into /nix/store and strip dead bloat
    echo "==> Copying ARMv7 runtime closure..."
    while IFS= read -r sp; do
      [ -n "$sp" ] || continue
      cp -a "$sp" "$ROOT/nix/store/"
    done < ${closure}/store-paths
    chmod -R u+w "$ROOT/nix/store"

    # Strip documentation, headers, static archives, tests, GDB Python pretty-printers,
    # and unneeded locales/gconv/sanitizer libraries.
    find "$ROOT/nix/store" -type d \( \
      -name "man" -o -name "doc" -o -name "info" -o -name "gtk-doc" \
      -o -name "include" -o -name "pkgconfig" -o -name "aclocal" \
      -o -name "locale" -o -name "i18n" -o -name "gconv" \
      -o -name "test" -o -name "tests" \
    \) -prune -exec rm -rf {} + 2>/dev/null || true
    find "$ROOT/nix/store" -type f \( \
      -name "*.a" -o -name "*.la" -o -name "*.py" -o -name "*.pyc" -o -name "*.pyo" \
      -o -name "libasan.so*" -o -name "libubsan.so*" -o -name "libtsan.so*" \
      -o -name "liblsan.so*" -o -name "libhwasan.so*" -o -name "libgomp.so*" \
      -o -name "libquadmath.so*" -o -name "libssp.so*" \
      -o -name "libitm.so*" -o -name "libatomic.so*" -o -name "libstdc++.so*" \
      -o -name "libfdisk.so*" -o -name "libmount.so*" -o -name "libsmartcols.so*" \
    \) -delete 2>/dev/null || true
    find "$ROOT/nix/store" -type l \( \
      -name "libasan.so*" -o -name "libubsan.so*" -o -name "libtsan.so*" \
      -o -name "liblsan.so*" -o -name "libhwasan.so*" -o -name "libgomp.so*" \
      -o -name "libquadmath.so*" -o -name "libssp.so*" \
      -o -name "libitm.so*" -o -name "libatomic.so*" -o -name "libstdc++.so*" \
      -o -name "libfdisk.so*" -o -name "libmount.so*" -o -name "libsmartcols.so*" \
    \) -delete 2>/dev/null || true
    rm -rf "$ROOT"/nix/store/*-gcc-*-lib/share 2>/dev/null || true

    # Keep only e2fsck/fsck.* and mke2fs/mkfs.* in e2fsprogs-bin
    for ebin in "$ROOT"/nix/store/*-e2fsprogs-*-bin/bin "$ROOT"/nix/store/*-e2fsprogs-*-bin/sbin; do
      [ -d "$ebin" ] && [ ! -L "$ebin" ] || continue
      find "$ebin" -maxdepth 1 \( -type f -o -type l \) ! \( \
        -name "e2fsck" -o -name "fsck*" -o -name "mke2fs" -o -name "mkfs*" \
      \) -delete 2>/dev/null || true
    done

    # 2. Populate standard FHS /bin, /sbin, /usr/bin, /usr/sbin symlinks (scanning
    #    pruned $ROOT/nix/store so deleted binaries never leave dangling symlinks)
    link_bins() {
      src_dir=$1
      dst_dir=$2
      [ -d "$ROOT$src_dir" ] || return 0
      for item in "$ROOT$src_dir"/*; do
        [ -e "$item" ] || [ -L "$item" ] || continue
        name=$(basename "$item")
        ln -sfn "''${item#"$ROOT"}" "$ROOT/$dst_dir/$name"
      done
    }

    # BusyBox base utilities
    link_bins "${arm.busybox}/bin" "bin"
    link_bins "${arm.busybox}/sbin" "sbin"
    ln -sfn "${arm.busybox}/bin/busybox" "$ROOT/bin/busybox"

    # Core daemons & system tools
    link_bins "${dropbearPkg}/bin" "usr/bin"
    link_bins "${dropbearPkg}/sbin" "usr/sbin"
    link_bins "${arm.iw}/bin" "usr/sbin"
    link_bins "${arm.iw}/sbin" "usr/sbin"
    link_bins "${wpaLean}/bin" "usr/sbin"
    link_bins "${wpaLean}/sbin" "usr/sbin"
    link_bins "${e2fsLean}/bin" "sbin"
    link_bins "${e2fsLean}/sbin" "sbin"
    link_bins "${fwEnvTools}/sbin" "sbin"
    ln -sfn /sbin/fw_printenv "$ROOT/usr/sbin/fw_printenv"
    ln -sfn /sbin/fw_setenv "$ROOT/usr/sbin/fw_setenv"

    # Common PATH compatibility symlinks (some upstream scripts expect /usr/bin/taskset, /usr/sbin/ntpd, etc.)
    for util in taskset awk sed grep env tr cut head tail sort uniq wc readlink pidof killall nice; do
      if [ ! -e "$ROOT/usr/bin/$util" ] && { [ -e "$ROOT/bin/$util" ] || [ -L "$ROOT/bin/$util" ]; }; then
        ln -sfn "/bin/$util" "$ROOT/usr/bin/$util"
      fi
    done
    for sutil in udhcpc ip ifconfig route sysctl swapon swapoff mkswap mdev getty; do
      if [ ! -e "$ROOT/sbin/$sutil" ] && { [ -e "$ROOT/bin/$sutil" ] || [ -L "$ROOT/bin/$sutil" ]; }; then
        ln -sfn "/bin/$sutil" "$ROOT/sbin/$sutil"
      fi
    done
    if [ ! -e "$ROOT/usr/sbin/ntpd" ] && [ -e "$ROOT/bin/ntpd" ]; then
      ln -sfn "/bin/ntpd" "$ROOT/usr/sbin/ntpd"
    elif [ ! -e "$ROOT/usr/sbin/ntpd" ] && [ -e "$ROOT/sbin/ntpd" ]; then
      ln -sfn "/sbin/ntpd" "$ROOT/usr/sbin/ntpd"
    fi

    # 3. Standard /lib loader & shared library symlinks for prebuilt ARMv7 binaries
    #    (scanning pruned $ROOT/nix/store so stripped lib*san/libitm/libatomic never dangle)
    link_libs() {
      src_dir=$1
      [ -d "$ROOT$src_dir" ] || return 0
      for so in "$ROOT$src_dir"/*.so*; do
        [ -e "$so" ] || [ -L "$so" ] || continue
        name=$(basename "$so")
        ln -sfn "''${so#"$ROOT"}" "$ROOT/lib/$name"
      done
    }
    link_libs "${arm.glibc}/lib"
    link_libs "${arm.zlib}/lib"
    if [ ! -e "$ROOT/lib/ld-linux-armhf.so.3" ]; then
      echo "ERROR: /lib/ld-linux-armhf.so.3 missing from ARMv7 glibc!" >&2
      exit 1
    fi

    # 4. Install pure-Rust K2-OpenKlipper runtime bundle into immutable /opt
    cp -a "${bundle}" "$ROOT/opt/k2-openklipper"
    chmod -R u+w "$ROOT/opt/k2-openklipper"
    # Pure-Rust early-boot splash applet in single-inode k2bin
    ln -sfn /opt/k2-openklipper/k2bin/k2bin "$ROOT/usr/bin/k2splash"

    # Keep empty docs/ dir so k2raker file_manager registers it with zero warnings (0 bytes)
    mkdir -p "$ROOT/opt/k2-openklipper/docs"
    # Convenience symlinks for multi-call static Rust k2bin & daemons
    for bin_rel in k2bin/k2bin k2host/k2host k2init/k2init k2klippy/k2klippy k2cam/k2cam k2busd/k2busd k2gcode/k2gcode k2pa/k2pa k2raker/k2raker k2screen/k2screen k2vision/k2vision; do
      if [ -x "$ROOT/opt/k2-openklipper/$bin_rel" ]; then
        bname=$(basename "$bin_rel")
        ln -sfn "/opt/k2-openklipper/$bin_rel" "$ROOT/usr/bin/$bname"
      fi
    done
    if [ -x "$ROOT/opt/k2-openklipper/k2gcode/k2gcode" ]; then
      ln -sfn "/opt/k2-openklipper/k2gcode/k2gcode" "$ROOT/usr/bin/preprocess-cancellation"
    fi
    # Multi-call k2init (PID-1 supervisor + s6-svc/s6-svstat/systemctl) & k2klippy symlinks
    for init_app in k2init s6-svscan s6-svc s6-svstat; do
      ln -sfn /opt/k2-openklipper/k2bin/k2bin "$ROOT/bin/$init_app"
    done
    ln -sfn /opt/k2-openklipper/k2bin/k2bin "$ROOT/usr/bin/systemctl"
    ln -sfn /opt/k2-openklipper/k2bin/k2bin "$ROOT/usr/bin/k2klippy"

    # 5. Install K2OS init, service definitions, power/hotplug helpers, and configuration
    install -Dm755 "${osDir}/init" "$ROOT/init"
    install -Dm755 "${osDir}/bin/k2-power" "$ROOT/usr/libexec/k2-power"
    ln -sfn /usr/libexec/k2-power "$ROOT/sbin/reboot"
    ln -sfn /usr/libexec/k2-power "$ROOT/sbin/poweroff"
    ln -sfn /usr/libexec/k2-power "$ROOT/sbin/halt"
    ln -sfn /usr/libexec/k2-power "$ROOT/bin/reboot"
    ln -sfn /usr/libexec/k2-power "$ROOT/bin/poweroff"
    ln -sfn /usr/libexec/k2-power "$ROOT/bin/halt"
    install -Dm755 "${osDir}/bin/udhcpc-script" "$ROOT/usr/libexec/udhcpc-script"
    install -Dm755 "${osDir}/bin/wpa-udhcpc-action" "$ROOT/usr/libexec/wpa-udhcpc-action"
    install -Dm755 "${osDir}/bin/k2-v4l-hotplug" "$ROOT/usr/libexec/k2-v4l-hotplug"
    install -Dm755 "${osDir}/bin/k2-usb-mount" "$ROOT/usr/libexec/k2-usb-mount"
    install -Dm755 "${osDir}/bin/storage-links.sh" "$ROOT/usr/libexec/storage-links.sh"
    install -Dm755 "${osDir}/bin/get_sn_mac.sh" "$ROOT/usr/bin/get_sn_mac.sh"
    install -Dm755 "${osDir}/bin/k2-flash-mcu" "$ROOT/usr/bin/k2-flash-mcu"
    install -Dm755 "${osDir}/bin/k2-flash-fleet" "$ROOT/usr/bin/k2-flash-fleet"
    install -Dm755 "${osDir}/bin/k2-fleet-autoheal" "$ROOT/usr/libexec/k2-fleet-autoheal"

    # Default Moonraker config
    install -Dm644 "${osDir}/etc/moonraker.conf" "$ROOT/etc/moonraker.conf"

    # s6 service definitions
    cp -a "${osDir}/s6/services/." "$ROOT/etc/s6/services/"
    chmod -R u+w "$ROOT/etc/s6"
    chmod 755 "$ROOT"/etc/s6/services/*/run

    # Base /etc system files
    cat <<'EOF' > "$ROOT/etc/os-release"
NAME="K2-OpenKlipper OS"
ID=k2os
VERSION="${version}"
VERSION_ID="${version}"
PRETTY_NAME="K2-OpenKlipper OS ${version} (Nix/BusyBox/s6)"
HOME_URL="https://github.com/sjkelly/OpenK2OS"
EOF

    cat <<'EOF' > "$ROOT/etc/k2-openklipper-image-release"
IMAGE_TYPE=k2-openklipper-nix-phase3
VERSION=${version}
INIT=s6-svscan
COMPRESSION=zstd
EOF

    printf 'k2plus\n' > "$ROOT/etc/hostname"

    cat <<'EOF' > "$ROOT/etc/hosts"
127.0.0.1 localhost k2plus k2pro k2
::1       localhost ip6-localhost ip6-loopback

# BEGIN K2-OPENKLIPPER SINKHOLE
0.0.0.0 mqtt.crealitycloud.com api.crealitycloud.com admin-pre.crealitycloud.com
0.0.0.0 mommes-api.creality.com pic-cdn.creality.com crealitycloud.com
0.0.0.0 oss-cn-hangzhou.aliyuncs.com oss-us-east-1.aliyuncs.com ntp5.aliyun.com
# END K2-OPENKLIPPER SINKHOLE
EOF

    ln -sfn /run/resolv/resolv.conf "$ROOT/etc/resolv.conf"

    cat <<'EOF' > "$ROOT/etc/nsswitch.conf"
passwd: files
group: files
shadow: files
hosts: files dns
networks: files
protocols: files
services: files
EOF

    cat <<'EOF' > "$ROOT/etc/passwd"
root:x:0:0:root:/root:/bin/sh
nobody:x:65534:65534:nobody:/nonexistent:/bin/false
EOF

    cat <<'EOF' > "$ROOT/etc/group"
root:x:0:
tty:x:5:
nogroup:x:65534:
EOF

    printf 'root:%s:19000:0:99999:7:::\nnobody:!:19000:0:99999:7:::\n' '${rootPasswordHash}' > "$ROOT/etc/shadow"
    chmod 600 "$ROOT/etc/shadow"

    cat <<'EOF' > "$ROOT/etc/shells"
/bin/sh
EOF

    cat <<'EOF' > "$ROOT/etc/profile"
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export HOME="/root"
export TERM="''${TERM:-xterm}"
if [ -r /etc/TZ ]; then
    TZ=$(head -n 1 /etc/TZ 2>/dev/null || true)
    [ -n "$TZ" ] && export TZ
fi
for f in /etc/profile.d/*.sh; do
    [ -r "$f" ] && . "$f"
done
EOF

    cat <<'EOF' > "$ROOT/etc/sysctl.d/99-k2-openklipper.conf"
# K2-OpenKlipper OS eMMC wear reduction, zram tuning, & low-jitter VM shepherd interval
vm.dirty_writeback_centisecs=3000
vm.dirty_expire_centisecs=6000
vm.swappiness=10
vm.stat_interval=10

# Dual-NIC (eth0 + wlan0) same-subnet ARP isolation & automatic linkdown failover
net.ipv4.conf.all.arp_ignore=1
net.ipv4.conf.default.arp_ignore=1
net.ipv4.conf.all.arp_announce=2
net.ipv4.conf.default.arp_announce=2
net.ipv4.conf.all.ignore_routes_with_linkdown=1
net.ipv4.conf.default.ignore_routes_with_linkdown=1
EOF

    # K2 Plus redundant U-Boot environment layout (mmcblk0p2 + mmcblk0p3)
    cat <<'EOF' > "$ROOT/etc/fw_env.config"
/dev/by-name/env         0x0000 0x20000 0x20000
/dev/by-name/env-redund  0x0000 0x20000 0x20000
EOF

    # BusyBox mdev hotplug rules for chamber/nozzle UVC cameras and USB flash drives
    cat <<'EOF' > "$ROOT/etc/mdev.conf"
video[0-9]+ 0:0 660 */usr/libexec/k2-v4l-hotplug
sd[a-z][0-9]* 0:0 660 */usr/libexec/k2-usb-mount
EOF

    # Slim IANA zoneinfo tree (copied data files, zero /nix/store/tzdata runtime closure)
    mkdir -p "$ROOT/usr/share/zoneinfo"
    cp -a "${pkgs.tzdata}/share/zoneinfo/." "$ROOT/usr/share/zoneinfo/"
    chmod -R u+w "$ROOT/usr/share/zoneinfo"
    rm -rf "$ROOT/usr/share/zoneinfo/posix" "$ROOT/usr/share/zoneinfo/right"

    ${pkgs.lib.optionalString (authorizedKeys != "") ''
      printf '%s\n' ${pkgs.lib.escapeShellArg authorizedKeys} > "$ROOT/etc/dropbear/authorized_keys"
      chmod 600 "$ROOT/etc/dropbear/authorized_keys"
    ''}

    # 6. Deterministic /nix/store mark-and-sweep GC + comprehensive ELF DT_NEEDED & shebang verification
    python3 - "$ROOT" <<'PY'
import os, re, shutil, subprocess, sys
root = os.path.abspath(sys.argv[1])

# 6a. Sweep /nix/store/* entries with zero transitive incoming references from $ROOT
store_root = os.path.join(root, "nix", "store")
store_entries = {
    name for name in os.listdir(store_root)
    if os.path.lexists(os.path.join(store_root, name))
}
hash_to_entry = {}
for name in store_entries:
    if len(name) > 33 and name[32] == "-":
        hash_to_entry[name[:32].encode("ascii")] = name

hash_re = re.compile(rb"/nix/store/([a-z0-9]{32})-")

def scan_tree_hashes(start_path, skip_store=False):
    found = set()
    nix_dir = os.path.join(root, "nix")
    for dp, dns, fns in os.walk(start_path):
        if skip_store and os.path.abspath(dp) == nix_dir:
            dns[:] = [d for d in dns if d != "store"]
        for d in list(dns):
            p = os.path.join(dp, d)
            if os.path.islink(p):
                for h in hash_re.findall(os.readlink(p).encode("utf-8", "surrogateescape")):
                    if h in hash_to_entry:
                        found.add(hash_to_entry[h])
        for fn in fns:
            p = os.path.join(dp, fn)
            if os.path.islink(p):
                for h in hash_re.findall(os.readlink(p).encode("utf-8", "surrogateescape")):
                    if h in hash_to_entry:
                        found.add(hash_to_entry[h])
            elif os.path.isfile(p):
                with open(p, "rb") as fh:
                    data = fh.read()
                for h in hash_re.findall(data):
                    if h in hash_to_entry:
                        found.add(hash_to_entry[h])
    return found

reachable = scan_tree_hashes(root, skip_store=True)
queue = sorted(reachable)
while queue:
    cur = queue.pop()
    cur_path = os.path.join(store_root, cur)
    if os.path.islink(cur_path):
        refs = {
            hash_to_entry[h]
            for h in hash_re.findall(os.readlink(cur_path).encode("utf-8", "surrogateescape"))
            if h in hash_to_entry
        }
    elif os.path.isfile(cur_path):
        with open(cur_path, "rb") as fh:
            refs = {hash_to_entry[h] for h in hash_re.findall(fh.read()) if h in hash_to_entry}
    else:
        refs = scan_tree_hashes(cur_path, skip_store=False)
    for nxt in sorted(refs - reachable):
        reachable.add(nxt)
        queue.append(nxt)

unreferenced = sorted(store_entries - reachable)
for dead in unreferenced:
    dead_path = os.path.join(store_root, dead)
    if os.path.islink(dead_path) or os.path.isfile(dead_path):
        os.unlink(dead_path)
    else:
        shutil.rmtree(dead_path)
    print(f"GC swept unreferenced /nix/store/{dead}")
print(f"Store GC kept {len(reachable)} paths, swept {len(unreferenced)} unreferenced paths.")

# 6b. Verify required entrypoints, /lib ABI, Zero-Python/Zero-Bloat store invariants,
#     EVERY ELF's PT_INTERP + DT_NEEDED, and EVERY executable shebang
check_bins = [
    "bin/busybox",
    "bin/k2init",
    "bin/s6-svscan",
    "bin/s6-svc",
    "bin/s6-svstat",
    "usr/bin/systemctl",
    "usr/bin/k2host",
    "usr/bin/k2klippy",
    "usr/sbin/dropbear",
    "usr/sbin/wpa_supplicant",
    "usr/sbin/wpa_cli",
    "usr/sbin/iw",
    "sbin/e2fsck",
    "sbin/mke2fs",
    "sbin/fw_printenv",
    "opt/k2-openklipper/k2bin/k2bin",
    "opt/k2-openklipper/k2host/k2host",
    "opt/k2-openklipper/k2init/k2init",
    "opt/k2-openklipper/k2klippy/k2klippy",
    "opt/k2-openklipper/k2cam/k2cam",
    "opt/k2-openklipper/k2busd/k2busd",
    "opt/k2-openklipper/k2gcode/k2gcode",
    "opt/k2-openklipper/k2pa/k2pa",
    "opt/k2-openklipper/k2raker/k2raker",
    "opt/k2-openklipper/k2screen/k2screen",
    "opt/k2-openklipper/k2vision/k2vision",
    "usr/bin/k2screen",
    "usr/bin/k2splash",
]

def resolve_in_root(p):
    parts = [seg for seg in p.split("/") if seg and seg != "."]
    cur = "/"
    hops = 0
    while parts:
        seg = parts.pop(0)
        if seg == "..":
            cur = os.path.dirname(cur)
            continue
        nxt = os.path.normpath(os.path.join(cur, seg))
        full = os.path.join(root, nxt.lstrip("/"))
        if os.path.islink(full):
            hops += 1
            if hops > 32:
                break
            t = os.readlink(full)
            t_parts = [s for s in t.split("/") if s and s != "."]
            if t.startswith("/"):
                cur = "/"
            parts = t_parts + parts
        else:
            cur = nxt
    return os.path.join(root, cur.lstrip("/"))

for rel in check_bins:
    fp = resolve_in_root("/" + rel)
    if not os.path.isfile(fp):
        sys.exit(f"ERROR: required binary missing from rootfs: /{rel} -> {fp}")

if os.path.lexists(os.path.join(root, "opt/helixscreen")):
    sys.exit("ERROR: retired /opt/helixscreen still present in Stage 3 rootfs!")
for dp, _dns, fns in os.walk(root):
    for fn in fns:
        if fn.startswith("libstdc++.so"):
            sys.exit(f"ERROR: retired {fn} remained in Stage 3 rootfs: /{os.path.relpath(os.path.join(dp, fn), root)}")

if not os.path.isfile(resolve_in_root("/usr/share/zoneinfo/America/New_York")):
    sys.exit("ERROR: /usr/share/zoneinfo/America/New_York missing from rootfs!")

for wbin in ("usr/sbin/wpa_supplicant", "usr/sbin/wpa_cli"):
    wfp = resolve_in_root("/" + wbin)
    wdyn = subprocess.check_output(["readelf", "-d", wfp], text=True)
    if "libssl" in wdyn or "libcrypto" in wdyn:
        sys.exit(f"ERROR: /{wbin} unexpectedly links OpenSSL:\n{wdyn}")

banned_store_prefixes = (
    "python",
    "bash",
    "openssl",
    "s6-",
    "execline",
    "skalibs",
    "k2-systemctl",
    "nginx",
    "iproute2",
    "sqlite",
    "tzdata",
    "nss-cacert",
    "libffi",
    "bzip2",
    "xz",
    "mailcap",
    "ncurses",
    "readline",
    "gdbm",
    "expat",
    "mpdecimal",
)
for rem in sorted(os.listdir(store_root)):
    pkg_name = rem[33:] if (len(rem) > 33 and rem[32] == "-") else rem
    for banned in banned_store_prefixes:
        if pkg_name.startswith(banned) or f"-{banned}" in rem:
            sys.exit(f"ERROR: banned/retired package remained in /nix/store after GC: {rem} (matched {banned!r})")

for dp, _dns, fns in os.walk(root):
    for fn in fns:
        if fn.endswith((".py", ".pyc", ".pyo")):
            vpy = "/" + os.path.relpath(os.path.join(dp, fn), root)
            sys.exit(f"ERROR: Python file remained in zero-Python rootfs: {vpy}")

for chk_sub in ("bin", "sbin", "usr", "lib", "opt"):
    for dp, dns, fns in os.walk(os.path.join(root, chk_sub)):
        for name in list(dns) + fns:
            lp = os.path.join(dp, name)
            if os.path.islink(lp):
                raw_target = os.readlink(lp)
                if raw_target.startswith(("/run/", "/tmp/", "/mnt/", "/var/", "/dev/", "/proc/", "/sys/")):
                    continue
                vlink = "/" + os.path.relpath(lp, root)
                if not os.path.exists(resolve_in_root(vlink)):
                    sys.exit(f"ERROR: dangling symlink in rootfs: {vlink} -> {raw_target}")

# Verify minimal C/loader ABI runtime for BusyBox, Dropbear, wpa_supplicant, e2fsprogs
for req_lib in ("ld-linux-armhf.so.3", "libc.so.6", "libm.so.6", "libpthread.so.0"):
    lp = resolve_in_root("/lib/" + req_lib)
    if not os.path.isfile(lp):
        sys.exit(f"ERROR: required /lib/{req_lib} missing from rootfs!")

for req_fw in (
    "/usr/bin/k2-flash-mcu",
    "/usr/bin/k2-flash-fleet",
    "/opt/k2-openklipper/firmware/k2mcu/k2mcu-main-gd32f303xe.bin",
    "/opt/k2-openklipper/firmware/k2mcu/k2mcu-main-gd32f303xe.manifest.json",
    "/opt/k2-openklipper/firmware/k2mcu/k2mcu-noz-gd32f303xb.bin",
    "/opt/k2-openklipper/firmware/k2mcu/k2mcu-noz-gd32f303xb.manifest.json",
    "/opt/k2-openklipper/firmware/k2foc/k2foc-023-axis.bin",
    "/opt/k2-openklipper/firmware/k2foc/k2foc-023-axis.manifest.json",
    "/opt/k2-openklipper/firmware/k2foc/k2foc-022-extruder.bin",
    "/opt/k2-openklipper/firmware/k2foc/k2foc-022-extruder.manifest.json",
    "/opt/k2-openklipper/firmware/k2belt/k2belt-ch32v003.bin",
    "/opt/k2-openklipper/firmware/k2belt/k2belt-ch32v003.manifest.json",
    "/opt/k2-openklipper/firmware/k2rfid/k2rfid-gd32e230.bin",
    "/opt/k2-openklipper/firmware/k2rfid/k2rfid-gd32e230.manifest.json",
):
    fp = resolve_in_root(req_fw)
    if not os.path.isfile(fp):
        sys.exit(f"ERROR: required bundled firmware/tool {req_fw} missing from rootfs!")

needed_re = re.compile(r"\(NEEDED\)\s+Shared library:\s+\[([^\]]+)\]")
rpath_re = re.compile(r"\((?:RUNPATH|RPATH)\)\s+Library r(?:un)?path:\s+\[([^\]]+)\]")
path_dirs = ("/usr/local/sbin", "/usr/local/bin", "/usr/sbin", "/usr/bin", "/sbin", "/bin")
elf_count = 0
script_count = 0

for dp, _dns, fns in os.walk(root):
    vdir = "/" + os.path.relpath(dp, root)
    if vdir == "/.":
        vdir = "/"
    for fn in fns:
        full = os.path.join(dp, fn)
        if os.path.islink(full) or not os.path.isfile(full):
            continue
        vpath = os.path.join(vdir, fn)
        st = os.stat(full)
        with open(full, "rb") as fh:
            head = fh.read(160)
        if head.startswith(b"\x7fELF"):
            elf_count += 1
            out = subprocess.check_output(["readelf", "-h", "-l", "-d", full], text=True)
            if "ELF32" not in out or "ARM" not in out:
                sys.exit(f"ERROR: {vpath} is not ARM ELF32!")
            for line in out.splitlines():
                if "Requesting program interpreter:" in line:
                    interp = line.split(":", 1)[1].strip().rstrip("]")
                    ip = resolve_in_root(interp)
                    if not os.path.isfile(ip):
                        sys.exit(f"ERROR: {vpath} interpreter {interp} missing in rootfs!")
            search_dirs = []
            for rp_raw in rpath_re.findall(out):
                for entry in rp_raw.split(":"):
                    if not entry:
                        continue
                    expanded = entry.replace("''${ORIGIN}", vdir).replace("$ORIGIN", vdir)
                    search_dirs.append(expanded)
            search_dirs.extend(["/lib", "/usr/lib"])
            for soname in needed_re.findall(out):
                found = False
                for sdir in search_dirs:
                    cand = resolve_in_root(os.path.join(sdir, soname))
                    if os.path.isfile(cand):
                        found = True
                        break
                if not found:
                    sys.exit(f"ERROR: {vpath} missing DT_NEEDED {soname} (searched {search_dirs})!")
        elif (st.st_mode & 0o111) and head.startswith(b"#!"):
            script_count += 1
            first = head.splitlines()[0][2:].decode("utf-8", "replace").strip()
            parts = first.split()
            if not parts or not parts[0].startswith("/"):
                sys.exit(f"ERROR: {vpath} has invalid shebang '#!{first}'!")
            ip = resolve_in_root(parts[0])
            if not os.path.isfile(ip) or not (os.stat(ip).st_mode & 0o111):
                sys.exit(f"ERROR: {vpath} shebang interpreter {parts[0]} missing or non-executable in rootfs!")
            if os.path.basename(parts[0]) == "env" and len(parts) >= 2:
                prog = None
                for tok in parts[1:]:
                    if tok.startswith("-") or "=" in tok:
                        continue
                    prog = tok
                    break
                if prog:
                    if prog.startswith("/"):
                        pp = resolve_in_root(prog)
                        if not os.path.isfile(pp) or not (os.stat(pp).st_mode & 0o111):
                            sys.exit(f"ERROR: {vpath} env target {prog} missing in rootfs!")
                    else:
                        if not any(
                            os.path.isfile(resolve_in_root(os.path.join(pd, prog)))
                            and (os.stat(resolve_in_root(os.path.join(pd, prog))).st_mode & 0o111)
                            for pd in path_dirs
                        ):
                            sys.exit(f"ERROR: {vpath} env target '{prog}' not found in rootfs PATH!")

print(f"Verified {elf_count} ARMv7 ELFs (all DT_NEEDED + PT_INTERP) and {script_count} executable script shebangs.")
PY

    # 7. Build zstd-compressed SquashFS (128 KiB blocks for fast cold random reads, level 19)
    PSEUDO="$TMPDIR/pseudo.txt"
    cat <<'EOF' > "$PSEUDO"
dev/console c 600 0 0 5 1
dev/null    c 666 0 0 1 3
EOF

    UNCOMP_MB=$(du -sm "$ROOT" | awk '{print $1}')
    SQFS_PROCS="$NIX_BUILD_CORES"
    MEM_KB=$(awk '/^MemTotal:/ { print $2 }' /proc/meminfo 2>/dev/null || echo 0)
    if [ "$MEM_KB" -gt 0 ] && [ "$MEM_KB" -lt 12582912 ] && [ "$SQFS_PROCS" -gt 3 ]; then
      SQFS_PROCS=3
    fi
    mkdir -p "$TMPDIR/out"
    mksquashfs "$ROOT" "$TMPDIR/out/rootfs-k2plus.sqfs" \
      -comp zstd \
      -Xcompression-level 19 \
      -b 131072 \
      -no-xattrs \
      -all-root \
      -noappend \
      -pf "$PSEUDO" \
      -processors "$SQFS_PROCS" \
      -quiet

    SQFS_BYTES=$(stat -c %s "$TMPDIR/out/rootfs-k2plus.sqfs")
    SQFS_MIB=$((SQFS_BYTES / 1024 / 1024))
    echo "Built rootfs-k2plus.sqfs: ''${SQFS_BYTES} bytes (''${SQFS_MIB} MiB compressed from ~''${UNCOMP_MB} MiB uncompressed)"

    # Budget guardrail: must fit well within K2 Plus 300 MiB rootfsA/rootfsB slot (target <= 150 MiB)
    if [ "$SQFS_BYTES" -gt $((150 * 1024 * 1024)) ]; then
      echo "ERROR: rootfs-k2plus.sqfs (''${SQFS_MIB} MiB) exceeds 150 MiB Phase 3 budget!" >&2
      exit 1
    fi

    # Write size & store-path manifest
    {
      echo "K2-OpenKlipper OS SquashFS Manifest"
      echo "Version: ${version}"
      echo "Compressed bytes: ''${SQFS_BYTES} (''${SQFS_MIB} MiB)"
      echo "Uncompressed MiB: ''${UNCOMP_MB}"
      echo ""
      echo "=== Top directories (uncompressed KiB) ==="
      du -sk "$ROOT"/* "$ROOT"/opt/k2-openklipper/* 2>/dev/null | sort -rn | head -n 30
      echo ""
      echo "=== Runtime Nix store paths ==="
      du -sk "$ROOT"/nix/store/* 2>/dev/null | sort -rn
    } > "$TMPDIR/out/manifest.txt"

    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p "$out"
    install -Dm644 "$TMPDIR/out/rootfs-k2plus.sqfs" "$out/rootfs-k2plus.sqfs"
    install -Dm644 "$TMPDIR/out/manifest.txt" "$out/manifest.txt"
    runHook postInstall
  '';
}
