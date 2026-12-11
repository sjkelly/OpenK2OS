{ pkgs
, bundle
, helixscreen
, osDir ? ../os
, rootPasswordHash ? "!"
, authorizedKeys ? ""
}:

let
  arm = pkgs.pkgsCross.armv7l-hf-multiplatform;
  crossCC = arm.buildPackages.gcc;
  crossPrefix = arm.stdenv.cc.targetPrefix;
  hostJinjaPython = arm.buildPackages.python312.withPackages (ps: [ ps.jinja2 ]);

  # Use standard `arm.python312` so all host `buildPackages.python312Packages` build tools
  # hit `cache.nixos.org` (avoiding a 100-derivation host Python/Boost/SciPy source rebuild
  # and avoiding compiling a second ARMv7 Python interpreter). Only Klipper's 5 runtime
  # packages are installed; Moonraker is replaced by static pure-Rust `k2raker` + `k2gcode`.
  pythonEnv = arm.python312.withPackages (ps: [
    ps.cffi
    ps.greenlet
    ps.jinja2
    ps.markupsafe
    ps.pyserial
  ]);

  wpaLean = arm.wpa_supplicant.override {
    dbusSupport = false;
    withPcsclite = false;
    withReadline = false;
    wpa_supplicant_gui = null;
  };

  # Omit FUSE and libarchive (mke2fs tarball seeding) so e2fsprogs does not pull
  # libarchive/libxml2/zstd/acl into the rootfs closure.
  e2fsLean = arm.e2fsprogs.override {
    withFuse = false;
    libarchive = null;
  };

  # Work around nixpkgs skawarePackages cross-build invoking bare `pkg-config`
  crossPkgConfigShim = pkgs.writeShellScriptBin "pkg-config" ''
    exec ${arm.buildPackages.pkg-config}/bin/${crossPrefix}pkg-config "$@"
  '';

  fixSkawareCross = pkg: pkg.overrideAttrs (old: {
    nativeBuildInputs = (old.nativeBuildInputs or [ ]) ++ [
      arm.buildPackages.pkg-config
      crossPkgConfigShim
    ];
  });

  s6Pkg = fixSkawareCross (arm.s6.override {
    execline = fixSkawareCross arm.execline;
  });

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
      ln -s fw_printenv "$out/sbin/fw_setenv"
      runHook postInstall
    '';
  };

  # Dropbear linked against libxcrypt-legacy (--enable-hashes=all) so migrated
  # stock Creality / OpenWrt $5$ (SHA-256) and $1$ (MD5) root shadow hashes authenticate.
  dropbearPkg = arm.dropbear.override { libxcrypt = arm.libxcrypt-legacy; };

  # Native ARMv7 C s6 supervision shim for Moonraker's SystemdCliProvider.
  systemctlBin = arm.stdenv.mkDerivation {
    pname = "k2-systemctl";
    version = "0.1.0";
    src = "${osDir}/src";
    dontConfigure = true;
    buildPhase = ''
      runHook preBuild
      "$CC" -O2 -Wall -Wextra -Werror -o systemctl systemctl.c
      runHook postBuild
    '';
    installPhase = ''
      runHook preInstall
      install -Dm755 systemctl "$out/bin/systemctl"
      runHook postInstall
    '';
  };

  # Core runtime packages whose transitive Nix store closure is packed into SquashFS.
  # Includes glibc + libstdc++/libgcc_s so prebuilt ARMv7 HelixScreen runs natively.
  runtimePackages = [
    arm.glibc
    arm.stdenv.cc.cc.lib
    arm.zlib
    arm.busybox
    dropbearPkg
    s6Pkg
    systemctlBin
    arm.iw
    wpaLean
    e2fsLean
    fwEnvTools
    pythonEnv
    pkgs.cacert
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
    mkdir -p "$ROOT"/etc/{dropbear,helixscreen,sysctl.d,wifi/wpa_supplicant/sockets,s6/services,ssl/certs,profile.d}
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

    # Strip documentation, headers, static archives, tests, unused Python stdlib,
    # duplicate Python opt-1/opt-2 bytecode (Klipper/Moonraker use standard .pyc),
    # and unneeded locales/gconv/terminfo bloat.
    find "$ROOT/nix/store" -type d \( \
      -name "man" -o -name "doc" -o -name "info" -o -name "gtk-doc" \
      -o -name "include" -o -name "pkgconfig" -o -name "aclocal" \
      -o -name "locale" -o -name "i18n" -o -name "gconv" \
      -o -name "test" -o -name "tests" -o -name "idlelib" -o -name "tkinter" \
      -o -name "ensurepip" -o -name "pydoc_data" -o -name "lib2to3" \
      -o -name "turtledemo" -o -name "config-3.12-*" \
    \) -prune -exec rm -rf {} + 2>/dev/null || true
    find "$ROOT/nix/store" -type f \( \
      -name "*.a" -o -name "*.la" -o -name "*.opt-1.pyc" -o -name "*.opt-2.pyc" \
      -o -name "libasan.so*" -o -name "libubsan.so*" -o -name "libtsan.so*" \
      -o -name "liblsan.so*" -o -name "libhwasan.so*" -o -name "libgomp.so*" \
      -o -name "libquadmath.so*" -o -name "libssp.so*" \
    \) -delete 2>/dev/null || true
    find "$ROOT/nix/store" -type l \( \
      -name "libasan.so*" -o -name "libubsan.so*" -o -name "libtsan.so*" \
      -o -name "liblsan.so*" -o -name "libhwasan.so*" -o -name "libgomp.so*" \
      -o -name "libquadmath.so*" -o -name "libssp.so*" \
    \) -delete 2>/dev/null || true
    # Prune unused Python 3.12 C-extensions, CLI scripts, and stdlib packages
    # (verified unreferenced across Klipper, k2-extras, cffi, pycparser, greenlet,
    # jinja2, markupsafe, and pyserial; unblocks store-path GC of sqlite, ncurses,
    # readline, mpdecimal, expat, and gdbm without rebuilding Python from source).
    for dyn in "$ROOT"/nix/store/*-python3-*/lib/python3.*/lib-dynload; do
      [ -d "$dyn" ] && [ ! -L "$dyn" ] || continue
      find "$dyn" -maxdepth 1 \( -type f -o -type l \) \( \
        -name "_sqlite3*" -o -name "readline*" -o -name "_curses*" \
        -o -name "_decimal*" -o -name "_gdbm*" -o -name "_dbm*" \
        -o -name "_tkinter*" -o -name "nis*" -o -name "ossaudiodev*" \
        -o -name "_test*" -o -name "_xx*" -o -name "xxlimited*" \
        -o -name "_ctypes_test*" -o -name "audioop*" \
        -o -name "pyexpat*" -o -name "_elementtree*" \
      \) -delete 2>/dev/null || true
    done
    for pbin in "$ROOT"/nix/store/*-python3*/bin; do
      [ -d "$pbin" ] && [ ! -L "$pbin" ] || continue
      find "$pbin" -maxdepth 1 \( -type f -o -type l \) \( \
        -name "idle*" -o -name "pydoc*" -o -name "2to3*" \
        -o -name "python*-config" \
      \) -delete 2>/dev/null || true
    done
    for pylib in "$ROOT"/nix/store/*-python3-*/lib/python3.*; do
      [ -d "$pylib" ] && [ ! -L "$pylib" ] || continue
      for sdir in sqlite3 unittest venv curses dbm xml xmlrpc; do
        rm -rf "$pylib/$sdir"
      done
      if [ -d "$pylib/ctypes" ] && [ ! -L "$pylib/ctypes" ]; then
        rm -rf "$pylib/ctypes/macholib"
      fi
      rm -f "$pylib/doctest.py" "$pylib/turtle.py" "$pylib/pydoc.py"
      if [ -d "$pylib/__pycache__" ] && [ ! -L "$pylib/__pycache__" ]; then
        rm -f \
          "$pylib"/__pycache__/doctest.*.pyc \
          "$pylib"/__pycache__/turtle.*.pyc \
          "$pylib"/__pycache__/pydoc.*.pyc
      fi
      # Library modules are imported, not executed directly (e.g. cgi.py has #!/usr/local/bin/python)
      find "$pylib" -type f -name "*.py" -exec chmod a-x {} + 2>/dev/null || true
    done

    # Keep only common terminal definitions in ncurses terminfo (~9.5 MiB -> ~20 KiB)
    for ti in "$ROOT"/nix/store/*/share/terminfo; do
      [ -d "$ti" ] && [ ! -L "$ti" ] || continue
      find "$ti" \( -type f -o -type l \) ! \( \
        -name "xterm" -o -name "xterm-256color" -o -name "vt100" -o -name "vt102" \
        -name "linux" -o -name "dumb" -o -name "ansi" \
        -o -name "screen" -o -name "screen-256color" -o -name "tmux-256color" \
      \) -delete 2>/dev/null || true
      find "$ti" -type d -empty -delete 2>/dev/null || true
    done

    # 2. Populate standard FHS /bin, /sbin, /usr/bin, /usr/sbin symlinks
    link_bins() {
      src_dir=$1
      dst_dir=$2
      [ -d "$src_dir" ] || return 0
      for item in "$src_dir"/*; do
        [ -e "$item" ] || [ -L "$item" ] || continue
        name=$(basename "$item")
        ln -sfn "$item" "$ROOT/$dst_dir/$name"
      done
    }

    # BusyBox base utilities
    link_bins "${arm.busybox}/bin" "bin"
    link_bins "${arm.busybox}/sbin" "sbin"
    ln -sfn "${arm.busybox}/bin/busybox" "$ROOT/bin/busybox"

    # s6 supervision binaries (s6-svscan, s6-supervise, s6-svc, s6-svstat, ...)
    link_bins "${s6Pkg}/bin" "bin"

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

    # Python 3.12 runtime (for Klipper, Moonraker, and scripts)
    ln -sfn "${pythonEnv}/bin/python3" "$ROOT/usr/bin/python3"
    ln -sfn "${pythonEnv}/bin/python3" "$ROOT/usr/bin/python"
    ln -sfn /usr/bin/python3 "$ROOT/usr/bin/env-python3"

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
    #    (HelixScreen /mnt/UDISK/helixscreen/bin/helix-screen + Klipper c_helper.so)
    link_libs() {
      src_dir=$1
      [ -d "$src_dir" ] || return 0
      for so in "$src_dir"/*.so*; do
        [ -e "$so" ] || [ -L "$so" ] || continue
        name=$(basename "$so")
        ln -sfn "$so" "$ROOT/lib/$name"
      done
    }
    link_libs "${arm.glibc}/lib"
    link_libs "${arm.stdenv.cc.cc.lib}/lib"
    link_libs "${arm.zlib}/lib"
    if [ ! -e "$ROOT/lib/ld-linux-armhf.so.3" ]; then
      echo "ERROR: /lib/ld-linux-armhf.so.3 missing from ARMv7 glibc!" >&2
      exit 1
    fi

    # 4. Install K2-OpenKlipper runtime bundle & HelixScreen into immutable /opt
    cp -a "${bundle}" "$ROOT/opt/k2-openklipper"
    chmod -R u+w "$ROOT/opt/k2-openklipper"
    cp -a "${helixscreen}" "$ROOT/opt/helixscreen"
    chmod -R u+w "$ROOT/opt/helixscreen"
    # Preserve epoch @1 on HelixScreen ui_xml so theme_token_scan's racy-stat guard
    # trusts cached XML parses on pass 1 even on offline cold boot before NTP syncs.
    find "$ROOT/opt/helixscreen/ui_xml" -exec touch -h -d "@1" {} +

    # Pre-bake architecture-independent Python 3.12 Jinja2 template bytecode for all
    # shipped G-code macros (~12.1s faster klippy.py _read_config() on Cortex-A7).
    "${hostJinjaPython}/bin/python3" - "$ROOT" <<'PY'
import configparser, glob, os, sys
root = sys.argv[1]
klippy_dir = os.path.join(root, "opt/k2-openklipper/klippy")
sys.path.insert(0, klippy_dir)
import configfile
from extras import gcode_macro

reader = configfile.ConfigFileReader()
scripts = {"TURN_OFF_HEATERS\nM84", ""}
cfg_globs = [
    os.path.join(root, "opt/k2-openklipper/config/**/*.cfg"),
    os.path.join(root, "opt/helixscreen/config.ro/klipper_includes/**/*.cfg"),
]
for pattern in cfg_globs:
    for cfg in sorted(glob.glob(pattern, recursive=True)):
        data = reader.read_config_file(cfg)
        fc = reader._create_fileconfig()
        buf = []
        for line in data.split("\n"):
            pos = line.find("#")
            if pos >= 0:
                line = line[:pos]
            mo = configparser.RawConfigParser.SECTCRE.match(line)
            header = mo and mo.group("header")
            if header and header.startswith("include "):
                reader.append_fileconfig(fc, "\n".join(buf), cfg)
                del buf[:]
            else:
                buf.append(line)
        reader.append_fileconfig(fc, "\n".join(buf), cfg)
        for sec in fc.sections():
            for opt in fc.options(sec):
                if opt == "gcode" or opt.endswith("_gcode") or opt == "text":
                    scripts.add(fc.get(sec, opt))

cache_dir = os.path.join(klippy_dir, ".jinja-cache")
written = gcode_macro.prebake_jinja_cache(cache_dir, scripts)
if written < 100:
    sys.exit(f"ERROR: expected >= 100 pre-baked Jinja2 macro templates, got {written}")
print(f"Pre-baked {written} Jinja2 G-code macro templates into {cache_dir}")
PY

    # Pre-compile Python 3.12 PEP 552 unchecked-hash .pyc bytecode into read-only
    # SquashFS so Klipper skips runtime AST parsing/compilation on Cortex-A7
    # (and never invalidates due to SquashFS/RTC timestamps).
    "${arm.buildPackages.python312}/bin/python3" -m compileall -q -j "$NIX_BUILD_CORES" \
      --invalidation-mode=unchecked-hash \
      "$ROOT/opt/k2-openklipper/klippy"
    # Strip executable bit from legacy Python 2 interactive debug script
    chmod a-x "$ROOT/opt/k2-openklipper/klippy/console.py" 2>/dev/null || true
    # Keep empty docs/ dir so k2raker file_manager registers it with zero warnings (0 bytes)
    mkdir -p "$ROOT/opt/k2-openklipper/docs"
    # Ensure cross-compiled c_helper.so is never older than chelper C sources
    # (prevents Klipper from attempting an on-printer gcc rebuild when RTC reads 1970)
    if [ -f "$ROOT/opt/k2-openklipper/klippy/chelper/c_helper.so" ]; then
      touch -d "2026-01-01 00:00:00 UTC" "$ROOT/opt/k2-openklipper/klippy/chelper"/* 2>/dev/null || true
      touch -d "2026-01-02 00:00:00 UTC" "$ROOT/opt/k2-openklipper/klippy/chelper/c_helper.so"
    fi
    # Convenience symlinks for multi-call static Rust k2bin & daemons
    for bin_rel in k2bin/k2bin k2cam/k2cam k2busd/k2busd k2gcode/k2gcode k2pa/k2pa k2raker/k2raker k2vision/k2vision; do
      if [ -x "$ROOT/opt/k2-openklipper/$bin_rel" ]; then
        bname=$(basename "$bin_rel")
        ln -sfn "/opt/k2-openklipper/$bin_rel" "$ROOT/usr/bin/$bname"
      fi
    done
    if [ -x "$ROOT/opt/k2-openklipper/k2gcode/k2gcode" ]; then
      ln -sfn "/opt/k2-openklipper/k2gcode/k2gcode" "$ROOT/usr/bin/preprocess-cancellation"
    fi

    # 5. Install K2OS init, s6 service definitions, shims, and configuration
    install -Dm755 "${osDir}/init" "$ROOT/init"
    ln -sfn "${systemctlBin}/bin/systemctl" "$ROOT/usr/bin/systemctl"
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

    # Default Moonraker config & HelixScreen platform hooks/templates
    install -Dm644 "${osDir}/etc/moonraker.conf" "$ROOT/etc/moonraker.conf"
    cp -a "${osDir}/etc/helixscreen/." "$ROOT/etc/helixscreen/"
    chmod -R u+w "$ROOT/etc/helixscreen"
    chmod 755 "$ROOT/etc/helixscreen/hooks-k2-openklipper.sh"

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
HOME_URL="https://github.com/grant0013/K2-OpenKlipper"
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
export SSL_CERT_FILE="/etc/ssl/certs/ca-bundle.crt"
if [ -r /etc/TZ ]; then
    TZ=$(head -n 1 /etc/TZ 2>/dev/null || true)
    [ -n "$TZ" ] && export TZ
fi
for f in /etc/profile.d/*.sh; do
    [ -r "$f" ] && . "$f"
done
EOF

    cat <<'EOF' > "$ROOT/etc/sysctl.d/99-k2-openklipper.conf"
# K2-OpenKlipper OS eMMC wear reduction & zram tuning
vm.dirty_writeback_centisecs=3000
vm.dirty_expire_centisecs=6000
vm.swappiness=60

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

    # TLS root certificates for HTTPS (Moonraker / Python)
    ln -sfn "${pkgs.cacert}/etc/ssl/certs/ca-bundle.crt" "$ROOT/etc/ssl/certs/ca-bundle.crt"
    ln -sfn "${pkgs.cacert}/etc/ssl/certs/ca-bundle.crt" "$ROOT/etc/ssl/certs/ca-certificates.crt"

    # Symlink /usr/share/zoneinfo to tzdata already in Python's closure (0 extra bytes)
    for zd in "$ROOT"/nix/store/*-tzdata-*/share/zoneinfo; do
      if [ -d "$zd" ]; then
        mkdir -p "$ROOT/usr/share"
        ln -sfn "''${zd#"$ROOT"}" "$ROOT/usr/share/zoneinfo"
        break
      fi
    done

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

# 6b. Verify required entrypoints, /lib ABI, EVERY ELF's PT_INTERP + DT_NEEDED, and EVERY executable shebang
check_bins = [
    "bin/busybox",
    "bin/s6-svscan",
    "bin/s6-supervise",
    "usr/bin/systemctl",
    "usr/sbin/dropbear",
    "usr/sbin/wpa_supplicant",
    "usr/sbin/iw",
    "sbin/e2fsck",
    "sbin/fw_printenv",
    "usr/bin/python3",
    "opt/k2-openklipper/klippy/chelper/c_helper.so",
    "opt/k2-openklipper/k2fast/libk2fast.so",
    "opt/k2-openklipper/k2prtouch/libk2prtouch.so",
    "opt/k2-openklipper/k2bin/k2bin",
    "opt/k2-openklipper/k2cam/k2cam",
    "opt/k2-openklipper/k2busd/k2busd",
    "opt/k2-openklipper/k2gcode/k2gcode",
    "opt/k2-openklipper/k2pa/k2pa",
    "opt/k2-openklipper/k2raker/k2raker",
    "opt/k2-openklipper/k2vision/k2vision",
    "opt/helixscreen/bin/helix-screen",
    "opt/helixscreen/bin/helix-splash",
]

def resolve_in_root(p):
    cur = p if p.startswith("/") else ("/" + p)
    for _ in range(24):
        full = os.path.join(root, cur.lstrip("/"))
        if os.path.islink(full):
            t = os.readlink(full)
            if t.startswith("/"):
                cur = t
            else:
                cur = os.path.normpath(os.path.join(os.path.dirname(cur), t))
        else:
            return full
    return os.path.join(root, cur.lstrip("/"))

for rel in check_bins:
    fp = resolve_in_root("/" + rel)
    if not os.path.isfile(fp):
        sys.exit(f"ERROR: required binary missing from rootfs: /{rel} -> {fp}")

# Verify standard /lib loader + C++ runtime for prebuilt HelixScreen
for req_lib in ("ld-linux-armhf.so.3", "libc.so.6", "libm.so.6", "libpthread.so.0", "libstdc++.so.6", "libgcc_s.so.1"):
    lp = resolve_in_root("/lib/" + req_lib)
    if not os.path.isfile(lp):
        sys.exit(f"ERROR: required /lib/{req_lib} missing for HelixScreen ABI compatibility!")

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
