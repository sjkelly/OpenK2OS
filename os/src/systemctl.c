/*
 * Native s6 supervision shim for Moonraker's SystemdCliProvider (provider: systemd_cli).
 *
 * Replaces the subshell-heavy shell wrapper to eliminate Moonraker's 2-second
 * polling fork storm (~28 forks/poll -> 1 exec/poll, ~121 ms -> ~6 ms on T113-i).
 *
 * Reads s6's 35-byte supervise/status binary directly (zero external libraries,
 * zero child forks on show / list-units / is-active / status / --version) and
 * delegates start / stop / restart to s6-svc.
 *
 * Service name mapping under /run/service (or $OKL_S6_SERVICE_DIR):
 *   klipper        -> klipper
 *   moonraker      -> moonraker
 *   klipper-k2busd -> k2busd
 *   webcamd        -> k2cam
 *   KlipperScreen  -> helixscreen
 *   plus core K2OS services (dropbear, net-eth0, net-wlan0, ntpd, getty, tune-irq)
 */
#define _POSIX_C_SOURCE 200809L

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define S6_SVSTATUS_SIZE 35

static const char *get_svc_root(void) {
    const char *env = getenv("OKL_S6_SERVICE_DIR");
    return (env && env[0]) ? env : "/run/service";
}

static const char *get_state_dir(void) {
    const char *env = getenv("OKL_SHIM_STATE_DIR");
    return (env && env[0]) ? env : NULL;
}

static void strip_suffix(const char *in, char *out, size_t cap) {
    size_t len = strlen(in);
    const char *suf = ".service";
    size_t slen = strlen(suf);
    if (len > slen && strcmp(in + len - slen, suf) == 0) {
        len -= slen;
    }
    if (len >= cap) {
        len = cap - 1;
    }
    memcpy(out, in, len);
    out[len] = '\0';
}

static int map_s6_dir(const char *raw_svc, char *out, size_t cap) {
    char svc[128];
    const char *s6_name = NULL;
    strip_suffix(raw_svc, svc, sizeof(svc));

    if (strcmp(svc, "klipper") == 0) {
        s6_name = "klipper";
    } else if (strcmp(svc, "moonraker") == 0) {
        s6_name = "moonraker";
    } else if (strcmp(svc, "klipper-k2busd") == 0 || strcmp(svc, "k2busd") == 0) {
        s6_name = "k2busd";
    } else if (strcmp(svc, "webcamd") == 0 || strcmp(svc, "k2cam") == 0) {
        s6_name = "k2cam";
    } else if (strcmp(svc, "KlipperScreen") == 0 || strcmp(svc, "helixscreen") == 0) {
        s6_name = "helixscreen";
    } else if (strcmp(svc, "dropbear") == 0 ||
               strcmp(svc, "net-eth0") == 0 || strcmp(svc, "net-wlan0") == 0 ||
               strcmp(svc, "ntpd") == 0 || strcmp(svc, "getty") == 0 ||
               strcmp(svc, "tune-irq") == 0) {
        s6_name = svc;
    } else {
        return 0;
    }

    int n = snprintf(out, cap, "%s/%s", get_svc_root(), s6_name);
    return (n > 0 && (size_t)n < cap);
}

static int dir_exists(const char *path) {
    struct stat st;
    return stat(path, &st) == 0 && S_ISDIR(st.st_mode);
}

/*
 * Check s6 supervision status with zero forks:
 *   1. Open <dir>/supervise/control O_WRONLY|O_NONBLOCK — succeeds iff s6-supervise
 *      is alive and holding the read end of the control FIFO (ENXIO if dead).
 *   2. Read the 35-byte <dir>/supervise/status file (s6_svstatus_unpack layout):
 *        bytes  0..11: TAI64N stamp
 *        bytes 12..23: TAI64N readystamp
 *        bytes 24..31: uint64 big-endian pid (non-zero => process active)
 *        bytes 32..33: uint16 big-endian wstat
 *        byte      34: flags (bit 0=paused, bit 1=finishing, bit 2=wantup, bit 3=ready)
 *   Matches `s6-svstat -o up`: `pid != 0 && !flagfinishing`.
 */
static int is_s6_up(const char *dir) {
    char path[PATH_MAX];
    int n = snprintf(path, sizeof(path), "%s/supervise/control", dir);
    if (n <= 0 || (size_t)n >= sizeof(path)) {
        return 0;
    }
    int ctl = open(path, O_WRONLY | O_NONBLOCK | O_CLOEXEC);
    if (ctl < 0) {
        return 0;
    }
    close(ctl);

    n = snprintf(path, sizeof(path), "%s/supervise/status", dir);
    if (n <= 0 || (size_t)n >= sizeof(path)) {
        return 0;
    }
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return 0;
    }
    unsigned char buf[S6_SVSTATUS_SIZE];
    ssize_t got = 0;
    while (got < S6_SVSTATUS_SIZE) {
        ssize_t r = read(fd, buf + got, (size_t)(S6_SVSTATUS_SIZE - got));
        if (r < 0) {
            if (errno == EINTR) continue;
            close(fd);
            return 0;
        }
        if (r == 0) break;
        got += r;
    }
    close(fd);
    if (got < S6_SVSTATUS_SIZE) {
        return 0;
    }

    int finishing = (buf[34] & 2) != 0;
    if (finishing) {
        return 0;
    }
    for (int i = 24; i < 32; i++) {
        if (buf[i] != 0) {
            return 1;
        }
    }
    return 0;
}

static int is_running(const char *raw_svc) {
    char svc[128];
    strip_suffix(raw_svc, svc, sizeof(svc));

    const char *sdir = get_state_dir();
    if (sdir) {
        char path[PATH_MAX];
        int n = snprintf(path, sizeof(path), "%s/%s.running", sdir, svc);
        return (n > 0 && (size_t)n < sizeof(path) && access(path, F_OK) == 0);
    }

    char dir[PATH_MAX];
    if (!map_s6_dir(svc, dir, sizeof(dir))) {
        return 0;
    }
    return is_s6_up(dir);
}

static void print_unit_line(const char *svc) {
    if (is_running(svc)) {
        printf("%s.service loaded active running K2-OpenKlipper %s\n", svc, svc);
    } else {
        printf("%s.service loaded inactive dead K2-OpenKlipper %s\n", svc, svc);
    }
}

static int cmd_list_units(void) {
    const char *sdir = get_state_dir();
    if (sdir) {
        char list_path[PATH_MAX];
        snprintf(list_path, sizeof(list_path), "%s/services.list", sdir);
        FILE *f = fopen(list_path, "r");
        if (f) {
            char line[128];
            while (fgets(line, sizeof(line), f)) {
                size_t len = strlen(line);
                while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r' ||
                                   line[len - 1] == ' ' || line[len - 1] == '\t')) {
                    line[--len] = '\0';
                }
                if (len > 0) {
                    print_unit_line(line);
                }
            }
            fclose(f);
            return 0;
        }
        const char *defaults[] = {
            "klipper", "moonraker", "klipper-k2busd", "webcamd", "KlipperScreen"
        };
        for (size_t i = 0; i < sizeof(defaults) / sizeof(defaults[0]); i++) {
            print_unit_line(defaults[i]);
        }
        return 0;
    }

    const char *root = get_svc_root();
    char path[PATH_MAX];
    print_unit_line("klipper");
    print_unit_line("moonraker");
    snprintf(path, sizeof(path), "%s/k2busd", root);
    if (dir_exists(path)) {
        print_unit_line("klipper-k2busd");
    }
    snprintf(path, sizeof(path), "%s/k2cam", root);
    if (dir_exists(path)) {
        print_unit_line("webcamd");
    }
    snprintf(path, sizeof(path), "%s/helixscreen", root);
    if (dir_exists(path) &&
        (access("/opt/helixscreen/bin/helix-screen", X_OK) == 0 ||
         access("/mnt/UDISK/helixscreen/bin/helix-screen", X_OK) == 0)) {
        print_unit_line("KlipperScreen");
    }
    return 0;
}

static void print_prop(const char *prop, int value_only, const char *svc,
                       const char *astate, const char *sstate) {
    if (strcmp(prop, "ActiveState") == 0) {
        if (value_only) printf("%s\n", astate);
        else printf("ActiveState=%s\n", astate);
    } else if (strcmp(prop, "SubState") == 0) {
        if (value_only) printf("%s\n", sstate);
        else printf("SubState=%s\n", sstate);
    } else if (strcmp(prop, "Description") == 0) {
        if (value_only) printf("K2-OpenKlipper %s\n", svc);
        else printf("Description=K2-OpenKlipper %s\n", svc);
    } else if (strcmp(prop, "User") == 0) {
        if (value_only) printf("root\n");
        else printf("User=root\n");
    } else if (strcmp(prop, "FragmentPath") == 0) {
        if (value_only) printf("/etc/s6/services/%s/run\n", svc);
        else printf("FragmentPath=/etc/s6/services/%s/run\n", svc);
    } else {
        if (value_only) printf("\n");
        else printf("%s=\n", prop);
    }
}

static int cmd_show(int argc, char **argv) {
    int value_only = 0;
    const char *props = "ActiveState,SubState";
    int idx = 0;

    while (idx < argc) {
        if (strcmp(argv[idx], "-p") == 0) {
            idx++;
            if (idx < argc) {
                props = argv[idx++];
            }
        } else if (strncmp(argv[idx], "--property=", 11) == 0) {
            props = argv[idx] + 11;
            idx++;
        } else if (strcmp(argv[idx], "--value") == 0) {
            value_only = 1;
            idx++;
        } else if (argv[idx][0] == '-') {
            idx++;
        } else {
            break;
        }
    }

    int first = 1;
    for (; idx < argc; idx++) {
        if (!first) {
            putchar('\n');
        }
        first = 0;

        char svc[128];
        strip_suffix(argv[idx], svc, sizeof(svc));
        int up = is_running(svc);
        const char *astate = up ? "active" : "inactive";
        const char *sstate = up ? "running" : "dead";

        const char *p = props;
        while (*p) {
            const char *comma = strchr(p, ',');
            size_t plen = comma ? (size_t)(comma - p) : strlen(p);
            char prop[64];
            if (plen >= sizeof(prop)) plen = sizeof(prop) - 1;
            memcpy(prop, p, plen);
            prop[plen] = '\0';
            if (plen > 0) {
                print_prop(prop, value_only, svc, astate, sstate);
            }
            if (!comma) break;
            p = comma + 1;
        }
    }
    return 0;
}

static int cmd_status(int argc, char **argv) {
    if (argc < 1 || !argv[0][0]) {
        return 2;
    }
    const char *target = argv[0];
    char unit[160] = "";

    const char *sdir = get_state_dir();
    if (sdir) {
        char pid_path[PATH_MAX];
        snprintf(pid_path, sizeof(pid_path), "%s/pid.%s", sdir, target);
        FILE *f = fopen(pid_path, "r");
        if (f) {
            if (fgets(unit, sizeof(unit), f)) {
                size_t len = strlen(unit);
                while (len > 0 && (unit[len - 1] == '\n' || unit[len - 1] == '\r')) {
                    unit[--len] = '\0';
                }
            }
            fclose(f);
        }
    }

    if (!unit[0]) {
        int all_digits = 1;
        for (const char *c = target; *c; c++) {
            if (!isdigit((unsigned char)*c)) {
                all_digits = 0;
                break;
            }
        }
        if (all_digits) {
            char cmd_path[PATH_MAX];
            snprintf(cmd_path, sizeof(cmd_path), "/proc/%s/cmdline", target);
            int fd = open(cmd_path, O_RDONLY | O_CLOEXEC);
            if (fd >= 0) {
                char buf[2048];
                ssize_t n = read(fd, buf, sizeof(buf) - 1);
                close(fd);
                if (n > 0) {
                    for (ssize_t i = 0; i < n; i++) {
                        if (buf[i] == '\0') buf[i] = ' ';
                    }
                    buf[n] = '\0';
                    if (strstr(buf, "klippy.py")) {
                        snprintf(unit, sizeof(unit), "klipper.service");
                    } else if (strstr(buf, "k2raker") || strstr(buf, "moonraker.py")) {
                        snprintf(unit, sizeof(unit), "moonraker.service");
                    } else if (strstr(buf, "k2busd")) {
                        snprintf(unit, sizeof(unit), "klipper-k2busd.service");
                    } else if (strstr(buf, "k2cam")) {
                        snprintf(unit, sizeof(unit), "webcamd.service");
                    } else if (strstr(buf, "helix-screen") || strstr(buf, "harkscreen")) {
                        snprintf(unit, sizeof(unit), "KlipperScreen.service");
                    }
                }
            }
        }
    }

    char svc[128];
    if (!unit[0]) {
        strip_suffix(target, svc, sizeof(svc));
        snprintf(unit, sizeof(unit), "%s.service", svc);
    } else {
        strip_suffix(unit, svc, sizeof(svc));
    }

    if (is_running(svc)) {
        printf("* %s - K2-OpenKlipper %s\n", unit, svc);
        printf("   Active: active (running)\n");
        return 0;
    } else {
        printf("* %s - K2-OpenKlipper %s\n", unit, svc);
        printf("   Active: inactive (dead)\n");
        return 3;
    }
}

static int cmd_action(const char *action, int argc, char **argv) {
    if (argc < 1 || !argv[0][0]) {
        fprintf(stderr, "systemctl %s requires a service name\n", action);
        return 2;
    }
    char svc[128];
    strip_suffix(argv[0], svc, sizeof(svc));

    const char *sdir = get_state_dir();
    if (sdir) {
        char log_path[PATH_MAX];
        snprintf(log_path, sizeof(log_path), "%s/actions.log", sdir);
        FILE *f = fopen(log_path, "a");
        if (f) {
            fprintf(f, "%s %s\n", action, svc);
            fclose(f);
        }
        char run_path[PATH_MAX];
        snprintf(run_path, sizeof(run_path), "%s/%s.running", sdir, svc);
        if (strcmp(action, "start") == 0 || strcmp(action, "restart") == 0) {
            int fd = open(run_path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
            if (fd >= 0) close(fd);
        } else if (strcmp(action, "stop") == 0) {
            unlink(run_path);
        }
        return 0;
    }

    char dir[PATH_MAX];
    if (!map_s6_dir(svc, dir, sizeof(dir))) {
        fprintf(stderr, "Unknown service: %s\n", svc);
        return 1;
    }
    if (!dir_exists(dir)) {
        fprintf(stderr, "Service directory missing: %s\n", dir);
        return 1;
    }

    const char *flag = NULL;
    if (strcmp(action, "start") == 0) {
        flag = "-u";
    } else if (strcmp(action, "stop") == 0) {
        flag = "-d";
    } else if (strcmp(action, "restart") == 0) {
        flag = "-r";
    } else {
        fprintf(stderr, "Unsupported action: %s\n", action);
        return 1;
    }

    if (strcmp(action, "restart") == 0 && strcmp(svc, "moonraker") == 0) {
        /* Background restart so Moonraker finishes sending its HTTP response. */
        pid_t pid = fork();
        if (pid < 0) {
            perror("fork");
            return 1;
        }
        if (pid > 0) {
            return 0;
        }
        (void)setsid();
        int dn = open("/dev/null", O_RDWR);
        if (dn >= 0) {
            dup2(dn, STDIN_FILENO);
            dup2(dn, STDOUT_FILENO);
            dup2(dn, STDERR_FILENO);
            if (dn > 2) close(dn);
        }
        sleep(1);
        execlp("s6-svc", "s6-svc", "-r", dir, (char *)NULL);
        _exit(127);
    }

    execlp("s6-svc", "s6-svc", flag, dir, (char *)NULL);
    perror("s6-svc");
    return 127;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: systemctl <list-units|show|status|start|stop|restart|is-active|reboot|poweroff|--version> ...\n");
        return 2;
    }

    const char *cmd = argv[1];
    if (strcmp(cmd, "--version") == 0 || strcmp(cmd, "-V") == 0) {
        printf("systemd 255 (K2-OpenKlipper s6)\n+S6 -SYSTEMD\n");
        return 0;
    }
    if (strcmp(cmd, "list-units") == 0) {
        return cmd_list_units();
    }
    if (strcmp(cmd, "show") == 0) {
        return cmd_show(argc - 2, argv + 2);
    }
    if (strcmp(cmd, "status") == 0) {
        return cmd_status(argc - 2, argv + 2);
    }
    if (strcmp(cmd, "start") == 0 || strcmp(cmd, "stop") == 0 || strcmp(cmd, "restart") == 0) {
        return cmd_action(cmd, argc - 2, argv + 2);
    }
    if (strcmp(cmd, "is-active") == 0) {
        if (argc < 3) return 3;
        if (is_running(argv[2])) {
            printf("active\n");
            return 0;
        }
        printf("inactive\n");
        return 3;
    }
    if (strcmp(cmd, "reboot") == 0 || strcmp(cmd, "poweroff") == 0) {
        const char *sdir = get_state_dir();
        if (sdir) {
            char log_path[PATH_MAX];
            snprintf(log_path, sizeof(log_path), "%s/actions.log", sdir);
            FILE *f = fopen(log_path, "a");
            if (f) {
                fprintf(f, "%s\n", cmd);
                fclose(f);
            }
            return 0;
        }
        if (strcmp(cmd, "reboot") == 0) {
            execl("/sbin/reboot", "reboot", (char *)NULL);
            perror("reboot");
        } else {
            execl("/sbin/poweroff", "poweroff", (char *)NULL);
            perror("poweroff");
        }
        return 127;
    }

    fprintf(stderr, "Unsupported systemctl command: %s\n", cmd);
    return 1;
}
