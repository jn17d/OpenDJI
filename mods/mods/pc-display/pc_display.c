/*
 * mod_pc_display — PC -> N3 H.264 receiver + OMX tunnel (original MIT code).
 *
 * Protocol (E420Z n3h264live / docs/PC-TO-GOGGLES.md):
 *   TCP 5572, each access unit = [u32 LE length][Annex-B AU]
 *
 * The listener/AU parser is always present. With ODJI_PC_DISPLAY_OMX=1 the
 * worker also opens the documented vc8000d -> extra_blending tunnel via
 * pc_omx.c and feeds each AU to it. On N3 the probe reaches tunnel=0 but the
 * sink Idle transition needs an E420Z hook_overlay-equivalent display hook;
 * see analysis/pc-omx-tunnel-2026-12-04.md.
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>

#include "../../api.h"

#ifdef ODJI_PC_DISPLAY_OMX
#include "pc_omx.h"
#endif

#define PC_PORT 5572
#define PC_TEMP_PORT 5573
#define PC_LOG  "/data/local/tmp/odji/pc-display.log"
#define PC_MAX_AU (1024 * 1024)
#define PC_OSD_MAGIC 0xB4700004u

/* Parse one length-prefixed AU or OSD control packet from buf[*off..len).
 * Returns 2 = OSD control (4B), 1 = AU, 0 = need more data, -1 = invalid. */
int pc_display_parse(const uint8_t *buf, size_t len, size_t *off,
                     const uint8_t **au, size_t *au_len)
{
    size_t o = *off;
    if (o > len || len - o < 4) return 0;
    uint32_t n = (uint32_t)buf[o] | ((uint32_t)buf[o + 1] << 8) |
                 ((uint32_t)buf[o + 2] << 16) | ((uint32_t)buf[o + 3] << 24);
    if (n == PC_OSD_MAGIC) {
        if (len - o - 4 < 4) return 0;
        *au = buf + o + 4;
        *au_len = 4;
        *off = o + 8;
        return 2;
    }
    if (n == 0 || n > PC_MAX_AU) return -1;
    if (len - o - 4 < n) return 0;
    *au = buf + o + 4;
    *au_len = n;
    *off = o + 4 + n;
    return 1;
}

#ifndef ODJI_PC_DISPLAY_TEST

#include <pthread.h>
#include <dlfcn.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netinet/ip.h>
#include <arpa/inet.h>
#include <signal.h>
#include <sys/prctl.h>

static volatile int g_run;
static pthread_t g_thread;
static int g_listen = -1;
static int g_temp_listen = -1;
static int g_lock_fd = -1;
static uint32_t *g_grap0_fbs[4];
static int g_grap0_n = 0;
static void logline(const char *fmt, ...)
{
    FILE *f = fopen(PC_LOG, "a");
    if (!f) return;
    va_list ap;
    va_start(ap, fmt);
    vfprintf(f, fmt, ap);
    va_end(ap);
    fputc('\n', f);
    fclose(f);
}

#ifdef ODJI_PC_DISPLAY_OMX
static pc_omx_t *g_omx;
static void omx_log(void *ud, const char *msg)
{
    (void)ud;
    logline("omx: %s", msg);
}
#endif

static int nal_type(const uint8_t *au, size_t n)
{
    if (n >= 4 && au[0] == 0 && au[1] == 0 && au[2] == 0 && au[3] == 1)
        return n > 4 ? (au[4] & 0x1f) : -1;
    if (n >= 3 && au[0] == 0 && au[1] == 0 && au[2] == 1)
        return n > 3 ? (au[3] & 0x1f) : -1;
    return -1;
}

static int scan_grap0_dmabufs(uint32_t **out, int max_n)
{
    FILE *f = fopen("/proc/self/maps", "r");
    if (!f) return 0;
    int found = 0;
    char line[512];
    while (fgets(line, sizeof line, f)) {
        if (!strstr(line, "dmabuf") && !strstr(line, "ion") &&
            !strstr(line, "gralloc"))
            continue;
        unsigned long lo = 0, hi = 0;
        char perms[8] = {0};
        if (sscanf(line, "%lx-%lx %7s", &lo, &hi, perms) != 3) continue;
        if (perms[0] != 'r' || perms[1] != 'w' || perms[3] != 's') continue;
        if (hi - lo != 1920UL * 1080UL * 4UL) continue;
        if (out && found < max_n) out[found] = (uint32_t *)lo;
        found++;
    }
    fclose(f);
    return found;
}

static int clear_grap0_dmabufs(void)
{
    uint32_t *fbs[4] = {0};
    int n = scan_grap0_dmabufs(fbs, 4);
    int limit = n < 4 ? n : 4;
    for (int i = 0; i < limit; i++) {
        memset(fbs[i], 0, 1920UL * 1080UL * 4UL);
        g_grap0_fbs[i] = fbs[i];
    }
    g_grap0_n = limit;
    return limit;
}

static void clear_grap0_cb(void)
{
    (void)clear_grap0_dmabufs();
}

static void clear_grap0_before_release(void)
{
    typedef void (*set_fn)(void (*)(void));
    typedef int (*repush_fn)(void);
    set_fn set_pre = (set_fn)dlsym(RTLD_DEFAULT,
                                   "odji_display_hook_set_pre_push");
    repush_fn repush = (repush_fn)dlsym(RTLD_DEFAULT,
                                        "odji_display_hook_repush");
    if (set_pre) set_pre(clear_grap0_cb);
    int cleared = clear_grap0_dmabufs();
    int pushed = repush ? repush() : -1;
    if (repush) {
        usleep(40 * 1000);
        cleared = clear_grap0_dmabufs();
        pushed = repush();
        usleep(40 * 1000);
    }
    logline("grap0: cleared=%d repush=%d", cleared, pushed);
}

static int acquire_lock(void);
static int has_grap0_dmabuf(void);

static long read_max_soc_temp_mc(void)
{
    long best = -1;
    char path[96], buf[32];
    for (int i = 0; i <= 4; i++) {
        snprintf(path, sizeof path,
                 "/sys/devices/platform/soc/f8100000.apb/f8046000.omc/temp%d", i);
        int fd = open(path, O_RDONLY);
        if (fd < 0) continue;
        ssize_t n = read(fd, buf, sizeof buf - 1);
        close(fd);
        if (n <= 0) continue;
        buf[n] = '\0';
        long v = strtol(buf, NULL, 10);
        if (v > best) best = v;
    }
    return best;
}

static void *temp_worker(void *arg)
{
    (void)arg;
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return NULL;
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof sa);
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    sa.sin_port = htons(PC_TEMP_PORT);
    if (bind(s, (struct sockaddr *)&sa, sizeof sa) < 0 || listen(s, 4) < 0) {
        close(s);
        return NULL;
    }
    g_temp_listen = s;
    while (g_run) {
        int c = accept(s, NULL, NULL);
        if (c < 0) break;
        long mc = read_max_soc_temp_mc();
        char resp[32];
        int len = snprintf(resp, sizeof resp, "%ld\n", mc);
        if (len > 0) (void)send(c, resp, (size_t)len, MSG_NOSIGNAL);
        close(c);
    }
    close(s);
    g_temp_listen = -1;
    return NULL;
}

static void *worker(void *arg)
{
    (void)arg;
#ifdef ODJI_PC_DISPLAY_OMX
    static pc_omx_api_t api;
    int omx_want = 0;
    const char *want = getenv("ODJI_PC_DISPLAY_OMX");
    if (want && want[0] == '1') {
        /* Load the core before any fork: dlopen after fork can deadlock on
         * the linker lock held by a thread that no longer exists. */
        if (pc_omx_api_load(&api) == 0) {
            logline("omx: api loaded");
            omx_want = 1;
        } else {
            logline("omx: api load failed (%s)", pc_omx_api_error);
        }
    }

    if (omx_want) {
        const char *arm = getenv("ODJI_PC_DISPLAY_ARM");
        if (arm && arm[0] == '1') {
            logline("waiting for /data/local/tmp/odji/pc-display-arm");
            int ok = 0;
            for (int i = 0; i < 1800; i++) {
                if (access("/data/local/tmp/odji/pc-display-arm", F_OK) == 0) {
                    ok = 1;
                    break;
                }
                usleep(100 * 1000);
            }
            logline("arm %s", ok ? "ok" : "timeout");
            if (!ok) return NULL;
        }
    }

    if (omx_want) {
        typedef int (*repush_fn)(void);
        repush_fn repush = (repush_fn)dlsym(RTLD_DEFAULT,
                                            "odji_display_hook_repush");
        int have_fb = 0;
        for (int i = 0; i < 80; i++) {
            if (has_grap0_dmabuf() > 0 && (!repush || repush() == 0)) {
                have_fb = 1;
                break;
            }
            usleep(100 * 1000);
        }
        if (!have_fb) {
            logline("no active grap0 display push in pid %d, skipping", (int)getpid());
            return NULL;
        }
        if (acquire_lock() != 0) {
            logline("another UI instance owns pc-display.lock (pid %d), exiting",
                    (int)getpid());
            _exit(0);
        }
        clear_grap0_before_release();
        int wr = pc_omx_warmup(&api, omx_log, NULL);
        logline("omx: warmup %s", wr == 0 ? "ok" : "failed");
    } else if (acquire_lock() != 0) {
        logline("another instance owns pc-display.lock");
        return NULL;
    }

    /* Documented display release: fork, close the inherited display fds,
     * kill the UI parent, then open the sink in the child. Opt-in. */
    const char *rel = getenv("ODJI_PC_DISPLAY_RELEASE");
    if (rel && rel[0] == '1' && omx_want) {
        pid_t c = fork();
        if (c > 0) {
            logline("release: parent waits for the child");
            for (;;) pause();
        }
        if (c == 0) {
            setsid();
            prctl(PR_SET_NAME, (unsigned long)"odji_pcd", 0, 0, 0);
            if (!getenv("ODJI_PC_DISPLAY_NO_CLOSE"))
                for (int fd = 3; fd < 1024; fd++) {
                    if (fd != g_lock_fd) close(fd);
                }
            pid_t pp = getppid();
            if (!getenv("ODJI_PC_DISPLAY_NO_KILL")) {
                kill(pp, SIGKILL);
                logline("release: child killed UI parent %d", (int)pp);
            } else {
                logline("release: child keeps UI parent %d", (int)pp);
            }
            logline("release: child continues");
        }
    }

    if (omx_want) {
        g_omx = pc_omx_open(&api, omx_log, NULL);
        logline("omx: open %s", g_omx ? "ok" : "failed");
        if (!g_omx) {
            logline("omx: aborting listener due to open failure");
            return NULL;
        }
    }
#endif
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) { logline("socket failed"); return NULL; }
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof sa);
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    sa.sin_port = htons(PC_PORT);
    if (bind(s, (struct sockaddr *)&sa, sizeof sa) < 0 ||
        listen(s, 1) < 0) {
        logline("bind/listen %d failed", PC_PORT);
        close(s);
        return NULL;
    }
    g_listen = s;
    pthread_t temp_th;
    if (pthread_create(&temp_th, NULL, temp_worker, NULL) == 0)
        pthread_detach(temp_th);
    logline("listening on %d", PC_PORT);
    while (g_run) {
        int c = accept(s, NULL, NULL);
        if (c < 0) break;
        int nodelay = 1, tos = IPTOS_LOWDELAY;
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof nodelay);
        setsockopt(c, IPPROTO_IP, IP_TOS, &tos, sizeof tos);
        logline("client connected");
        uint8_t *buf = NULL;
        size_t cap = 0, off = 0;
        unsigned long au_count = 0;
        int debug_aus = getenv("ODJI_PC_DISPLAY_DEBUG") != NULL;
        for (;;) {
            uint8_t tmp[65536];
            ssize_t r = read(c, tmp, sizeof tmp);
            if (r <= 0) break;
            if (off + (size_t)r > cap) {
                size_t nc = (cap ? cap * 2 : 65536);
                while (nc < off + (size_t)r) nc *= 2;
                uint8_t *nb = realloc(buf, nc);
                if (!nb) { free(buf); buf = NULL; break; }
                buf = nb;
                cap = nc;
            }
            memcpy(buf + off, tmp, (size_t)r);
            off += (size_t)r;
            int bad = 0;
            size_t o = 0;
            for (;;) {
                const uint8_t *au = NULL;
                size_t alen = 0;
                int rc = pc_display_parse(buf, off, &o, &au, &alen);
                if (rc < 0) { logline("invalid AU length"); bad = 1; break; }
                if (rc == 0) break;
                if (rc == 2) {
                    continue;
                }
                if (au_count < 3 || debug_aus)
                    logline("AU %zu bytes nal=%d", alen, nal_type(au, alen));
                au_count++;
#ifdef ODJI_PC_DISPLAY_OMX
                if (g_omx) pc_omx_feed(g_omx, au, alen);
#endif
            }
            if (o > 0) {
                if (off > o) memmove(buf, buf + o, off - o);
                off -= o;
            }
            if (bad) break;
        }
        free(buf);
        close(c);
        logline("client closed");
#ifdef ODJI_PC_DISPLAY_OMX
        if (rel && rel[0] == '1') {
            logline("release: restoring stock UI");
            execl("/system/bin/sh", "sh", "-c",
                  "setprop dji.glasses_service 1", (char *)NULL);
        }
#endif
    }
    close(s);
    g_listen = -1;
    return NULL;
}

static int acquire_lock(void)
{
    g_lock_fd = open("/data/local/tmp/odji/pc-display.lock",
                     O_CREAT | O_RDWR, 0666);
    if (g_lock_fd < 0) return -1;
    if (flock(g_lock_fd, LOCK_EX | LOCK_NB) != 0) {
        close(g_lock_fd);
        g_lock_fd = -1;
        return -1;
    }
    return 0;
}

static int has_grap0_dmabuf(void)
{
    return scan_grap0_dmabufs(NULL, 0);
}

static int is_ui_process(void)
{
    char comm[32] = {0};
    FILE *f = fopen("/proc/self/comm", "r");
    if (!f) return 0;
    if (!fgets(comm, sizeof comm, f)) comm[0] = '\0';
    fclose(f);
    return strstr(comm, "dji_glasses") != NULL;
}

static int mod_init(void)
{
    if (!is_ui_process()) return 1;

    g_run = 1;
    if (pthread_create(&g_thread, NULL, worker, NULL) != 0) {
        logline("pthread_create failed");
        g_run = 0;
        return 1;
    }
    return 0;
}

static void mod_exit(void)
{
    if (g_lock_fd >= 0) {
        close(g_lock_fd);
        unlink("/data/local/tmp/odji/pc-display.lock");
        g_lock_fd = -1;
    }
#ifdef ODJI_PC_DISPLAY_OMX
    if (g_omx) {
        pc_omx_close(g_omx);
        g_omx = NULL;
    }
#endif
    g_run = 0;
    if (g_temp_listen >= 0) close(g_temp_listen);
    if (g_listen >= 0) close(g_listen);
    pthread_join(g_thread, NULL);
}

/* Direct-preload autostart (E420Z-loader/direct LD_PRELOAD path), opt-in. */
__attribute__((constructor)) static void pc_ctor(void)
{
    const char *a = getenv("ODJI_PC_DISPLAY_AUTOSTART");
    if (a && a[0] == '1') mod_init();
}

static const odji_mod_t MOD = {
    .name = "pc-display",
    .version = "0.1.0",
    .api_version = ODJI_MOD_API_VERSION,
    .init = mod_init,
    .exit = mod_exit,
    .register_menu = NULL,
};

ODJI_MOD_API_EXPORT const odji_mod_t *odji_mod_entry(void)
{
    return &MOD;
}

#endif /* !ODJI_PC_DISPLAY_TEST */
