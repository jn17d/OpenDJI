/*
 * pc_omx.c — original MIT implementation of the documented N3 OMX tunnel:
 *
 *   OMX.dji.video_decoder.avc.vc8000d  --tunnel(1 -> 0)-->
 *   OMX.dji.iv_renderer.yuv.extra_blending
 *
 * Facts taken from E420Z docs/PC-TO-GOGGLES.md (docs are MIT; the AGPL
 * h264live.c is not copied). See pc_omx.h for the sequence.
 */
#define _GNU_SOURCE
#include "pc_omx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <unistd.h>

#define PC_SINK_URL \
    "{\"config_file\":\"/etc/display_frame_rate_map.json\"," \
    "\"enable_aux_liveview\":false," \
    "\"sub_stream_h_offset\":144,\"sub_stream_v_offset\":64," \
    "\"sub_stream_width\":496,\"sub_stream_height\":280," \
    "\"notify_sub_stream_alive_status\":true}"

struct pc_omx {
    const pc_omx_api_t *api;
    pc_omx_log_fn log;
    void *ud;

    OMX_HANDLETYPE dec;
    OMX_HANDLETYPE sink;
    OMX_U32 in_port, out_port;
    OMX_U32 sink_main, sink_sub;

    OMX_BUFFERHEADERTYPE *in[PC_OMX_IN_BUF];
    int n_in;
    long in_size;
    OMX_BUFFERHEADERTYPE *sub[PC_OMX_SUB_BUF];
    int n_sub;
    OMX_U32 sub_w, sub_h;
    int sub_busy[PC_OMX_SUB_BUF];
    int sub_i;

    volatile int dec_state_ok, dec_err;
    volatile int sink_state_ok, sink_err;
    volatile unsigned long empty_calls, sink_empty;

    int tunnel;
    int ready;
    int cfg_done;
    unsigned long sent;
    int in_i;
    unsigned long ts;
    unsigned long frames;
};

static void plog(pc_omx_t *o, const char *fmt, ...)
{
    char b[256];
    va_list ap;
    if (!o || !o->log) return;
    va_start(ap, fmt);
    vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    o->log(o->ud, b);
}

static void set_ver(OMX_PARAM_PORTDEFINITIONTYPE *pd)
{
    memset(pd, 0, sizeof *pd);
    pd->nSize = sizeof *pd;
    pd->nVersion.s.nVersionMajor = 1;
    pd->nVersion.s.nVersionMinor = 0;
    pd->nVersion.s.nRevision = 0;
    pd->nVersion.s.nStep = 0;
}

/* ------------------------------------------------------------- callbacks */

static OMX_ERRORTYPE cb_event(OMX_HANDLETYPE h, OMX_PTR app, OMX_EVENTTYPE e,
                              OMX_U32 d1, OMX_U32 d2, OMX_PTR ed)
{
    pc_omx_t *o = (pc_omx_t *)app;
    (void)d2;
    (void)ed;
    if (e == OMX_EventCmdComplete && d1 == OMX_CommandStateSet) {
        if (h == o->dec) o->dec_state_ok = 1;
        else o->sink_state_ok = 1;
    } else if (e == OMX_EventError) {
        if (h == o->dec) o->dec_err = (int)d1;
        else o->sink_err = (int)d1;
        plog(o, "%s event error %d", h == o->dec ? "dec" : "sink", (int)d1);
    }
    return OMX_ErrorNone;
}

static OMX_ERRORTYPE cb_empty(OMX_HANDLETYPE h, OMX_PTR app,
                              OMX_BUFFERHEADERTYPE *b)
{
    pc_omx_t *o = (pc_omx_t *)app;
    if (h == o->dec) {
        __atomic_add_fetch(&o->empty_calls, 1, __ATOMIC_RELAXED);
    } else {
        __atomic_add_fetch(&o->sink_empty, 1, __ATOMIC_RELAXED);
        for (int i = 0; i < o->n_sub; i++)
            if (b == o->sub[i]) o->sub_busy[i] = 0;
    }
    return OMX_ErrorNone;
}

static OMX_ERRORTYPE cb_fill(OMX_HANDLETYPE h, OMX_PTR app,
                             OMX_BUFFERHEADERTYPE *b)
{
    pc_omx_t *o = (pc_omx_t *)app;
    if (b->nFlags & OMX_BUFFERFLAG_EOS) return OMX_ErrorNone;
    if (h == o->dec && !o->tunnel) o->api->FillThisBuffer(h, b);
    return OMX_ErrorNone;
}

static OMX_CALLBACKTYPE g_cbs = { cb_event, cb_empty, cb_fill };

/* ---------------------------------------------------------------- helpers */

static int wait_state(pc_omx_t *o, OMX_HANDLETYPE h, int sink, OMX_STATETYPE st,
                      int timeout_ms)
{
    volatile int *ok = sink ? &o->sink_state_ok : &o->dec_state_ok;
    volatile int *err = sink ? &o->sink_err : &o->dec_err;
    *ok = 0;
    *err = 0;
    OMX_STATETYPE cur = OMX_StateInvalid;
    (void)cur;
    OMX_ERRORTYPE e = o->api->SendCommand(h, OMX_CommandStateSet, st, NULL);
    if (e != OMX_ErrorNone) {
        plog(o, "state %d send failed: %d", (int)st, (int)e);
        return -1;
    }
    for (int i = 0; i < timeout_ms / 10; i++) {
        if (*ok) return 0;
        /* Event-driven only: N3's extra_blending sink has an unreliable
         * GetState (crashes mid-transition), so never poll it. SameState from
         * the EventHandler means the component already sits in the target
         * state; anything else is fatal. */
        if (*err == (int)OMX_ErrorSameState) {
            plog(o, "%s same-state %d, treating as reached", sink ? "sink" : "dec", (int)st);
            return 0;
        }
        if (*err) {
            plog(o, "%s event err %d waiting state %d", sink ? "sink" : "dec", *err, (int)st);
            return -1;
        }
        usleep(10 * 1000);
    }
    plog(o, "%s state %d timeout", sink ? "sink" : "dec", (int)st);
    return -1;
}

static void sink_set_url(pc_omx_t *o)
{
    unsigned char buf[0x200];
    const char *url = PC_SINK_URL;
    int n = (int)strlen(url);
    memset(buf, 0, sizeof buf);
    *(unsigned int *)buf = (unsigned int)(n + 0xd);
    *(unsigned int *)(buf + 4) = 1;
    memcpy(buf + 8, url, (size_t)n + 1);
    OMX_ERRORTYPE e = o->api->SetParameter(
        o->sink, (OMX_INDEXTYPE)0x0100000D, buf);
    plog(o, "sink url ret=%d", (int)e);
}

/* Find input/output ports on the decoder, input ports on the sink. */
static int find_ports(pc_omx_t *o)
{
    OMX_PARAM_PORTDEFINITIONTYPE pd;
    o->in_port = o->out_port = (OMX_U32)-1;
    for (OMX_U32 i = 0; i < 3; i++) {
        set_ver(&pd);
        pd.nPortIndex = i;
        if (o->api->GetParameter(o->dec, OMX_IndexParamPortDefinition, &pd) !=
            OMX_ErrorNone)
            continue;
        if (pd.eDir == OMX_DirInput) o->in_port = i;
        else o->out_port = i;
    }
    if (o->in_port == (OMX_U32)-1 || o->out_port == (OMX_U32)-1) return -1;

    OMX_U32 ports[4];
    int n = 0;
    for (OMX_U32 i = 0; i < 4; i++) {
        set_ver(&pd);
        pd.nPortIndex = i;
        if (o->api->GetParameter(o->sink, OMX_IndexParamPortDefinition, &pd) !=
            OMX_ErrorNone)
            continue;
        if (pd.eDir == OMX_DirInput && n < 4) ports[n++] = i;
    }
    if (n < 2) return -1;
    o->sink_main = ports[0];
    o->sink_sub = ports[1];
    plog(o, "ports: dec in=%u out=%u sink main=%u sub=%u",
         (unsigned)o->in_port, (unsigned)o->out_port,
         (unsigned)o->sink_main, (unsigned)o->sink_sub);
    return 0;
}

static int set_port(pc_omx_t *o, OMX_HANDLETYPE h, OMX_U32 port, int w, int hgt,
                    OMX_COLOR_FORMATTYPE color, OMX_VIDEO_CODINGTYPE comp,
                    OMX_U32 nbuf, OMX_U32 minsize)
{
    OMX_PARAM_PORTDEFINITIONTYPE pd;
    set_ver(&pd);
    pd.nPortIndex = port;
    if (o->api->GetParameter(h, OMX_IndexParamPortDefinition, &pd) !=
        OMX_ErrorNone)
        return -1;
    pd.format.video.nFrameWidth = (OMX_U32)w;
    pd.format.video.nFrameHeight = (OMX_U32)hgt;
    pd.format.video.nStride = (OMX_U32)w;
    pd.format.video.nSliceHeight = (OMX_U32)hgt;
    pd.format.video.eColorFormat = color;
    pd.format.video.eCompressionFormat = comp;
    pd.format.video.xFramerate = 60 << 16;
    pd.nBufferCountActual = nbuf;
    if (pd.nBufferSize < minsize) pd.nBufferSize = minsize;
    OMX_ERRORTYPE e = o->api->SetParameter(h, OMX_IndexParamPortDefinition, &pd);
    plog(o, "port %u set=%d", (unsigned)port, (int)e);
    return e == OMX_ErrorNone ? 0 : -1;
}

static int alloc_in(pc_omx_t *o, OMX_U32 nbuf, OMX_U32 size)
{
    o->n_in = 0;
    for (OMX_U32 i = 0; i < nbuf && o->n_in < PC_OMX_IN_BUF; i++) {
        OMX_BUFFERHEADERTYPE *b = NULL;
        OMX_ERRORTYPE e = o->api->AllocateBuffer(o->dec, &b, o->in_port, NULL,
                                                 size);
        if (e != OMX_ErrorNone) {
            plog(o, "dec in alloc %u err=%d", (unsigned)i, (int)e);
            break;
        }
        o->in[o->n_in++] = b;
    }
    o->in_size = (long)size;
    return o->n_in > 0 ? 0 : -1;
}

static int alloc_sub(pc_omx_t *o, OMX_U32 nbuf, OMX_U32 size)
{
    o->n_sub = 0;
    for (OMX_U32 i = 0; i < nbuf && o->n_sub < PC_OMX_SUB_BUF; i++) {
        OMX_BUFFERHEADERTYPE *b = NULL;
        OMX_ERRORTYPE e = o->api->AllocateBuffer(o->sink, &b, o->sink_sub,
                                                 NULL, size);
        if (e != OMX_ErrorNone) {
            plog(o, "sink sub alloc %u err=%d", (unsigned)i, (int)e);
            break;
        }
        o->sub[o->n_sub] = b;
        o->sub_busy[o->n_sub] = 0;
        o->n_sub++;
    }
    return o->n_sub > 0 ? 0 : -1;
}

/* Black NV12 frame into a free sub buffer, then hand it to the sink. */
static void feed_sub(pc_omx_t *o)
{
    if (o->n_sub <= 0) return;
    for (int k = 0; k < o->n_sub; k++) {
        int i = (o->sub_i + k) % o->n_sub;
        if (o->sub_busy[i]) continue;
        OMX_BUFFERHEADERTYPE *b = o->sub[i];
        long ysz = (long)o->sub_w * o->sub_h;
        memset(b->pBuffer, 16, (size_t)ysz);
        memset(b->pBuffer + ysz, 128, (size_t)(ysz / 2));
        b->nFilledLen = (OMX_U32)(ysz * 3 / 2);
        b->nOffset = 0;
        b->nFlags = OMX_BUFFERFLAG_ENDOFFRAME;
        b->nTimeStamp = o->ts;
        o->sub_busy[i] = 1;
        o->sub_i = (i + 1) % o->n_sub;
        o->api->EmptyThisBuffer(o->sink, b);
        return;
    }
}

/* ------------------------------------------------------------- lifecycle */

static OMX_ERRORTYPE warm_event(OMX_HANDLETYPE h, OMX_PTR a, OMX_EVENTTYPE e,
                                OMX_U32 d1, OMX_U32 d2, OMX_PTR ed)
{
    (void)h; (void)a; (void)e; (void)d1; (void)d2; (void)ed;
    return OMX_ErrorNone;
}
static OMX_ERRORTYPE warm_empty(OMX_HANDLETYPE h, OMX_PTR a,
                                OMX_BUFFERHEADERTYPE *b)
{
    (void)h; (void)a; (void)b;
    return OMX_ErrorNone;
}
static OMX_ERRORTYPE warm_fill(OMX_HANDLETYPE h, OMX_PTR a,
                               OMX_BUFFERHEADERTYPE *b)
{
    (void)h; (void)a; (void)b;
    return OMX_ErrorNone;
}
static OMX_CALLBACKTYPE g_warm_cbs = { warm_event, warm_empty, warm_fill };
static int g_omx_inited;

int pc_omx_warmup(const pc_omx_api_t *api, pc_omx_log_fn log, void *ud)
{
    OMX_ERRORTYPE e = OMX_ErrorNone;
    if (!g_omx_inited) {
        e = api->Init();
        if (e != OMX_ErrorNone) return -1;
        g_omx_inited = 1;
    }
    OMX_HANDLETYPE h = NULL;
    e = api->GetHandle(&h,
                       (OMX_STRING)"OMX.dji.iv_renderer.yuv.extra_blending",
                       ud, &g_warm_cbs);
    if (log) {
        char b[96];
        snprintf(b, sizeof b, "warmup sink handle=%d", (int)e);
        log(ud, b);
    }
    if (e == OMX_ErrorNone && h) api->FreeHandle(h);
    return e == OMX_ErrorNone ? 0 : -1;
}

pc_omx_t *pc_omx_open(const pc_omx_api_t *api, pc_omx_log_fn log, void *ud)
{
    pc_omx_t *o = calloc(1, sizeof *o);
    if (!o) return NULL;
    o->api = api;
    o->log = log;
    o->ud = ud;
    o->in_port = o->out_port = (OMX_U32)-1;
    o->sink_main = o->sink_sub = (OMX_U32)-1;

    OMX_ERRORTYPE e;
    if (!g_omx_inited) {
        e = api->Init();
        if (e != OMX_ErrorNone) {
            plog(o, "OMX_Init=%d", (int)e);
            free(o);
            return NULL;
        }
        g_omx_inited = 1;
    }

    e = api->GetHandle(&o->dec, (OMX_STRING)"OMX.dji.video_decoder.avc.vc8000d",
                       o, &g_cbs);
    plog(o, "decoder=%d", (int)e);
    if (e != OMX_ErrorNone || !o->dec) {
        e = api->GetHandle(&o->dec,
                           (OMX_STRING)"OMX.dji.video_decoder.avc.ffmpeg", o,
                           &g_cbs);
        plog(o, "decoder fallback=%d", (int)e);
    }
    /* N3 live finding: the vc8000d hardware decoder never completes
     * Loaded->Idle in any supplier/order configuration, while the sink does.
     * ODJI_PC_OMX_DECODER=ffmpeg skips it and uses the software decoder. */
    {
        const char *dec_sel = getenv("ODJI_PC_OMX_DECODER");
        if (dec_sel && dec_sel[0] == 'f') {
            api->FreeHandle(o->dec);
            o->dec = NULL;
            e = api->GetHandle(&o->dec,
                               (OMX_STRING)"OMX.dji.video_decoder.avc.ffmpeg",
                               o, &g_cbs);
            plog(o, "decoder forced ffmpeg=%d", (int)e);
        }
    }
    if (e != OMX_ErrorNone || !o->dec) goto fail;

    e = api->GetHandle(&o->sink,
                       (OMX_STRING)"OMX.dji.iv_renderer.yuv.extra_blending", o,
                       &g_cbs);
    plog(o, "sink extra_blending=%d", (int)e);
    if (e != OMX_ErrorNone || !o->sink) {
        e = api->GetHandle(&o->sink,
                           (OMX_STRING)"OMX.dji.iv_renderer.yuv.liveview", o,
                           &g_cbs);
        plog(o, "sink liveview=%d", (int)e);
    }
    if (e != OMX_ErrorNone || !o->sink) goto fail;

    sink_set_url(o);
    if (find_ports(o) != 0) goto fail;

    /* sink main 1920x1080 NV12, sub 640x360 NV12, 7 buffers each */
    if (set_port(o, o->sink, o->sink_main, PC_OMX_W, PC_OMX_H,
                 OMX_COLOR_FormatYUV420SemiPlanar, OMX_VIDEO_CodingUnused,
                 PC_OMX_MAIN_BUF, 0) != 0)
        goto fail;
    if (set_port(o, o->sink, o->sink_sub, 640, 360,
                 OMX_COLOR_FormatYUV420SemiPlanar, OMX_VIDEO_CodingUnused,
                 PC_OMX_SUB_BUF, 0) != 0)
        goto fail;

    /* decoder input AVC 1920x1080 (16 buffers), output NV12 7 buffers */
    if (set_port(o, o->dec, o->in_port, PC_OMX_W, PC_OMX_H,
                 OMX_COLOR_FormatUnused, OMX_VIDEO_CodingAVC, PC_OMX_IN_BUF,
                 PC_OMX_MAX_AU) != 0)
        goto fail;
    if (set_port(o, o->dec, o->out_port, PC_OMX_W, PC_OMX_H,
                 OMX_COLOR_FormatYUV420SemiPlanar, OMX_VIDEO_CodingUnused,
                 PC_OMX_MAIN_BUF, 0) != 0)
        goto fail;

    /* Re-read the component-chosen sizes/strides. */
    OMX_PARAM_PORTDEFINITIONTYPE pd;
    set_ver(&pd);
    pd.nPortIndex = o->in_port;
    api->GetParameter(o->dec, OMX_IndexParamPortDefinition, &pd);
    OMX_U32 in_size = pd.nBufferSize;
    OMX_U32 in_n = pd.nBufferCountActual ? pd.nBufferCountActual : PC_OMX_IN_BUF;
    if (in_n > PC_OMX_IN_BUF) in_n = PC_OMX_IN_BUF;
    if (in_n < 4) in_n = 4;

    set_ver(&pd);
    pd.nPortIndex = o->sink_sub;
    api->GetParameter(o->sink, OMX_IndexParamPortDefinition, &pd);
    OMX_U32 sub_size = pd.nBufferSize;
    o->sub_w = pd.format.video.nFrameWidth ? pd.format.video.nFrameWidth : 640;
    o->sub_h = pd.format.video.nFrameHeight ? pd.format.video.nFrameHeight : 360;
    OMX_U32 sub_n = pd.nBufferCountActual ? pd.nBufferCountActual : PC_OMX_SUB_BUF;
    if (sub_n > PC_OMX_SUB_BUF) sub_n = PC_OMX_SUB_BUF;
    if (sub_n < 1) sub_n = 1;

    set_ver(&pd);
    pd.nPortIndex = o->sink_main;
    api->GetParameter(o->sink, OMX_IndexParamPortDefinition, &pd);
    plog(o, "sink main size=%u stride=%u", (unsigned)pd.nBufferSize,
         (unsigned)pd.format.video.nStride);

    /* E420Z's actual order: allocate the decoder-input and sink-sub buffers
     * BEFORE SetupTunnel/Idle; the tunnel owns the decoder output / sink main
     * buffers. Then decoder Idle -> sink Idle -> decoder Exec -> sink Exec. */
    if (alloc_in(o, in_n, in_size) != 0) goto fail;
    if (alloc_sub(o, sub_n, sub_size) != 0) goto fail;

    e = api->SetupTunnel(o->dec, o->out_port, o->sink, o->sink_main);
    plog(o, "tunnel=%d", (int)e);
    if (e != OMX_ErrorNone) goto fail;
    o->tunnel = 1;

    /* Some IL cores require an explicit buffer-supplier role on the tunnel
     * before Idle, else the non-supplier side allocates nothing and the state
     * transition never completes. Selectable for on-device testing:
     *   ODJI_PC_OMX_SUPPLIER=o  dec out port supplies  (OMX_BufferSupplyOutput)
     *   ODJI_PC_OMX_SUPPLIER=i  sink main supplies     (OMX_BufferSupplyInput)
     *   unset                   E420Z behaviour (no explicit role) */
    {
        const char *sup = getenv("ODJI_PC_OMX_SUPPLIER");
        if (sup && (sup[0] == 'o' || sup[0] == 'O' || sup[0] == 'i' || sup[0] == 'I')) {
            OMX_PARAM_BUFFERSUPPLIERTYPE bs;
            memset(&bs, 0, sizeof bs);
            bs.nSize = sizeof bs;
            bs.nVersion.s.nVersionMajor = 1;
            if (sup[0] == 'o' || sup[0] == 'O') {
                bs.nPortIndex = o->out_port;
                bs.eBufferSupplier = OMX_BufferSupplyOutput;
                e = api->SetParameter(o->dec, OMX_IndexParamCompBufferSupplier, &bs);
                plog(o, "supplier dec-out=%d (%d)", (int)e, (int)bs.eBufferSupplier);
            } else {
                bs.nPortIndex = o->sink_main;
                bs.eBufferSupplier = OMX_BufferSupplyInput;
                e = api->SetParameter(o->sink, OMX_IndexParamCompBufferSupplier, &bs);
                plog(o, "supplier sink-main=%d (%d)", (int)e, (int)bs.eBufferSupplier);
            }
        }
    }

    {
        int idle_ms = 5000;
        const char *ms = getenv("ODJI_PC_OMX_IDLE_MS");
        if (ms) idle_ms = atoi(ms);
        if (idle_ms < 1000) idle_ms = 1000;
        /* ODJI_PC_OMX_IDLE_ORDER=sink: sink Idle before dec Idle — some cores
         * only complete the tunnelled transition once the partner allocated. */
        const char *ord = getenv("ODJI_PC_OMX_IDLE_ORDER");
        int sink_first = ord && (ord[0] == 's' || ord[0] == 'S');
        if (sink_first) {
            if (wait_state(o, o->sink, 1, OMX_StateIdle, idle_ms) != 0) goto fail;
            if (wait_state(o, o->dec, 0, OMX_StateIdle, idle_ms) != 0) goto fail;
        } else {
            if (wait_state(o, o->dec, 0, OMX_StateIdle, idle_ms) != 0) goto fail;
            if (wait_state(o, o->sink, 1, OMX_StateIdle, idle_ms) != 0) goto fail;
        }
        if (wait_state(o, o->dec, 0, OMX_StateExecuting, idle_ms) != 0) goto fail;
        if (wait_state(o, o->sink, 1, OMX_StateExecuting, idle_ms) != 0) goto fail;
    }

    o->ready = 1;
    for (int i = 0; i < o->n_sub; i++) feed_sub(o);
    plog(o, "ready: in=%d sub=%d", o->n_in, o->n_sub);
    return o;

fail:
    plog(o, "open failed");
    pc_omx_close(o);
    return NULL;
}

int pc_omx_ready(const pc_omx_t *o)
{
    return o && o->ready;
}

static int wait_in(pc_omx_t *o)
{
    for (int i = 0; i < 50; i++) {
        if ((long)(o->sent - o->empty_calls) < (long)o->n_in) return 0;
        usleep(2 * 1000);
    }
    return -1;
}

int pc_omx_feed(pc_omx_t *o, const uint8_t *au, size_t len)
{
    if (!o || !o->ready || len == 0 || len > (size_t)o->in_size) return -1;

    if (!o->cfg_done) {
        uint8_t cfg[4096];
        size_t cl = pc_omx_config_from_au(au, len, cfg, sizeof cfg);
        if (cl > 0 && wait_in(o) == 0) {
            OMX_BUFFERHEADERTYPE *b = o->in[o->in_i % o->n_in];
            memcpy(b->pBuffer, cfg, cl);
            b->nFilledLen = (OMX_U32)cl;
            b->nOffset = 0;
            b->nFlags = OMX_BUFFERFLAG_CODECCONFIG;
            b->nTimeStamp = o->ts;
            o->api->EmptyThisBuffer(o->dec, b);
            o->in_i++;
            o->sent++;
            o->cfg_done = 1;
        }
    }

    if (wait_in(o) != 0) return -1;
    OMX_BUFFERHEADERTYPE *b = o->in[o->in_i % o->n_in];
    memcpy(b->pBuffer, au, len);
    b->nFilledLen = (OMX_U32)len;
    b->nOffset = 0;
    b->nFlags = OMX_BUFFERFLAG_ENDOFFRAME;
    b->nTimeStamp = o->ts;
    o->ts += 16666;
    o->api->EmptyThisBuffer(o->dec, b);
    o->in_i++;
    o->sent++;
    o->frames++;
    if ((o->frames % 300) == 0)
        plog(o, "frames=%lu sent=%lu empty=%lu", o->frames, o->sent,
             o->empty_calls);
    feed_sub(o);
    return 0;
}

void pc_omx_close(pc_omx_t *o)
{
    if (!o) return;
    o->ready = 0;
    if (o->dec) wait_state(o, o->dec, 0, OMX_StateIdle, 1000);
    if (o->sink) wait_state(o, o->sink, 1, OMX_StateIdle, 1000);
    for (int i = 0; i < o->n_in; i++)
        if (o->in[i]) o->api->FreeBuffer(o->dec, o->in_port, o->in[i]);
    for (int i = 0; i < o->n_sub; i++)
        if (o->sub[i]) o->api->FreeBuffer(o->sink, o->sink_sub, o->sub[i]);
    if (o->sink) o->api->FreeHandle(o->sink);
    if (o->dec) o->api->FreeHandle(o->dec);
    if (g_omx_inited) {
        o->api->Deinit();
        g_omx_inited = 0;
    }
    free(o);
}

/* ------------------------------------------------------- config extraction */

size_t pc_omx_config_from_au(const uint8_t *au, size_t len, uint8_t *out,
                             size_t cap)
{
    size_t starts[64];
    int ns = 0;
    for (size_t i = 0; i + 3 <= len && ns < 64; i++) {
        if (au[i] == 0 && au[i + 1] == 0 && au[i + 2] == 1) {
            starts[ns++] = i;
            i += 2;
        } else if (i + 4 <= len && au[i] == 0 && au[i + 1] == 0 &&
                   au[i + 2] == 0 && au[i + 3] == 1) {
            starts[ns++] = i;
            i += 3;
        }
    }
    size_t out_len = 0;
    for (int k = 0; k < ns; k++) {
        size_t s = starts[k];
        size_t e = (k + 1 < ns) ? starts[k + 1] : len;
        size_t sc = (au[s + 2] == 1) ? 3 : 4;
        if (s + sc >= e) continue;
        int type = au[s + sc] & 0x1f;
        if (type != 7 && type != 8) continue;
        size_t n = e - s;
        if (out_len + n > cap) break;
        memcpy(out + out_len, au + s, n);
        out_len += n;
    }
    return out_len;
}

/* ------------------------------------------------------------ device load */

#ifndef ODJI_OMX_TEST
#include <dlfcn.h>

/* The vendor core exports only Init/Deinit/GetHandle/FreeHandle/SetupTunnel.
 * The per-component operations are the standard OMX_Core.h macros, which
 * dispatch through OMX_COMPONENTTYPE on the handle. */
const char *pc_omx_api_error = "ok";

static OMX_ERRORTYPE w_setparam(OMX_HANDLETYPE h, OMX_INDEXTYPE n, OMX_PTR p)
{
    return OMX_SetParameter(h, n, p);
}
static OMX_ERRORTYPE w_getparam(OMX_HANDLETYPE h, OMX_INDEXTYPE n, OMX_PTR p)
{
    return OMX_GetParameter(h, n, p);
}
static OMX_ERRORTYPE w_sendcmd(OMX_HANDLETYPE h, OMX_COMMANDTYPE c, OMX_U32 i,
                               OMX_PTR p)
{
    return OMX_SendCommand(h, c, i, p);
}
static OMX_ERRORTYPE w_getstate(OMX_HANDLETYPE h, OMX_STATETYPE *s)
{
    return OMX_GetState(h, s);
}
static OMX_ERRORTYPE w_alloc(OMX_HANDLETYPE h, OMX_BUFFERHEADERTYPE **b,
                             OMX_U32 port, OMX_PTR app, OMX_U32 size)
{
    return OMX_AllocateBuffer(h, b, port, app, size);
}
static OMX_ERRORTYPE w_free(OMX_HANDLETYPE h, OMX_U32 port,
                            OMX_BUFFERHEADERTYPE *b)
{
    return OMX_FreeBuffer(h, port, b);
}
static OMX_ERRORTYPE w_empty(OMX_HANDLETYPE h, OMX_BUFFERHEADERTYPE *b)
{
    return OMX_EmptyThisBuffer(h, b);
}
static OMX_ERRORTYPE w_fill(OMX_HANDLETYPE h, OMX_BUFFERHEADERTYPE *b)
{
    return OMX_FillThisBuffer(h, b);
}

int pc_omx_api_load(pc_omx_api_t *api)
{
    memset(api, 0, sizeof *api);
    void *h = dlopen("libOmxCore.so", RTLD_NOW);
    if (!h) h = dlopen("/system/lib64/libOmxCore.so", RTLD_NOW);
    if (!h) {
        pc_omx_api_error = "dlopen libOmxCore.so";
        return -1;
    }
#define L(f, n)                                      \
    do {                                             \
        *(void **)(&api->f) = dlsym(h, n);           \
        if (!api->f) {                               \
            pc_omx_api_error = n;                    \
            return -1;                               \
        }                                            \
    } while (0)
    L(Init, "OMX_Init");
    L(Deinit, "OMX_Deinit");
    L(GetHandle, "OMX_GetHandle");
    L(FreeHandle, "OMX_FreeHandle");
    L(SetupTunnel, "OMX_SetupTunnel");
#undef L
    api->SetParameter = w_setparam;
    api->GetParameter = w_getparam;
    api->SendCommand = w_sendcmd;
    api->GetState = w_getstate;
    api->AllocateBuffer = w_alloc;
    api->FreeBuffer = w_free;
    api->EmptyThisBuffer = w_empty;
    api->FillThisBuffer = w_fill;
    pc_omx_api_error = "ok";
    return 0;
}
#endif /* !ODJI_OMX_TEST */
