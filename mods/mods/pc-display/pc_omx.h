/*
 * pc_omx — OMX vc8000d -> extra_blending receive path (original MIT code).
 *
 * The sequence and component/port facts are documented in E420Z
 * docs/PC-TO-GOGGLES.md (MIT docs; the reference mod is AGPL and is not
 * copied). This file is our own implementation of that documented pipeline:
 *
 *   OMX.dji.video_decoder.avc.vc8000d  (in 0: AVC, out 1: NV12)
 *        -- OMX_SetupTunnel(dec, 1, sink, 0) -->
 *   OMX.dji.iv_renderer.yuv.extra_blending (main 0: 1920x1080 NV12)
 *
 * The decoder output and the sink main port are owned by the tunnel; we only
 * allocate the decoder input buffers and the sink sub-port buffers, and we do
 * so BEFORE SetupTunnel/Idle (E420Z's order; after Idle both can time out).
 */
#ifndef PC_OMX_H_INCLUDED
#define PC_OMX_H_INCLUDED

#include <stdint.h>
#include <stddef.h>

#include "OMX_Types.h"
#include "OMX_Core.h"
#include "OMX_Component.h"
#include "OMX_Video.h"
#include "OMX_Index.h"

#define PC_OMX_W 1920
#define PC_OMX_H 1080
#define PC_OMX_STRIDE 2048
#define PC_OMX_MAIN_BUF 7
#define PC_OMX_SUB_BUF 7
#define PC_OMX_IN_BUF 16
#define PC_OMX_MAX_AU (1024 * 1024)

/* The OMX core functions we use. Filled from libOmxCore.so on device, or
 * supplied by the fake core in the host test. */
typedef struct {
    OMX_ERRORTYPE (*Init)(void);
    OMX_ERRORTYPE (*Deinit)(void);
    OMX_ERRORTYPE (*GetHandle)(OMX_HANDLETYPE *, OMX_STRING, OMX_PTR,
                               OMX_CALLBACKTYPE *);
    OMX_ERRORTYPE (*FreeHandle)(OMX_HANDLETYPE);
    OMX_ERRORTYPE (*SetupTunnel)(OMX_HANDLETYPE, OMX_U32, OMX_HANDLETYPE,
                                 OMX_U32);
    OMX_ERRORTYPE (*SetParameter)(OMX_HANDLETYPE, OMX_INDEXTYPE, OMX_PTR);
    OMX_ERRORTYPE (*GetParameter)(OMX_HANDLETYPE, OMX_INDEXTYPE, OMX_PTR);
    OMX_ERRORTYPE (*SendCommand)(OMX_HANDLETYPE, OMX_COMMANDTYPE, OMX_U32,
                                 OMX_PTR);
    OMX_ERRORTYPE (*AllocateBuffer)(OMX_HANDLETYPE, OMX_BUFFERHEADERTYPE **,
                                    OMX_U32, OMX_PTR, OMX_U32);
    OMX_ERRORTYPE (*FreeBuffer)(OMX_HANDLETYPE, OMX_U32,
                                OMX_BUFFERHEADERTYPE *);
    OMX_ERRORTYPE (*EmptyThisBuffer)(OMX_HANDLETYPE, OMX_BUFFERHEADERTYPE *);
    OMX_ERRORTYPE (*FillThisBuffer)(OMX_HANDLETYPE, OMX_BUFFERHEADERTYPE *);
    OMX_ERRORTYPE (*GetState)(OMX_HANDLETYPE, OMX_STATETYPE *);
} pc_omx_api_t;

typedef struct pc_omx pc_omx_t;
typedef void (*pc_omx_log_fn)(void *ud, const char *msg);

/* Load the API from libOmxCore.so (device only; not compiled for the test). */
int pc_omx_api_load(pc_omx_api_t *api);
extern const char *pc_omx_api_error;

/* Open decoder + sink, tunnel them and reach Executing. NULL on failure. */
pc_omx_t *pc_omx_open(const pc_omx_api_t *api, pc_omx_log_fn log, void *ud);

/* Load the core and instantiate/free the sink once, so a later fork child does
 * not have to dlopen the component (linker lock after fork can deadlock). */
int pc_omx_warmup(const pc_omx_api_t *api, pc_omx_log_fn log, void *ud);

/* Feed one Annex-B access unit. Returns 0 on success. */
int pc_omx_feed(pc_omx_t *o, const uint8_t *au, size_t len);

int pc_omx_ready(const pc_omx_t *o);
void pc_omx_close(pc_omx_t *o);

/* Copy the SPS/PPS NALs of an Annex-B AU into out (with start codes).
 * Returns the copied length, or 0 when the AU has neither. */
size_t pc_omx_config_from_au(const uint8_t *au, size_t len, uint8_t *out,
                             size_t cap);

#endif /* PC_OMX_H_INCLUDED */
