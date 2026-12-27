// Video pipeline: access units -> esp_h264 software decoder (dual task) -> crop the 640x480 UI
// area out of the 800x480 frame -> 2:1 downscale + BT.601 YUV->RGB565 -> display task (DMA).
// A frame is scaled in the background on core 0 while the next one decodes.
//
// Flow control: the phone may have CONFIG_AAM_MAX_UNACKED frames in flight. A frame is acked
// when the decoder takes it, so the next one crosses the WiFi while this one decodes and the
// phone paces itself to our decode speed.
#include <string.h>
#include <stdio.h>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_attr.h"
#include "esp_h264_dec_sw.h"
#include "esp_h264_dec_param.h"
#include "app.h"

static const char *TAG = "video";

#define AU_SLOTS 4
#define AU_CAP (512 * 1024)

typedef struct {
    uint8_t *data;
    int len;
    bool from_phone;
    bool idr;        // keyframe
    bool ref;        // later frames may refer to this picture (nal_ref_idc != 0)
    bool new_seq;    // keyframe or new parameter sets: the decoder may reallocate its pictures
} au_slot;

static au_slot s_slots[AU_SLOTS];
static QueueHandle_t s_free_q, s_ready_q;
static volatile bool s_need_idr = true;     // decoder waits for an IDR before it accepts P-frames
static volatile bool s_reset_req;
static uint8_t s_codec_cfg[1024];
static volatile int s_codec_cfg_len;
static volatile bool s_codec_cfg_new;
static portMUX_TYPE s_cfg_lock = portMUX_INITIALIZER_UNLOCKED;

// stats (read by app_main)
uint32_t g_vid_frames, g_vid_dropped, g_vid_decode_us, g_vid_scale_us, g_vid_wait_us, g_vid_idle_us, g_vid_errors;  // stats only

// What an access unit holds, read from its NAL headers up to and including the first slice.
struct au_info { bool idr, ref, params; };

static au_info scan_au(const uint8_t *p, int n) {
    au_info a = {};
    for (int i = 0; i + 4 < n; i++) {
        if (p[i] == 0 && p[i + 1] == 0 && (p[i + 2] == 1 || (p[i + 2] == 0 && p[i + 3] == 1))) {
            int k = p[i + 2] == 1 ? i + 3 : i + 4;
            int type = p[k] & 0x1f;
            if (type == 7 || type == 8) a.params = true;  // SPS, PPS
            if (type == 5 || type == 1) {                 // first slice: IDR, or P/B
                a.idr = type == 5;
                a.ref = (p[k] & 0x60) != 0;
                return a;
            }
            i = k;
        }
    }
    return a;
}

static bool is_annexb(const uint8_t *p, int n) {
    return n >= 4 && p[0] == 0 && p[1] == 0 && (p[2] == 1 || (p[2] == 0 && p[3] == 1));
}

// AVCC (4-byte big-endian lengths) to Annex-B in place. Android Auto already sends Annex-B;
// this only runs if a phone ever does not.
static void avcc_to_annexb(uint8_t *p, int n) {
    int i = 0;
    while (i + 4 <= n) {
        uint32_t len = ((uint32_t)p[i] << 24) | (p[i + 1] << 16) | (p[i + 2] << 8) | p[i + 3];
        p[i] = 0; p[i + 1] = 0; p[i + 2] = 0; p[i + 3] = 1;
        if (len == 0 || i + 4 + (int)len > n) break;
        i += 4 + len;
    }
}

bool video_push_au(const uint8_t *data, int len, bool from_phone) {
    if (from_phone && g_app.demo) app_toggle_demo("phone video arrived");
    if (!from_phone && !g_app.demo) return true;
    if (len <= 0 || len > AU_CAP) { g_vid_dropped++; return false; }
    au_info au = scan_au(data, len);
    if (s_need_idr && !au.idr) {
        // Waiting for a keyframe: a P-frame now would decode to garbage.
        g_vid_dropped++;
        if (from_phone) aap_request_keyframe();
        return false;
    }
    int idx;
    // Phones can send past the window we announce (Open Headunit saw it too). Waiting a little
    // pushes back through TCP instead of dropping a P-frame and forcing a keyframe cycle.
    if (xQueueReceive(s_free_q, &idx, from_phone ? pdMS_TO_TICKS(1500) : portMAX_DELAY) != pdTRUE) {
        // The phone sent more than the window allows: drop and resync on the next IDR.
        g_vid_dropped++;
        s_need_idr = true;
        ESP_LOGW(TAG, "decoder queue full, frame dropped; waiting for a keyframe");
        aap_request_keyframe();
        return false;
    }
    au_slot *s = &s_slots[idx];
    memcpy(s->data, data, len);
    if (!is_annexb(s->data, len)) avcc_to_annexb(s->data, len);
    s->len = len;
    s->from_phone = from_phone;
    s->idr = au.idr;
    s->ref = au.ref;
    s->new_seq = au.idr || au.params;
    if (au.idr) s_need_idr = false;
    xQueueSend(s_ready_q, &idx, portMAX_DELAY);
    return true;
}

void video_set_codec_config(const uint8_t *data, int len) {
    if (len > (int)sizeof s_codec_cfg) return;
    portENTER_CRITICAL(&s_cfg_lock);
    memcpy(s_codec_cfg, data, len);
    s_codec_cfg_len = len;
    s_codec_cfg_new = true;
    portEXIT_CRITICAL(&s_cfg_lock);
}

void video_reset(void) {
    s_reset_req = true;
    s_need_idr = true;
}

// ---- scaler ---------------------------------------------------------------------------------
// YUV -> RGB565 with table look-ups. In units of luma, chroma only moves each channel up or down
// (e.g. R = 1.164 * (Y - 16 + 1.372 * (V - 128))), so a channel is one look-up at Y + offset, with the
// clamping and the bit position in RGB565 already in the table. Half the instructions per pixel of
// doing the sums; a channel can differ from them by one RGB565 step.
#define OFS_MAX 224                     // no offset is larger (the largest is U -> B: 222)
#define CHAN_LEN (256 + 2 * OFS_MAX)
struct chroma_ofs { int16_t v_r, v_g, u_g, u_b; };   // where Y = 0 lies in s_rgb for this U or V
static uint16_t s_rgb[3 * CHAN_LEN];    // R, G, B: that channel's bits of a byte-swapped RGB565 pixel
static chroma_ofs s_ofs[256];           // both tables in internal RAM, ~6 KB together

static void scale_init(void) {
    for (int i = 0; i < CHAN_LEN; i++) {
        int c = ((i - OFS_MAX - 16) * 298 + 128) >> 8;
        c = c < 0 ? 0 : c > 255 ? 255 : c;
        const uint16_t px[3] = { (uint16_t)((c & 0xF8) << 8), (uint16_t)((c & 0xFC) << 3), (uint16_t)(c >> 3) };
        for (int k = 0; k < 3; k++) s_rgb[k * CHAN_LEN + i] = (px[k] >> 8) | (px[k] << 8);
    }
    auto luma = [](int v) { return (v + (v < 0 ? -149 : 149)) / 298; };  // rounded v / 298
    for (int i = 0; i < 256; i++) {
        int d = i - 128;
        s_ofs[i].v_r = OFS_MAX + luma(409 * d);
        s_ofs[i].v_g = CHAN_LEN + OFS_MAX + luma(-208 * d);
        s_ofs[i].u_g = luma(-100 * d);
        s_ofs[i].u_b = 2 * CHAN_LEN + OFS_MAX + luma(516 * d);
    }
}

static inline __attribute__((always_inline)) uint16_t yuv_to_565_swapped(const uint16_t *rgb, const chroma_ofs *ofs, int y, int u, int v) {
    const uint16_t *t = rgb + y;
    const chroma_ofs *cu = ofs + u, *cv = ofs + v;
    return t[cv->v_r] | t[cv->v_g + cu->u_g] | t[cu->u_b];
}

// 640x480 crop at (cx, cy) -> 320x240 rows [oy0, oy1), averaging 2x2 luma; 4:2:0 chroma lines
// up 1:1 with output pixels.
// noinline: inlined into their caller, the scalers would run from flash after all.
static void IRAM_ATTR __attribute__((noinline)) scale_2to1(const uint8_t *yuv, int w, int h, int cx, int cy, uint16_t *out, int oy0, int oy1) {
    const uint8_t *Y = yuv, *U = yuv + w * h, *V = U + (w / 2) * (h / 2);
    const uint16_t *rgb = s_rgb;
    const chroma_ofs *ofs = s_ofs;
    for (int oy = oy0; oy < oy1; oy++) {
        const uint8_t *y0 = Y + (cy + 2 * oy) * w + cx, *y1 = y0 + w;
        const uint8_t *u = U + (cy / 2 + oy) * (w / 2) + cx / 2;
        const uint8_t *v = V + (cy / 2 + oy) * (w / 2) + cx / 2;
        uint16_t *o = out + oy * LCD_W;
        for (int i = 0; i < LCD_W; i++, y0 += 2, y1 += 2)
            o[i] = yuv_to_565_swapped(rgb, ofs, (y0[0] + y0[1] + y1[0] + y1[1] + 2) >> 2, u[i], v[i]);
    }
}

// 320x240 crop at (cx, cy), both even, -> 320x240 rows [oy0, oy1): 1:1, chroma shared by 2x2 pixels.
static void IRAM_ATTR __attribute__((noinline)) copy_1to1(const uint8_t *yuv, int w, int h, int cx, int cy, uint16_t *out, int oy0, int oy1) {
    const uint8_t *Y = yuv, *U = yuv + w * h, *V = U + (w / 2) * (h / 2);
    for (int oy = oy0; oy < oy1; oy++) {
        const uint8_t *y = Y + (cy + oy) * w + cx;
        const uint8_t *u = U + ((cy + oy) / 2) * (w / 2) + cx / 2;
        const uint8_t *v = V + ((cy + oy) / 2) * (w / 2) + cx / 2;
        uint16_t *o = out + oy * LCD_W;
        for (int i = 0; i < LCD_W / 2; i++, y += 2, o += 2) {
            const chroma_ofs *cu = s_ofs + u[i], *cv = s_ofs + v[i];
            const uint16_t *r = s_rgb + cv->v_r, *g = s_rgb + cv->v_g + cu->u_g, *b = s_rgb + cu->u_b;
            int ya = y[0], yb = y[1];
            o[0] = r[ya] | g[ya] | b[ya];
            o[1] = r[yb] | g[yb] | b[yb];
        }
    }
}

// Any other size: nearest neighbour from a centred 4:3 crop.
static void IRAM_ATTR __attribute__((noinline)) scale_any(const uint8_t *yuv, int w, int h, int cx, int cy, int cw, int ch, uint16_t *out, int oy0, int oy1) {
    const uint8_t *Y = yuv, *U = yuv + w * h, *V = U + (w / 2) * (h / 2);
    const uint16_t *rgb = s_rgb;
    const chroma_ofs *ofs = s_ofs;
    uint32_t sx = (cw << 16) / LCD_W, sy = (ch << 16) / LCD_H;
    for (int oy = oy0; oy < oy1; oy++) {
        int yy = cy + ((oy * sy) >> 16);
        const uint8_t *yr = Y + yy * w;
        const uint8_t *ur = U + (yy / 2) * (w / 2);
        const uint8_t *vr = V + (yy / 2) * (w / 2);
        uint16_t *o = out + oy * LCD_W;
        uint32_t fx = 0;
        for (int ox = 0; ox < LCD_W; ox++, fx += sx) {
            int xx = cx + (fx >> 16);
            o[ox] = yuv_to_565_swapped(rgb, ofs, yr[xx], ur[xx / 2], vr[xx / 2]);
        }
    }
}

// ---- background scaling -----------------------------------------------------------------------
// The decoder hands out its own picture buffer. While the next frame decodes, that picture is the
// one being referred to, so it stays untouched, and core 0 can scale it meanwhile (the decoder's
// second task leaves that core idle for much of the frame). It must be done before the frame after
// that, which may reuse the buffer. One job at a time, cut into bands of rows: if the next frame is
// ready first, the video task takes bands too, so both cores finish the job.
#define BAND_ROWS 16
static struct { const uint8_t *yuv; int w, h, cx, cy, cw, ch; uint16_t *out; int64_t t0; } s_job;
static std::atomic<int> s_next_row { LCD_H };   // first row nobody has taken yet
static std::atomic<int> s_rows_done;
static SemaphoreHandle_t s_job_go, s_job_done;
static bool s_job_open;                         // started and not yet waited for (video task only)

// Scales bands until none is left. Whoever completes the last one hands the frame to the display.
static void job_work(void) {
    int r;
    while ((r = s_next_row.fetch_add(BAND_ROWS)) < LCD_H) {
        int end = r + BAND_ROWS < LCD_H ? r + BAND_ROWS : LCD_H;
        const auto &j = s_job;
        if (j.cw == 640 && j.ch == 480) scale_2to1(j.yuv, j.w, j.h, j.cx, j.cy, j.out, r, end);
        else if (j.cw == LCD_W && j.ch == LCD_H) copy_1to1(j.yuv, j.w, j.h, j.cx, j.cy, j.out, r, end);
        else scale_any(j.yuv, j.w, j.h, j.cx, j.cy, j.cw, j.ch, j.out, r, end);
        if (s_rows_done.fetch_add(end - r) + end - r == LCD_H) {
            g_vid_scale_us += esp_timer_get_time() - j.t0;
            display_submit_frame(j.out);
            xSemaphoreGive(s_job_done);  // from here on s_job may hold the next frame
        }
    }
}

// Returns once the decoder's picture is no longer being read, helping if there is work left.
static void job_finish(void) {
    if (!s_job_open) return;
    int64_t t0 = esp_timer_get_time();
    job_work();
    xSemaphoreTake(s_job_done, portMAX_DELAY);
    s_job_open = false;
    g_vid_wait_us += esp_timer_get_time() - t0;
}

static void scale_task(void *) {
    for (;;) {
        xSemaphoreTake(s_job_go, portMAX_DELAY);
        job_work();
        // Core 0 also runs the network and the decoder's second task. A short sleep per frame makes
        // sure the main loop (buttons) and the idle task (watchdog) get their turn too.
        vTaskDelay(1);
    }
}

// Starts scaling a decoded picture. Without `background` it is done on return.
static void show_frame(const uint8_t *yuv, int w, int h, bool background) {
    job_finish();
    s_job.yuv = yuv; s_job.w = w; s_job.h = h;
    if (w == 800 && h == 480 && VIDEO_MARGIN_H == 480 - LCD_H * VIEW_SCALE) {
        // the asked-for UI area, minus the rail if hidden
        s_job.cw = LCD_W * VIEW_SCALE; s_job.ch = LCD_H * VIEW_SCALE;
        s_job.cx = g_video_crop_x; s_job.cy = VIDEO_MARGIN_H / 2;
    } else {
        // anything else: a centred 4:3 crop
        int cw = w, ch = w * 3 / 4;
        if (ch > h) { ch = h; cw = h * 4 / 3; }
        s_job.cw = cw; s_job.ch = ch;
        s_job.cx = ((w - cw) / 2) & ~3; s_job.cy = ((h - ch) / 2) & ~1;
    }
    s_job.out = display_acquire_frame();
    s_job.t0 = esp_timer_get_time();
    s_rows_done = 0;
    s_next_row = 0;   // last: this opens the job to scale_task
    s_job_open = true;
    xSemaphoreGive(s_job_go);
    if (!background) job_finish();
}

// ---- decoder task ---------------------------------------------------------------------------
static esp_h264_dec_handle_t s_dec;
static esp_h264_dec_param_sw_handle_t s_dec_param;
static bool s_dec_fresh;   // no keyframe decoded since it was opened

static bool dec_open(void) {
    s_dec_fresh = true;
    h264_fast_reset();
    esp_h264_dec_cfg_sw_t cfg = {};
    cfg.pic_type = ESP_H264_RAW_FMT_I420;
    if (esp_h264_dec_sw_new(&cfg, &s_dec) != ESP_H264_ERR_OK) { ESP_LOGE(TAG, "decoder new failed"); return false; }
    if (esp_h264_dec_open(s_dec) != ESP_H264_ERR_OK) { ESP_LOGE(TAG, "decoder open failed"); return false; }
    esp_h264_dec_sw_get_param_hd(s_dec, &s_dec_param);
    return true;
}

static void dec_close(void) {
    if (!s_dec) return;
    job_finish();  // it reads the decoder's memory
    esp_h264_dec_close(s_dec);
    esp_h264_dec_del(s_dec);
    s_dec = NULL;
}

// Feeds a buffer through the decoder; shows any picture it completes. `ref`: that picture stays in
// use as a reference, so it can be scaled while the next one decodes. False on a decode error.
static bool decode(uint8_t *data, int len, bool show, bool ref) {
    esp_h264_dec_in_frame_t in = {};
    in.raw_data.buffer = data;
    in.raw_data.len = len;
    while (in.raw_data.len > 0) {
        esp_h264_dec_out_frame_t out = {};
        int64_t t0 = esp_timer_get_time();
        esp_h264_err_t err = esp_h264_dec_process(s_dec, &in, &out);
        g_vid_decode_us += esp_timer_get_time() - t0;
        if (err != ESP_H264_ERR_OK) { ESP_LOGW(TAG, "decode error %d", err); return false; }
        if (in.consume == 0) break;
        in.raw_data.buffer += in.consume;
        in.raw_data.len -= in.consume;
        if (out.out_size > 0 && show) {
            esp_h264_resolution_t res = {};
            esp_h264_dec_get_resolution(s_dec_param, &res);
            static int lw, lh;
            if (res.width != lw || res.height != lh) {
                lw = res.width; lh = res.height;
                ESP_LOGI(TAG, "stream %dx%d", lw, lh);
            }
            g_vid_frames++;
            show_frame(out.outbuf, res.width, res.height, ref);
        }
    }
    return true;
}

static void video_task(void *) {
    dec_open();
    FILE *dump = NULL;
    int64_t idle_from = 0;   // when the last frame was finished
    for (;;) {
        int idx;
        if (xQueueReceive(s_ready_q, &idx, pdMS_TO_TICKS(500)) != pdTRUE) {
            if (s_reset_req) { s_reset_req = false; dec_close(); dec_open(); }
            continue;
        }
        au_slot *s = &s_slots[idx];
        int64_t now = esp_timer_get_time();
        if (idle_from && now - idle_from < 500000) g_vid_idle_us += now - idle_from;  // longer: a still picture or a break
        if (s->from_phone) aap_queue_video_ack();  // pipelining: the next frame travels while this one decodes
        if (!s->from_phone && !g_app.demo) { xQueueSend(s_free_q, &idx, portMAX_DELAY); continue; }
        if (s_reset_req) { s_reset_req = false; dec_close(); dec_open(); s_codec_cfg_new = true; }

        // Frames queued before a reset or a decode error mean nothing to a new decoder: each one
        // would fail and open yet another decoder. (s_need_idr is set, so a keyframe is on its way.)
        if (s_dec_fresh && !s->idr) {
            g_vid_dropped++;
            xQueueSend(s_free_q, &idx, portMAX_DELAY);
            continue;
        }

        static uint8_t *cfg = (uint8_t *)heap_caps_malloc(1024, MALLOC_CAP_SPIRAM);
        int cfg_len = 0;
        portENTER_CRITICAL(&s_cfg_lock);
        if (s_codec_cfg_new && s->from_phone) { memcpy(cfg, s_codec_cfg, s_codec_cfg_len); cfg_len = s_codec_cfg_len; s_codec_cfg_new = false; }
        portEXIT_CRITICAL(&s_cfg_lock);
        if (cfg_len || s->new_seq) {
            job_finish();
            h264_fast_reset();
        }
        if (cfg_len) decode(cfg, cfg_len, false, false);

#if CONFIG_AAM_DUMP_H264
        if (s->from_phone && sd_ready()) {
            if (!dump) dump = fopen("/sdcard/dump.h264", "ab");
            if (dump) {
                if (cfg_len) fwrite(cfg, 1, cfg_len, dump);
                fwrite(s->data, 1, s->len, dump);
                static int n;
                if (++n % 30 == 0) fflush(dump);
            }
        }
#endif
        (void)dump;
        s_dec_fresh = false;
        if (!decode(s->data, s->len, true, s->ref)) {
            g_vid_errors++;
            dec_close();
            dec_open();
            s_need_idr = true;
            s_codec_cfg_new = true;
            if (s->from_phone) aap_request_keyframe();
        }
        idle_from = esp_timer_get_time();
        // No delay here: core 1 is the decode core and its idle task is not watched.
        xQueueSend(s_free_q, &idx, portMAX_DELAY);
    }
}

void video_start(void) {
    scale_init();
    s_free_q = xQueueCreate(AU_SLOTS, sizeof(int));
    s_ready_q = xQueueCreate(AU_SLOTS, sizeof(int));
    for (int i = 0; i < AU_SLOTS; i++) {
        s_slots[i].data = (uint8_t *)heap_caps_malloc(AU_CAP, MALLOC_CAP_SPIRAM);
        assert(s_slots[i].data);
        xQueueSend(s_free_q, &i, 0);
    }
    s_job_go = xSemaphoreCreateBinary();
    s_job_done = xSemaphoreCreateBinary();
    // Below the network, the decoder's second task and the demo feed: none of them should wait for it.
    xTaskCreatePinnedToCore(scale_task, "scale", 3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(video_task, "video", 8192, NULL, 5, NULL, 1);
}
