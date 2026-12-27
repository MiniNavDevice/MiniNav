// Video pipeline: access units -> esp_h264 software decoder (dual task) -> crop the 640x480 UI
// area out of the 800x480 frame -> 2:1 downscale + BT.601 YUV->RGB565 -> display task (DMA).
// A frame is scaled in the background on core 0 while the next one decodes.
//
// Flow control: the phone may have CONFIG_AAM_MAX_UNACKED frames in flight. A frame is acked
// when the decoder takes it, so the next one crosses the WiFi while this one decodes and the
// phone paces itself to our decode speed. Phones can send past that window though, and then the
// picture falls behind; see "catching up" below.
#include <string.h>
#include <stdio.h>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_attr.h"
#include "esp_h264_dec_sw.h"
#include "esp_h264_dec_param.h"
#include "app.h"

static const char *TAG = "video";

#define AU_CAP (512 * 1024)             // largest access unit taken
#define RING_CAP (2048 * 1024)          // bytes of waiting video: over 10 s of a moving map
#define RING_AUS 256                    // and how many access units that may be
#define DEMO_AHEAD 4                    // the demo clip is read no further ahead than this

typedef struct {
    uint32_t off;        // in s_ring: cfg_len bytes of new parameter sets, then the access unit
    int cfg_len, len;
    int64_t at;          // when it arrived, our clock
    int64_t stamp;       // the phone's timestamp for it, in the phone's clock and unit
    bool from_phone;
    bool idr;            // keyframe
    bool ref;            // later frames may refer to this picture (nal_ref_idc != 0)
    bool new_seq;        // keyframe or new parameter sets: the decoder may reallocate its pictures
    bool acked;
} au_slot;

// Access units wait in a ring buffer. They are numbered; s_tail is the one being decoded, s_head
// the next to arrive.
static uint8_t *s_ring;
static au_slot *s_aus;                      // number n is at [n % RING_AUS]
static uint32_t s_head, s_tail, s_wr;       // s_wr: end of the newest unit in s_ring
static uint32_t s_skip_to;                  // units before this one are skipped, not decoded
static volatile bool s_catching_up;         // asked for a keyframe to jump to; it has not been decoded yet
static volatile bool s_far_behind;          // no keyframe asked for, but one would be welcome
static portMUX_TYPE s_ring_lock = portMUX_INITIALIZER_UNLOCKED;   // guards all of the above
static SemaphoreHandle_t s_push_lock;       // the phone and the demo push from different tasks
static SemaphoreHandle_t s_avail, s_space;  // a unit arrived; a unit is done with
static volatile bool s_need_idr = true;     // decoder waits for an IDR before it accepts P-frames
static volatile bool s_reset_req;
static uint8_t s_codec_cfg[1024];           // network task only: goes out with the next access unit
static int s_codec_cfg_len;
static bool s_codec_cfg_new;

// stats (read by app_main)
uint32_t g_vid_frames, g_vid_dropped, g_vid_decode_us, g_vid_scale_us, g_vid_wait_us, g_vid_idle_us, g_vid_errors;  // stats only
uint32_t g_vid_lag_ms, g_vid_lag_n, g_vid_lag_max, g_vid_queue_max;    // how far behind the phone's frames are shown
uint32_t g_vid_undrawn, g_vid_quiet_us, g_vid_quiet_n, g_vid_jumps, g_vid_skipped;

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

// Where `need` bytes fit in the ring, -1 if they do not. Call with s_ring_lock held.
static int ring_find(int need) {
    if (s_head == s_tail) return 0;
    if (s_head - s_tail >= RING_AUS) return -1;
    int oldest = s_aus[s_tail % RING_AUS].off, w = s_wr;
    if (w > oldest) {
        if (need <= RING_CAP - w) return w;
        return need < oldest ? 0 : -1;
    }
    return need < oldest - w ? w : -1;
}

bool video_push_au(const uint8_t *data, int len, bool from_phone, int64_t stamp) {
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
    int64_t now = esp_timer_get_time(), give_up = now + 1500000;
    xSemaphoreTake(s_push_lock, portMAX_DELAY);
    int cfg_len = from_phone && s_codec_cfg_new ? s_codec_cfg_len : 0;
    int need = (cfg_len + len + 3) & ~3, off;
    for (;;) {
        portENTER_CRITICAL(&s_ring_lock);
        off = from_phone || s_head - s_tail < DEMO_AHEAD ? ring_find(need) : -1;
        portEXIT_CRITICAL(&s_ring_lock);
        if (off >= 0) break;
        xSemaphoreTake(s_space, pdMS_TO_TICKS(100));
        if (from_phone ? esp_timer_get_time() < give_up : g_app.demo) continue;
        xSemaphoreGive(s_push_lock);
        if (!from_phone) return true;
        // Seconds of video are waiting and the decoder does not get on: drop and resync on the next IDR.
        g_vid_dropped++;
        s_need_idr = true;
        ESP_LOGW(TAG, "decoder queue full, frame dropped; waiting for a keyframe");
        aap_request_keyframe();
        return false;
    }
    if (cfg_len) { memcpy(s_ring + off, s_codec_cfg, cfg_len); s_codec_cfg_new = false; }
    uint8_t *p = s_ring + off + cfg_len;
    memcpy(p, data, len);
    if (!is_annexb(p, len)) avcc_to_annexb(p, len);
    au_slot s = {};
    s.off = off;
    s.cfg_len = cfg_len;
    s.len = len;
    s.at = now;
    s.stamp = stamp;
    s.from_phone = from_phone;
    s.idr = au.idr;
    s.ref = au.ref;
    s.new_seq = au.idr || au.params;
    if (au.idr) s_need_idr = false;
    portENTER_CRITICAL(&s_ring_lock);
    if (from_phone && s_catching_up) s.acked = true;     // keep them coming, the keyframe is behind them
    if (from_phone && s.idr && (s_catching_up || s_far_behind)) s_skip_to = s_head;   // nothing before it matters any more
    s_aus[s_head % RING_AUS] = s;
    s_wr = off + need;
    s_head++;
    portEXIT_CRITICAL(&s_ring_lock);
    xSemaphoreGive(s_avail);
    xSemaphoreGive(s_push_lock);
    if (s.acked) aap_queue_video_ack();
    return true;
}

// Waits up to 500 ms for the oldest access unit. It stays in the ring until au_done.
static bool au_take(au_slot *s, bool *skip) {
    for (;;) {
        portENTER_CRITICAL(&s_ring_lock);
        uint32_t waiting = s_head - s_tail;
        if (waiting) *s = s_aus[s_tail % RING_AUS];
        *skip = (int32_t)(s_skip_to - s_tail) > 0;
        portEXIT_CRITICAL(&s_ring_lock);
        if (waiting) {
            if (s->from_phone && waiting > g_vid_queue_max) g_vid_queue_max = waiting;
            return true;
        }
        if (xSemaphoreTake(s_avail, pdMS_TO_TICKS(500)) != pdTRUE) return false;
    }
}

static void au_done(void) {
    portENTER_CRITICAL(&s_ring_lock);
    s_tail++;
    portEXIT_CRITICAL(&s_ring_lock);
    xSemaphoreGive(s_space);
}

// Called by the task that pushes the phone's video: the decoder gets it with the next access unit.
void video_set_codec_config(const uint8_t *data, int len) {
    if (len > (int)sizeof s_codec_cfg) return;
    memcpy(s_codec_cfg, data, len);
    s_codec_cfg_len = len;
    s_codec_cfg_new = true;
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

// ---- catching up ------------------------------------------------------------------------------
// Every frame builds on the one before, so a late frame cannot simply be left out. If the phone
// sends faster than we decode, frames pile up and the map shows where the car was seconds ago.
//  - From LATE_US behind, only every second picture is drawn. All are still decoded, but with the
//    memory bus and core 0 to themselves.
//  - From JUMP_US behind, the phone is asked for a keyframe. The waiting frames keep playing while
//    the network task reads on; when the keyframe arrives, everything before it is skipped.
#define LATE_US 200000
#define JUMP_US 500000
#define JUMP_AFTER 8          // frames in a row that late, so one slow frame does not count
#define STARVED_US 100000     // the decoder waited this long for a frame: there is no pile
#define ASK_EVERY_US 5000000  // at most one jump in this time; longer if they do not help

// The phone's timestamps say how late a frame is: compared to our clock, the least delayed frame so
// far is the reference. The two clocks drift apart, so the reference is allowed 100 ppm.
// Their unit is not documented (microseconds, it seems), so it is worked out from the first second.
static struct {
    bool started, known;
    int unit;                 // 0 ns, 1 us, 2 ms
    int64_t at0, stamp0, at_last;
    int64_t base[3];          // smallest arrival time - timestamp seen, for each unit
} s_clk;

static int64_t stamp_us(int64_t stamp, int unit) { return unit == 0 ? stamp / 1000 : unit == 1 ? stamp : stamp * 1000; }

// How long ago the phone made this frame, not counting the usual delay. Until the timestamps make
// sense: how long it has been waiting here.
static int64_t frame_lag(const au_slot &s, int64_t now) {
    auto &c = s_clk;
    int64_t waited = now - s.at;
    if (!c.started || (c.known && stamp_us(s.stamp, c.unit) < stamp_us(c.stamp0, c.unit) - 1000000)) {
        c = {};
        c.started = true;
        c.at0 = c.at_last = s.at;
        c.stamp0 = s.stamp;
        for (int u = 0; u < 3; u++) c.base[u] = s.at - stamp_us(s.stamp, u);
        return waited;
    }
    int64_t creep = (s.at - c.at_last) / 10000;
    c.at_last = s.at;
    for (int u = 0; u < 3; u++) {
        int64_t ofs = s.at - stamp_us(s.stamp, u);
        c.base[u] = ofs < c.base[u] + creep ? ofs : c.base[u] + creep;
    }
    if (!c.known) {
        int64_t dt = s.at - c.at0, ds = s.stamp - c.stamp0;
        if (dt < 1000000) return waited;
        if (ds <= dt / 30000 || ds / 30000 >= dt) { c.started = false; return waited; }   // no clock; look again
        c.unit = ds > dt * 30 ? 0 : ds > dt / 30 ? 1 : 2;
        c.known = true;
        static const char *const names[] = { "ns", "us", "ms" };
        ESP_LOGI(TAG, "phone timestamps are in %s", names[c.unit]);
    }
    int64_t lag = now - stamp_us(s.stamp, c.unit) - c.base[c.unit];
    return lag > waited ? lag : waited;
}

static bool s_late;               // drawing every second picture
static bool s_left_out;           // the last picture was not drawn
static int s_late_frames;         // in a row over JUMP_US
static int64_t s_asked_at, s_asked_lag, s_ask_next, s_ask_pause = ASK_EVERY_US;

static void catch_up_reset(void) {
    portENTER_CRITICAL(&s_ring_lock);
    s_catching_up = false;
    portEXIT_CRITICAL(&s_ring_lock);
    s_far_behind = false;
    s_clk = {};
    s_late = false;
    s_late_frames = 0;
    s_ask_next = 0;
    s_ask_pause = ASK_EVERY_US;
}

static void catch_up_end(int64_t now, bool helped) {
    portENTER_CRITICAL(&s_ring_lock);
    s_catching_up = false;
    portEXIT_CRITICAL(&s_ring_lock);
    s_late_frames = 0;
    // If a keyframe does not help, more of them will not either.
    s_ask_pause = helped ? ASK_EVERY_US : s_ask_pause * 2 > 120000000 ? 120000000 : s_ask_pause * 2;
    s_ask_next = now + s_ask_pause;
}

// For each frame of the phone about to be decoded. `starved`: the decoder had to wait for it.
static void catch_up(const au_slot &s, int64_t now, int64_t lag, bool starved) {
    s_late = !starved && lag > (s_late ? LATE_US / 2 : LATE_US);
    s_far_behind = !starved && lag > JUMP_US;
    if (s_catching_up) {
        // Any keyframe is good to jump to, but the one asked for takes at least 400 ms to come.
        if (s.idr && s.at - s_asked_at > 400000) {
            bool helped = lag < s_asked_lag * 6 / 10;
            ESP_LOGW(TAG, "jumped to a fresh frame after %d ms: was %d ms behind, now %d ms%s", (int)((now - s_asked_at) / 1000),
                     (int)(s_asked_lag / 1000), (int)(lag / 1000), helped ? "" : " (no help)");
            g_vid_jumps++;
#if CONFIG_AAM_LAG_NOTE
            char note[32];
            snprintf(note, sizeof note, "Caught up %.1f s", (s_asked_lag - lag) / 1e6f);
            if (helped) display_toast(note);
#endif
            catch_up_end(now, helped);
        } else if (now - s_asked_at > 4000000) {
            ESP_LOGW(TAG, "no fresh frame from the phone, %d ms behind", (int)(lag / 1000));
            catch_up_end(now, false);
        }
        return;
    }
    s_late_frames = !starved && lag > JUMP_US ? s_late_frames + 1 : 0;
    if (s_late_frames < JUMP_AFTER || now < s_ask_next || !aap_request_keyframe()) return;
    s_asked_at = now;
    s_asked_lag = lag;
    int acks = 0;
    portENTER_CRITICAL(&s_ring_lock);
    s_catching_up = true;
    uint32_t waiting = s_head - s_tail - 1;
    for (uint32_t n = s_tail + 1; n != s_head; n++) {
        au_slot &w = s_aus[n % RING_AUS];
        if (w.from_phone && !w.acked) { w.acked = true; acks++; }
    }
    portEXIT_CRITICAL(&s_ring_lock);
    while (acks--) aap_queue_video_ack();
    ESP_LOGW(TAG, "%d ms behind, %u frames waiting: asked for a fresh frame", (int)(lag / 1000), (unsigned)waiting);
}

// Whether the picture just decoded is left out. Never the last one: it may stay on screen for long.
static bool leave_out(void) {
    if (!s_late || s_left_out) return false;
    portENTER_CRITICAL(&s_ring_lock);
    bool more = s_head - s_tail > 1;
    portEXIT_CRITICAL(&s_ring_lock);
    return more;
}

// ---- decoder task ---------------------------------------------------------------------------
static esp_h264_dec_handle_t s_dec;
static esp_h264_dec_param_sw_handle_t s_dec_param;
static bool s_dec_fresh;   // no keyframe decoded since it was opened
static uint8_t *s_cfg;     // the phone's latest parameter sets, up to the frame being decoded
static int s_cfg_len;
static bool s_cfg_due;     // the decoder does not have them yet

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
            s_left_out = leave_out();
            if (s_left_out) {
                job_finish();  // the picture before it: the next frame may reuse its memory
                g_vid_undrawn++;
            } else {
                show_frame(out.outbuf, res.width, res.height, ref);
            }
        }
    }
    return true;
}

static void dec_reset(void) {
    s_reset_req = false;
    dec_close();
    dec_open();
    s_cfg_due = true;
    catch_up_reset();
}

static void video_task(void *) {
    dec_open();
    FILE *dump = NULL;
    int64_t idle_from = 0;   // when the last frame was finished
    for (;;) {
        au_slot s;
        bool skip;
        if (!au_take(&s, &skip)) {
            if (s_reset_req) dec_reset();
            continue;
        }
        int64_t now = esp_timer_get_time();
        if (s.from_phone && !s.acked) aap_queue_video_ack();  // pipelining: the next frame travels while this one decodes
        if (!s.from_phone && !g_app.demo) { au_done(); continue; }
        if (s_reset_req) dec_reset();

        uint8_t *data = s_ring + s.off;
        if (s.cfg_len) {
            memcpy(s_cfg, data, s.cfg_len);
            s_cfg_len = s.cfg_len;
            s_cfg_due = true;
            data += s.cfg_len;
        }
        int64_t lag = s.from_phone ? frame_lag(s, now) : 0;
        if (skip) {
            g_vid_skipped++;
            au_done();
            continue;
        }
        // Frames queued before a reset or a decode error mean nothing to a new decoder: each one
        // would fail and open yet another decoder. (s_need_idr is set, so a keyframe is on its way.)
        if (s_dec_fresh && !s.idr) {
            g_vid_dropped++;
            au_done();
            continue;
        }

        int64_t idle = idle_from ? now - idle_from : 0;
        if (idle < 500000) g_vid_idle_us += idle;  // longer: a still picture or a break
        if (s.from_phone) {
            uint32_t ms = lag / 1000;
            g_vid_lag_ms += ms;
            g_vid_lag_n++;
            if (ms > g_vid_lag_max) g_vid_lag_max = ms;
            catch_up(s, now, lag, idle > STARVED_US);
        } else {
            s_late = false;
        }

        bool feed_cfg = s_cfg_due && s.from_phone && s_cfg_len;
        if (feed_cfg || s.new_seq) {
            job_finish();
            h264_fast_reset();
        }
        if (feed_cfg) {
            s_cfg_due = false;
            decode(s_cfg, s_cfg_len, false, false);
        }

#if CONFIG_AAM_DUMP_H264
        if (s.from_phone && sd_ready()) {
            if (!dump) dump = fopen("/sdcard/dump.h264", "ab");
            if (dump) {
                if (feed_cfg) fwrite(s_cfg, 1, s_cfg_len, dump);
                fwrite(data, 1, s.len, dump);
                static int n;
                if (++n % 30 == 0) fflush(dump);
            }
        }
#endif
        (void)dump;
        s_dec_fresh = false;
        bool quiet = s_left_out;   // nothing is being drawn while this one decodes
        uint32_t us0 = g_vid_decode_us;
        if (!decode(data, s.len, true, s.ref)) {
            g_vid_errors++;
            dec_close();
            dec_open();
            s_need_idr = true;
            s_cfg_due = true;
            if (s.from_phone) aap_request_keyframe();
        }
        if (quiet) { g_vid_quiet_us += g_vid_decode_us - us0; g_vid_quiet_n++; }
        idle_from = esp_timer_get_time();
        // No delay here: core 1 is the decode core and its idle task is not watched.
        au_done();
    }
}

void video_start(void) {
    scale_init();
    s_ring = (uint8_t *)heap_caps_malloc(RING_CAP + 16, MALLOC_CAP_SPIRAM);  // the decoder may read a little too far
    s_aus = (au_slot *)heap_caps_calloc(RING_AUS, sizeof(au_slot), MALLOC_CAP_SPIRAM);
    s_cfg = (uint8_t *)heap_caps_malloc(sizeof s_codec_cfg, MALLOC_CAP_SPIRAM);
    assert(s_ring && s_aus && s_cfg);
    s_push_lock = xSemaphoreCreateMutex();
    s_avail = xSemaphoreCreateBinary();
    s_space = xSemaphoreCreateBinary();
    s_job_go = xSemaphoreCreateBinary();
    s_job_done = xSemaphoreCreateBinary();
    // Below the network, the decoder's second task and the demo feed: none of them should wait for it.
    xTaskCreatePinnedToCore(scale_task, "scale", 3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(video_task, "video", 8192, NULL, 5, NULL, 1);
}
