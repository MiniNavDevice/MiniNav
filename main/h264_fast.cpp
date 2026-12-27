// Spares the memory bus while decoding. The esp_h264 decoder builds each row of 16x16 blocks in a
// row buffer, then copies it into the picture in PSRAM; and it reads the previous picture from PSRAM
// for every block, also where nothing changed. Much of a map picture is plain colour (the black
// border, land, water, cards), so this file remembers which blocks of each picture are one flat
// colour, and
//  - does not copy a flat block to a place that already holds that colour,
//  - does not read a flat area from the previous picture, but fills the block with its colour.
// The pictures are bit for bit the same as without it.
//
// The decoder is a prebuilt library. CMakeLists.txt points its row copy (a memcpy) to h264_row_copy
// below, and the linker (--wrap) puts the other functions here in front of the library's own.
// All of this runs in the video task.
#include <string.h>
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "app.h"

#define MB_W 50              // 800x480; other sizes are decoded without shortcuts
#define MB_H 30
#define LUMA (MB_W * MB_H * 256)
#define PICTURES 8           // more than the decoder's reference pictures at this size

// Colour of a flat block as 0x01YYUUVV, 0 if it is not flat or not known.
struct picture { const uint8_t *base; uint32_t *flat; };
static picture s_pic[PICTURES];
static picture *s_cur;                    // being decoded
static uint32_t s_skip[MB_W];             // blocks of the current row that need no copy
static const uint8_t *s_chroma;           // source of that row's next chroma plane (U, then V)
static int s_planes;                      // chroma planes of that row still to come
uint32_t g_h264_blocks, g_h264_kept;      // finished blocks, and those that needed no copy; stats only
uint32_t g_h264_slow;                     // blocks from a row buffer that had to go to PSRAM; stats only

// The decoder is about to be opened, closed or given a new sequence: its pictures may move.
extern "C" void h264_fast_reset(void) {
    for (auto &p : s_pic) p.base = nullptr;
    s_cur = nullptr;
    s_planes = 0;
}

static picture *find(const uint8_t *base) {
    for (auto &p : s_pic) if (p.base == base) return &p;
    return nullptr;
}

extern "C" uint8_t *__real_h264bsdAllocateDpbImage(void *dpb);
extern "C" uint8_t *__wrap_h264bsdAllocateDpbImage(void *dpb) {
    uint8_t *base = __real_h264bsdAllocateDpbImage(dpb);
    s_planes = 0;
    s_cur = base ? find(base) : nullptr;
    if (base && !s_cur && (s_cur = find(nullptr))) {
        if (!s_cur->flat) s_cur->flat = (uint32_t *)heap_caps_malloc(MB_W * MB_H * 4, MALLOC_CAP_SPIRAM);
        if (s_cur->flat) {
            memset(s_cur->flat, 0, MB_W * MB_H * 4);
            s_cur->base = base;
        } else {
            s_cur = nullptr;
        }
    }
    return base;
}

// A damaged picture gets patched up in ways not seen here.
extern "C" uint32_t __real_h264bsdConcealWholePicture(void *storage, void *image, uint32_t slice_type);
extern "C" uint32_t __wrap_h264bsdConcealWholePicture(void *storage, void *image, uint32_t slice_type) {
    uint32_t r = __real_h264bsdConcealWholePicture(storage, image, slice_type);
    h264_fast_reset();
    return r;
}

static inline uint32_t IRAM_ATTR flat_colour(const uint8_t *y, const uint8_t *u, const uint8_t *v) {
    const uint32_t *p = (const uint32_t *)y;
    uint32_t c = p[0];
    if (c != (c & 0xff) * 0x01010101u) return 0;
    const uint32_t *pu = (const uint32_t *)u, *pv = (const uint32_t *)v;
    uint32_t cu = pu[0], cv = pv[0];
    if (cu != (cu & 0xff) * 0x01010101u || cv != (cv & 0xff) * 0x01010101u) return 0;
    for (int i = 0; i < 16; i++, p += MB_W * 4)
        if ((p[0] ^ c) | (p[1] ^ c) | (p[2] ^ c) | (p[3] ^ c)) return 0;
    for (int i = 0; i < 8; i++, pu += MB_W * 2, pv += MB_W * 2)
        if ((pu[0] ^ cu) | (pu[1] ^ cu) | (pv[0] ^ cv) | (pv[1] ^ cv)) return 0;
    return 0x01000000u | (c & 0xff) << 16 | (cu & 0xff) << 8 | (cv & 0xff);
}

// Copies the blocks of a row that are not marked in s_skip. `bw`: block width, 16 or 8.
static void IRAM_ATTR copy_blocks(uint8_t *dst, const uint8_t *src, int bw) {
    for (int a = 0; a < MB_W;) {
        if (s_skip[a]) { a++; continue; }
        int b = a + 1;
        while (b < MB_W && !s_skip[b]) b++;
        if (b - a == MB_W) { memcpy(dst, src, MB_W * bw * bw); return; }
        for (int l = 0; l < bw; l++) memcpy(dst + (l * MB_W + a) * bw, src + (l * MB_W + a) * bw, (b - a) * bw);
        a = b;
    }
}

// Stands in for memcpy in the decoder's slice code, which copies finished rows with three calls:
// luma, U, V. It also uses memcpy for a few bytes of edge pixels, and for single blocks of a
// damaged row.
extern "C" void *IRAM_ATTR h264_row_copy(void *dst, const void *src, size_t n) {
    if (s_planes && n == MB_W * 64 && src == s_chroma) {
        copy_blocks((uint8_t *)dst, s_chroma, 8);
        s_chroma += n;
        s_planes--;
        return dst;
    }
    if (!s_cur) return memcpy(dst, src, n);
    size_t off = (const uint8_t *)dst - s_cur->base;
    if (n == MB_W * 256 && off < LUMA) {
        const uint8_t *y = (const uint8_t *)src, *u = y + MB_W * 256, *v = u + MB_W * 64;
        uint32_t *flat = s_cur->flat + off / 256;
        uint32_t kept = 0;
        for (int i = 0; i < MB_W; i++) {
            uint32_t c = flat_colour(y + i * 16, u + i * 8, v + i * 8);
            s_skip[i] = c && c == flat[i];
            kept += s_skip[i];
            if (c != flat[i]) flat[i] = c;
        }
        g_h264_blocks += MB_W;
        g_h264_kept += kept;
        if (esp_ptr_external_ram(src)) g_h264_slow += MB_W;
        copy_blocks((uint8_t *)dst, y, 16);
        s_chroma = u;
        s_planes = 2;
        return dst;
    }
    if (off < LUMA) s_cur->flat[off / (MB_W * 256) * MB_W + off % (MB_W * 16) / 16] = 0;
    return memcpy(dst, src, n);
}

struct mv_t { int16_t hor, ver; };          // quarter pixels
struct image_t { const uint8_t *data; };    // the fields used here

extern "C" void __real_h264bsdPredictSamples(uint8_t *data, mv_t *mv, image_t *ref, uint32_t x, uint32_t y,
                                             uint32_t part_x, uint32_t part_y, uint32_t w, uint32_t h);
extern "C" void IRAM_ATTR __wrap_h264bsdPredictSamples(uint8_t *data, mv_t *mv, image_t *ref, uint32_t x, uint32_t y,
                                                       uint32_t part_x, uint32_t part_y, uint32_t w, uint32_t h) {
    picture *p;
    if (w == 16 && h == 16 && s_cur && (p = find(ref->data))) {
        // Everything the prediction can touch: the moved block, 2 pixels before and 3 after it.
        int x0 = x + (mv->hor >> 2), y0 = y + (mv->ver >> 2), x1 = x0 + 15, y1 = y0 + 15;
        if (mv->hor) { x0 -= 2; x1 += 3; }
        if (mv->ver) { y0 -= 2; y1 += 3; }
        if (x0 >= 0 && y0 >= 0 && x1 < MB_W * 16 && y1 < MB_H * 16) {
            uint32_t c = p->flat[y0 / 16 * MB_W + x0 / 16];
            for (int by = y0 / 16; c && by <= y1 / 16; by++)
                for (int bx = x0 / 16; bx <= x1 / 16; bx++)
                    if (p->flat[by * MB_W + bx] != c) c = 0;
            if (c) {
                memset(data, c >> 16 & 0xff, 256);
                memset(data + 256, c >> 8 & 0xff, 64);
                memset(data + 320, c & 0xff, 64);
                return;
            }
        }
    }
    __real_h264bsdPredictSamples(data, mv, ref, x, y, part_x, part_y, w, h);
}
