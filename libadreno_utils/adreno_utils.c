/*
 * Open-source replacement for Qualcomm's libadreno_utils.so, Adreno 6xx only (written for A640).
 *
 * Provides the entry points our gralloc (gr_adreno_info.cpp), the OpenCL runtime (libCB) and
 * libc2dcolorconvert use. Behaviour was characterised against the vendor library with auprobe:
 * per-format facts live in au_tables.h (generated from its observed answers), the layout rules
 * below are a re-implementation of the observed algorithm.
 */
#include <stdint.h>
#include <string.h>

#include "au_tables.h"

#define EXPORT __attribute__((visibility("default")))
#define ALIGN(x, a) (((x) + (a) - 1) & ~((a) - 1))

/* A6xx constants */
enum {
   FAMILY_A6XX = 5,
   CHIP_ID_A640 = 0x00500280,     /* 0x500000 | 640, as stored in the metadata uuid */
   REV_ID_A640V2 = 0x02800014,
   PIXEL_ALIGN = 64,
   PITCH_PAD_THRESHOLD = 512,
   SLICE_ALIGN = 4096,
   MACRO_BASE_ALIGN = 4096,
   LINE_OFFSET_ALIGN = 64,
};

/* HAL formats the vendor code special-cases */
enum {
   FMT_R8G8B8A8 = 28, FMT_R16G16B16A16_FLOAT = 11, FMT_R32G32B32A32_FLOAT = 0x237,
   FMT_RGBA4_PLANE0_SPECIAL_A = 0x14, FMT_RGBA4_PLANE0_SPECIAL_B = 0x227,
   FMT_TILED_H64 = 0x29e,
};

static unsigned fmt_bpp(int f) { return (f >= 0 && f < AU_NFMT) ? au_bpp[f] : 1; }
static int fmt_yuv(int f) { return f >= 0 && f < AU_NFMT && au_yuv[f]; }
static int fmt_cmp(int f) { return f >= 0 && f < AU_NFMT && au_cmp[f]; }
static int is_pow2(unsigned x) { return (x & (x - 1)) == 0; }

/* Formats whose 2-byte-per-pixel tiled surfaces use 128-byte pitch / 32-row alignment. */
static int fmt_narrow16(unsigned f)
{
   return (f >= 49 && f <= 52) || f == 103 || f == 506 || f == 511 || f == 514 || f == 517 ||
          f == 619 || f == 647 || f == 673;
}
static int fmt_narrow8_exempt(unsigned f) { return (f & ~1u) == 0x294; }

/* Pitch-in-bytes alignment for macro-tiled surfaces. */
static unsigned macrotile_pitch_align(unsigned bytes, unsigned bpp, unsigned fmt)
{
   unsigned a;
   switch (bpp) {
   case 1: a = fmt_narrow8_exempt(fmt) ? 256 : 128; break;
   case 2: a = fmt_narrow16(fmt) ? 128 : 256; break;
   case 4: case 8: case 16: case 32: a = 256; break;
   case 64: a = 512; break;
   default: a = 1; break;
   }
   return ALIGN(bytes, a);
}

/*
 * Linear surfaces wider than the pad threshold get their pitch bumped so that consecutive rows do
 * not hit the same memory bank too often: the pitch (mod 2 KiB) must make the row pattern repeat
 * every 2..4 rows (or 2..16 for raster mode 2). Table indexed by log2(bpp), raster class and the
 * pitch in 64-pixel units up to 2048 pixels.
 */
static int bank_tab[5][2][33];
static int bank_tab_ready;

static int bank_period(int px, unsigned lg)
{
   int span = 2048 >> lg; /* pixels per 2 KiB */
   int m = px % span;
   int bytes = (m ? m : span) << lg;
   int k = 1;
   while ((k * 2048) % bytes)
      k++;
   return (k * 2048) / bytes;
}

static int bank_search(int px0, unsigned lg, int maxp)
{
   int step = 1024 >> lg;
   for (int px = px0; px - px0 <= 2048; px += step) {
      int p = bank_period(px, lg);
      if (p != 1 && p <= maxp)
         return px;
   }
   return px0;
}

static void bank_init(void)
{
   for (unsigned lg = 0; lg < 5; lg++)
      for (int i = 0; i <= 32; i++) {
         bank_tab[lg][0][i] = i ? bank_search(i * 64, lg, 4) : 0;
         bank_tab[lg][1][i] = i ? bank_search(i * 64, lg, 16) : 0;
      }
   bank_tab_ready = 1;
}

static unsigned ilog2(unsigned x)
{
   unsigned r = 0;
   while (x >>= 1)
      r++;
   return r;
}

static unsigned a6x_pitch_px(int width, unsigned bpp, unsigned fmt, int tiled, int raster,
                             int threshold)
{
   if (tiled == 1) {
      if (bpp < 4) {
         unsigned px = width ? ALIGN((unsigned)width, 64) : 64;
         unsigned b = macrotile_pitch_align(px * bpp, bpp, fmt);
         return bpp ? b / bpp : 0;
      }
      unsigned b = macrotile_pitch_align(bpp * width, bpp, fmt);
      return bpp <= b ? ALIGN(b / bpp, 64) : 64;
   }

   unsigned px = width ? ALIGN((unsigned)width, 64) : 64;
   if (fmt_yuv(fmt) || fmt_cmp(fmt))
      return px;

   if (is_pow2(bpp)) {
      if ((int)(px * bpp) > threshold) {
         unsigned lg = ilog2(bpp);
         if (lg < 5) {
            if (!bank_tab_ready)
               bank_init();
            int cls = raster == 2;
            if ((int)px <= 2048)
               px = bank_tab[lg][cls][px / 64];
            else if (px & 0x7c0)
               px = bank_tab[lg][cls][(px & 0x7c0) >> 6] + (px & ~0x7ffu);
            if ((int)px > 0x3fff)
               px = 0x4000;
         }
      }
      return px;
   }

   /* non power-of-two element size: pitch is a whole number of 64-texel runs of a
    * power-of-two stand-in format */
   unsigned fb = fmt_bpp(fmt);
   if (!is_pow2(fb))
      fmt = fb == 3 ? FMT_R8G8B8A8 : fb == 6 ? FMT_R16G16B16A16_FLOAT : FMT_R32G32B32A32_FLOAT;
   int unit = (int)(bpp * fmt_bpp(fmt) * 64);
   int n = unit ? (int)(unit + px * bpp - 1) / unit : 0;
   return bpp ? (unsigned)(n * unit) / bpp : 0;
}

static unsigned a6x_height(int height, unsigned ebpp, unsigned fmt, int tiled)
{
   if (tiled != 1)
      return fmt == FMT_TILED_H64 ? ALIGN((unsigned)height, 64) : (unsigned)height;
   if (ebpp == 1)
      return fmt_narrow8_exempt(fmt) ? ALIGN((unsigned)height, 16) : ALIGN((unsigned)height, 32);
   if (ebpp == 2 && fmt_narrow16(fmt))
      return ALIGN((unsigned)height, 32);
   return ebpp < 2 ? ALIGN((unsigned)height, 32) : ALIGN((unsigned)height, 16);
}

/* bytes per element of one plane */
static unsigned plane_bpp(unsigned fmt, int plane)
{
   if (plane == 0)
      return (fmt == FMT_RGBA4_PLANE0_SPECIAL_A || fmt == FMT_RGBA4_PLANE0_SPECIAL_B) ? 4 : fmt_bpp(fmt);
   if (plane == 2)
      return fmt == 615 || fmt == 616;
   if (plane != 1)
      return 0;
   switch (fmt) {
   case 103: case 106: case 110: case 504: case 505: case 506:
   case 619: case 647: case 660:
      return 2;
   case 104: case 105:
      return 4;
   case 20: case 551: case 615: case 616:
      return 1;
   case 654:
      return 8;
   default:
      return 0;
   }
}

EXPORT void compute_fmt_aligned_width_and_height(int width, int height, int plane, int fmt,
                                                 int samples, int tiled, int raster, int threshold,
                                                 int *aligned_w, int *aligned_h)
{
   if ((width | height) < 0) {
      *aligned_w = 1;
      *aligned_h = 1;
      return;
   }
   unsigned ebpp = plane_bpp(fmt, plane) * (tiled == 1 ? samples : 1);
   *aligned_w = a6x_pitch_px(width, ebpp, fmt, tiled, raster ? raster : 1, threshold);
   *aligned_h = a6x_height(height, ebpp, fmt, tiled);
}

/* Legacy bpp-only API: on A6xx the vendor library leaves the outputs untouched and reports no
 * padding, so callers fall through to compute_fmt_aligned_width_and_height. */
EXPORT void compute_aligned_width_and_height(int width, int height, int bpp, int tiled, int raster,
                                             int threshold, int *aligned_w, int *aligned_h)
{
   (void)width; (void)height; (void)bpp; (void)tiled; (void)raster; (void)threshold;
   (void)aligned_w; (void)aligned_h;
}

EXPORT int compute_surface_padding(int width, int bpp, int tiled, int raster, int threshold)
{
   (void)width; (void)bpp; (void)tiled; (void)raster; (void)threshold;
   return 0;
}

EXPORT int adreno_hw_get_additional_pixel_alignment(void) { return PIXEL_ALIGN; }
EXPORT unsigned get_gpu_pixel_alignment(void) { return PIXEL_ALIGN; }
EXPORT int adreno_get_family_id(void) { return FAMILY_A6XX; }
EXPORT int adreno_get_chip_id(void) { return CHIP_ID_A640; }
EXPORT int adreno_get_rev_id(void) { return REV_ID_A640V2; }
EXPORT int adreno_get_bpp(int fmt) { return fmt_bpp(fmt); }
EXPORT int adreno_is_format_yuv(int fmt) { return fmt_yuv(fmt); }
EXPORT int adreno_format_is_compressed(int fmt) { return fmt_cmp(fmt); }
EXPORT int isUBWCSupportedByGpu(int fmt) { return fmt >= 0 && fmt < AU_NFMT && au_ubwc[fmt]; }

EXPORT void adreno_format_get_compressed_block_size(int fmt, int *bw, int *bh)
{
   *bw = (fmt >= 0 && fmt < AU_NFMT) ? au_cblk[fmt][0] : 0;
   *bh = (fmt >= 0 && fmt < AU_NFMT) ? au_cblk[fmt][1] : 0;
}

EXPORT void a6x_get_ubwc_block_size(int fmt, int samples, int *bw, int *bh)
{
   int s = samples == 2 ? 1 : samples == 4 ? 2 : samples == 8 ? 3 : 0;
   *bw = (fmt >= 0 && fmt < AU_NFMT) ? au_ublk[fmt][s][0] : 1;
   *bh = (fmt >= 0 && fmt < AU_NFMT) ? au_ublk[fmt][s][1] : 1;
}

EXPORT void compute_compressedfmt_aligned_width_and_height(int width, int height, int fmt, int tiled,
                                                           int raster, int threshold, int *aligned_w,
                                                           int *aligned_h, int *bpp)
{
   (void)tiled; (void)raster; (void)threshold;
   if ((width | height) < 0) {
      *aligned_w = *aligned_h = *bpp = 1;
      return;
   }
   if (!fmt_cmp(fmt) || !aligned_w || !aligned_h || !bpp)
      return;
   int bw, bh;
   adreno_format_get_compressed_block_size(fmt, &bw, &bh);
   int nx = bw ? (width + bw - 1) / bw : 0, ny = bh ? (height + bh - 1) / bh : 0;
   *aligned_w = ALIGN(nx, PIXEL_ALIGN);
   *aligned_h = ny;
   *bpp = fmt_bpp(fmt);
}

/* --- UUIDs ------------------------------------------------------------------------------ */

EXPORT int get_device_uuid(uint32_t *uuid, int len, uint32_t family, uint32_t chip, uint32_t rev)
{
   if (len < 16)
      return -1;
   uuid[0] = 0x5143; /* "QC" */
   uuid[1] = family;
   uuid[2] = chip;
   uuid[3] = rev;
   return 0;
}

EXPORT int get_driver_uuid(uint32_t *uuid, int len)
{
   if (len < 16)
      return -1;
   uuid[0] = 4; uuid[1] = 1; uuid[2] = 2; uuid[3] = 0;
   return 0;
}

/* --- graphics metadata blob ------------------------------------------------------------- *
 * Layout (byte offsets in the blob):
 *   0x00 u32 0x00facade, u32 1   0x08 u32 blob size, u32 2   0x10 u32 struct offset, u32 struct size
 *   0x18 struct: u32 0xda7aca5e, u32 struct size, 0x20 device uuid[16], 0x30 driver uuid[16],
 *        0x40 u64 total size (+struct size), 0x48 u32 base alignment, 0x4c u32 format,
 *        0x50 u32 samples, 0x58 u32 flags, 0x5c u32 levels, 0x60 levels[] (0x168 bytes each)
 *   level: +0 depth, +4 tiled, +8 u64 level size, +0x10 planes, +0x18 planes[] (0x58 each),
 *          +0x120 lrz valid, +0x150 lrz fc valid
 *   plane: +0 u64 offset, +8 u64 size, +0x10 u32 pitch, +0x18 u64 slice pitch, +0x20 u32 elem
 *          size, +0x24 u32 width, +0x28 u32 height, +0x30 flag valid, +0x38 u64 flag offset,
 *          +0x40 u64 flag size, +0x48 u32 flag pitch, +0x50 u64 flag slice pitch
 *   0x1578 u32 extra-buffer valid, 0x1580 u64 offset, 0x1588 u64 size, 0x1590 u64 per-layer size
 */
#define BLOB_SIZE 0x1598
#define STRUCT_OFF 0x18
#define STRUCT_SIZE 0x1580
#define LEVEL_OFF 0x60
#define LEVEL_STRIDE 0x168
#define PLANE_OFF 0x18
#define PLANE_STRIDE 0x58
#define EXTRA_PER_LAYER 0x2020

#define USAGE_MIPMAP (1ull << 26)
#define USAGE_UBWC (1ull << 28)
#define USAGE_EXTRA (1ull << 56)

#define W32(o, v) (*(uint32_t *)(b + (o)) = (uint32_t)(v))
#define W64(o, v) (*(uint64_t *)(b + (o)) = (uint64_t)(v))
#define R32(o) (*(const uint32_t *)(b + (o)))
#define R64(o) (*(const uint64_t *)(b + (o)))

EXPORT uint32_t adreno_get_metadata_blob_size(void) { return BLOB_SIZE; }

EXPORT uint64_t adreno_get_aligned_gpu_buffer_size(const void *blob)
{
   if (!blob)
      return 0;
   const uint8_t *b = (const uint8_t *)blob + *(const uint32_t *)((const uint8_t *)blob + 0x10);
   return *(const uint64_t *)(b + 0x28) - *(const uint32_t *)(b + 4);
}

static int fmt_is_depth_stencil(unsigned f)
{
   return f == 20 || f == 40 || f == 45 || f == 55 || f == 501 || (f >= 548 && f <= 553);
}

EXPORT int adreno_init_memory_layout(void *blob, int width, int height, int depth, int fmt,
                                     int samples, int tiled, uint64_t usage, uint32_t planes)
{
   if (width < 1 || height < 1 || depth < 1)
      return -1;
   if (fmt_is_depth_stencil(fmt)) {
      if (tiled != 1 || (usage & 0xff))
         return -1;
   } else if (fmt == 0) {
      return -1;
   }
   if (!(samples == 1 || samples == 2 || samples == 4 || samples == 8))
      return -1;
   if (!blob)
      return -1;

   uint8_t *b = blob;
   W32(0x00, 0x00facade); W32(0x04, 1);
   W32(0x08, BLOB_SIZE); W32(0x0c, 2);
   W32(0x10, STRUCT_OFF); W32(0x14, STRUCT_SIZE);
   W32(0x18, 0xda7aca5e); W32(0x1c, STRUCT_SIZE);
   get_device_uuid((uint32_t *)(b + 0x20), 16, FAMILY_A6XX, CHIP_ID_A640, REV_ID_A640V2);
   get_driver_uuid((uint32_t *)(b + 0x30), 16);
   W32(0x4c, fmt);
   W32(0x50, samples);

   int tile = fmt_is_depth_stencil(fmt) ? 1 : tiled;
   unsigned fb = fmt_bpp(fmt);
   unsigned base_align;
   if (tile == 1) {
      base_align = MACRO_BASE_ALIGN;
   } else if (tile == 0) {
      unsigned f2 = fmt;
      if (!is_pow2(fb))
         f2 = fb == 3 ? FMT_R8G8B8A8 : fb == 6 ? FMT_R16G16B16A16_FLOAT : FMT_R32G32B32A32_FLOAT;
      base_align = ALIGN((fmt_bpp(f2) * samples) & 0x1fffffff, PIXEL_ALIGN);
   } else {
      base_align = 0;
   }
   W32(0x48, base_align);
   W32(0x58, 0);
   W32(0x5c, 1);
   if (usage & USAGE_MIPMAP) {
      unsigned m = width > height ? width : height;
      unsigned lv = ilog2(m);
      W32(0x5c, (lv > 13 ? 14 : lv) + 1);
   }

   int raster = tile == 1 ? 2 : 1;
   unsigned elem = fb * samples;
   uint64_t total = 0;
   unsigned levels = R32(0x5c);
   int prev_w = 1, prev_h = 1;
   for (unsigned l = 0; l < levels; l++) {
      int lw = width >> l, lh = height >> l;
      if (lw < 1) lw = prev_w;
      if (lh < 1) lh = prev_h;
      prev_w = lw;
      prev_h = lh;
      int cw = lw, ch = lh;
      if (fmt_cmp(fmt)) {
         int bw, bh;
         adreno_format_get_compressed_block_size(fmt, &bw, &bh);
         cw = ALIGN(bw ? (lw + bw - 1) / bw : 0, PIXEL_ALIGN);
         ch = bh ? (lh + bh - 1) / bh : 0;
      }
      unsigned lvl = LEVEL_OFF + l * LEVEL_STRIDE;
      unsigned line_align = tile == 1 ? MACRO_BASE_ALIGN : LINE_OFFSET_ALIGN;
      W32(lvl + 0, depth);
      W32(lvl + 4, tile);
      W32(lvl + 0x10, planes);
      uint64_t lsum = 0;
      for (uint32_t p = 0; p < planes; p++) {
         unsigned pl = lvl + PLANE_OFF + p * PLANE_STRIDE;
         int aw, ah;
         compute_fmt_aligned_width_and_height(cw, ch, p, fmt, samples, tile, raster,
                                              PITCH_PAD_THRESHOLD, &aw, &ah);
         uint64_t slice = ALIGN((uint32_t)((unsigned)ah * aw * elem + line_align - 1) & ~(line_align - 1), SLICE_ALIGN);
         W64(pl + 0x00, total);
         W32(pl + 0x24, aw);
         W32(pl + 0x20, elem);
         W32(pl + 0x10, aw * elem);
         W32(pl + 0x28, ah);
         W64(pl + 0x08, slice);
         W64(pl + 0x18, slice);
         W32(pl + 0x30, 0);
         if ((usage & USAGE_UBWC) && isUBWCSupportedByGpu(fmt)) {
            int bw, bh;
            a6x_get_ubwc_block_size(fmt, samples, &bw, &bh);
            unsigned rows = (bh ? (ah + bh - 1) / bh : 0) + 15;
            rows &= ~15u;
            unsigned fpitch = ALIGN(bw ? (unsigned)(aw + bw - 1) / bw : 0, LINE_OFFSET_ALIGN);
            uint64_t fsize = ALIGN((uint64_t)fpitch * rows, SLICE_ALIGN);
            W32(pl + 0x30, 1);
            W64(pl + 0x38, total);
            W32(pl + 0x48, fpitch);
            W64(pl + 0x40, fsize);
            W64(pl + 0x00, total + fsize);
            slice += fsize;
            W64(pl + 0x18, slice);
            W64(pl + 0x50, slice);
         }
         total += slice;
         lsum += slice;
      }
      W64(lvl + 8, lsum * depth);
      W32(lvl + 0x120, 0);
      W32(lvl + 0x150, 0);
   }
   total *= depth;
   if (usage & USAGE_EXTRA) {
      W64(0x1580, total);
      W64(0x1588, (uint64_t)depth * EXTRA_PER_LAYER);
      W32(0x1578, 1);
      W64(0x1590, EXTRA_PER_LAYER);
      total += (uint64_t)depth * EXTRA_PER_LAYER;
   } else {
      W32(0x1578, 0);
   }
   W64(0x40, (base_align ? ALIGN(total, (uint64_t)base_align) : total) + R32(0x1c));
   return 0;
}

/* --- metadata validation (used by the OpenCL runtime when importing gralloc buffers) ---- *
 * s points at the metadata struct (blob + 0x18). Offsets below are relative to it. Returns 0
 * when the record is self-consistent and was produced for this device/driver, else -1. */
#define S32(o) (*(const uint32_t *)(s + (o)))
#define S64(o) (*(const uint64_t *)(s + (o)))

static int check_plane(const uint8_t *s, unsigned pl, uint64_t surface, unsigned slices, int tiled)
{
   uint64_t off = S64(pl), size = S64(pl + 8), slice = S64(pl + 0x18);
   uint32_t pitch = S32(pl + 0x10), elem = S32(pl + 0x20), w = S32(pl + 0x24), h = S32(pl + 0x28);
   if (surface < off + slice * (slices - 1) + size)
      return -1;
   if (slice < size || size < (uint64_t)h * pitch)
      return -1;
   if (pitch < elem * w)
      return -1;
   if (!h || !w || !elem)
      return -1;
   uint32_t fvalid = S32(pl + 0x30);
   if (fvalid == 0)
      return 0;
   if (fvalid != 1 || !tiled)
      return -1;
   uint64_t foff = S64(pl + 0x38), fsize = S64(pl + 0x40), fslice = S64(pl + 0x50);
   uint32_t fpitch = S32(pl + 0x48);
   if (surface < foff + fslice * (slices - 1) + fsize)
      return -1;
   if (!fpitch || fslice < fpitch || fslice < fsize)
      return -1;
   return 0;
}

EXPORT int validate_resource_memory_layout_metadata(const void *meta, const uint8_t *device_uuid,
                                                    const uint8_t *driver_uuid)
{
   const uint8_t *s = meta;
   if (S32(0) != 0xda7aca5e || S32(4) != STRUCT_SIZE)
      return -1;
   if (memcmp(s + 8, device_uuid, 16))
      return -1;
   if (S32(0x1c) != *(const uint32_t *)(driver_uuid + 4) || S32(0x20) != *(const uint32_t *)(driver_uuid + 8))
      return -1;
   uint32_t align = S32(0x30);
   if (!align || !is_pow2(align))
      return -1;
   uint64_t total = S64(0x28);
   if (!total || ((uint32_t)(total - STRUCT_SIZE) & (align - 1)))
      return -1;
   uint32_t samples = S32(0x38);
   if (!(samples == 1 || samples == 2 || samples == 4 || samples == 8))
      return -1;
   uint32_t levels = S32(0x44);
   if (levels - 1 >= 15)
      return -1;
   if (!fmt_bpp(S32(0x34)))
      return -1;
   uint64_t surface = total - STRUCT_SIZE;
   uint32_t prev_tiled = 0, prev_lrz = 0;
   for (uint32_t l = 0; l < levels; l++) {
      unsigned lv = 0x48 + l * LEVEL_STRIDE;
      if (total <= S64(lv + 8) - 1)
         return -1;
      uint32_t slices = S32(lv), tiled = S32(lv + 4), planes = S32(lv + 0x10);
      if (slices - 1 >= 0x800 || tiled > 1 || planes - 1 >= 3)
         return -1;
      uint32_t lrz = S32(lv + 0x120), lrzfc = S32(lv + 0x150);
      if (lrz > 1 || lrzfc > 1 || lrz != lrzfc)
         return -1;
      if (l) {
         if (prev_tiled != tiled) {
            if (!prev_tiled || !S32(0x40))
               return -1; /* untiled->tiled, or linear fallback without the struct flag */
            tiled = 0;
         }
         if (prev_lrz != lrz)
            return -1;
      }
      prev_tiled = tiled;
      prev_lrz = lrz;
      if (lrz)
         return -1; /* LRZ buffers are never produced by adreno_init_memory_layout */
      for (uint32_t p = 0; p < planes; p++)
         if (check_plane(s, lv + PLANE_OFF + p * PLANE_STRIDE, surface, slices, S32(lv + 4)))
            return -1;
   }
   return 0;
}
