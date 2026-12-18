/* Gaussian blur of an RGBA image: a 1-4-6-4-1 filter applied horizontally,
 * then vertically. Both directions share one kernel, which combines five
 * byte arrays:  dst = (a + 4b + 6c + 4d + e + 8) / 16 */
#include "alloc.h"
#include "wasm.h"

#define BPP 4u /* bytes per pixel */
#define MAX_BYTES 0x40000000u

typedef uint8_t u8x16 __attribute__((vector_size(16)));
typedef uint16_t u16x8 __attribute__((vector_size(16)));

/* Filter one half ("low" or "high") of the 16 input bytes, widened to 16 bits;
 * leaves an i16x8 on the wasm stack. */
#define BLUR_HALF(half)                                     \
    "local.get %1\n i16x8.extend_" half "_i8x16_u\n"        \
    "local.get %5\n i16x8.extend_" half "_i8x16_u\n"        \
    "i16x8.add\n"                          /* a + e */      \
    "local.get %2\n i16x8.extend_" half "_i8x16_u\n"        \
    "local.get %4\n i16x8.extend_" half "_i8x16_u\n"        \
    "i16x8.add\n"                                           \
    "i32.const 2\n i16x8.shl\n"            /* 4 (b + d) */  \
    "i16x8.add\n"                                           \
    "local.get %3\n i16x8.extend_" half "_i8x16_u\n"        \
    "local.get %6\n i16x8.mul\n"           /* 6 c */        \
    "i16x8.add\n"                                           \
    "local.get %7\n i16x8.add\n"           /* + 8 */        \
    "i32.const 4\n i16x8.shr_u\n"          /* / 16 */

static inline u8x16 blur16(u8x16 a, u8x16 b, u8x16 c, u8x16 d, u8x16 e) {
    const u16x8 six = {6, 6, 6, 6, 6, 6, 6, 6};
    const u16x8 eight = {8, 8, 8, 8, 8, 8, 8, 8};
    u8x16 result;
    __asm__(BLUR_HALF("low")
            BLUR_HALF("high")
            "i8x16.narrow_i16x8_u\n"
            "local.set %0\n"
            : "=r"(result)
            : "r"(a), "r"(b), "r"(c), "r"(d), "r"(e), "r"(six), "r"(eight));
    return result;
}

static inline u8x16 load16(const uint8_t *p) {
    u8x16 v;
    __builtin_memcpy(&v, p, sizeof v); /* one unaligned v128.load */
    return v;
}

static void blur_line(uint8_t *restrict dst, const uint8_t *a, const uint8_t *b,
                      const uint8_t *c, const uint8_t *d, const uint8_t *e,
                      size_t n, int simd) {
    size_t i = 0;
    if (simd) {
        for (; n - i >= 16; i += 16) {
            u8x16 v = blur16(load16(a + i), load16(b + i), load16(c + i),
                             load16(d + i), load16(e + i));
            __builtin_memcpy(dst + i, &v, sizeof v);
        }
    }
    /* Leftover bytes, or everything when simd is off. Auto-vectorization is
     * disabled so that the scalar path really is scalar. */
#pragma clang loop vectorize(disable) interleave(disable) unroll(disable)
    for (; i < n; i++)
        dst[i] = (uint8_t)((a[i] + 4 * b[i] + 6 * c[i] + 4 * d[i] + e[i] + 8) >> 4);
}

static void copy_pixel(uint8_t *dst, const uint8_t *src) {
    __builtin_memcpy(dst, src, BPP);
}

/* Blur in place; more passes blur more. Returns 1, or 0 if the image is too
 * large or memory runs out (the image is then unchanged). */
EXPORT(blur) int blur(uint8_t *image, uint32_t width, uint32_t height,
                      uint32_t passes, int simd) {
    if (!width || !height || !passes) return 1;
    if (width > MAX_BYTES / BPP / height) return 0;
    size_t stride = (size_t)width * BPP;

    uint8_t *temp = wasm_alloc(stride * height);
    uint8_t *padded = wasm_alloc(stride + 4 * BPP); /* row + 2 pixels each side */
    int ok = temp && padded;

    for (; ok && passes; passes--) {
        /* Horizontal: image -> temp. Padding repeats the edge pixels. */
        uint8_t *row = padded + 2 * BPP;
        for (size_t y = 0; y < height; y++) {
            const uint8_t *src = image + y * stride;
            __builtin_memcpy(row, src, stride);
            copy_pixel(row - 2 * BPP, src);
            copy_pixel(row - BPP, src);
            copy_pixel(row + stride, src + stride - BPP);
            copy_pixel(row + stride + BPP, src + stride - BPP);
            blur_line(temp + y * stride, row - 2 * BPP, row - BPP, row,
                      row + BPP, row + 2 * BPP, stride, simd);
        }
        /* Vertical: temp -> image. Rows past an edge repeat the edge row. */
        size_t last = height - 1;
        for (size_t y = 0; y < height; y++) {
            size_t y0 = y < 2 ? 0 : y - 2, y1 = y < 1 ? 0 : y - 1;
            size_t y3 = y + 1 > last ? last : y + 1, y4 = y + 2 > last ? last : y + 2;
            blur_line(image + y * stride, temp + y0 * stride, temp + y1 * stride,
                      temp + y * stride, temp + y3 * stride, temp + y4 * stride,
                      stride, simd);
        }
    }

    wasm_free(padded);
    wasm_free(temp);
    return ok;
}
