#include "wasm.h"

IMPORT(log_i32) void log_i32(int32_t value);

/* Inline wasm: each "r" operand is a wasm local, so read it with local.get
 * and write it with local.set. The asm must leave the stack as it found it. */
EXPORT(add) int32_t add(int32_t a, int32_t b) {
    int32_t result;
    __asm__("local.get %1\n"
            "local.get %2\n"
            "i32.add\n"
            "local.set %0\n"
            : "=r"(result)
            : "r"(a), "r"(b));
    return result;
}

/* Inline wasm with control flow and memory access. */
EXPORT(sum) int32_t sum(const int32_t *p, size_t count) {
    int32_t total = 0;
    __asm__("block\n"
            "loop\n"
            "local.get %2\n"
            "i32.eqz\n"
            "br_if 1\n" /* count == 0: leave the block */
            "local.get %0\n"
            "local.get %1\n"
            "i32.load 0\n"
            "i32.add\n"
            "local.set %0\n"
            "local.get %1\n"
            "i32.const 4\n"
            "i32.add\n"
            "local.set %1\n"
            "local.get %2\n"
            "i32.const 1\n"
            "i32.sub\n"
            "local.set %2\n"
            "br 0\n" /* next iteration */
            "end_loop\n"
            "end_block\n"
            : "+r"(total), "+r"(p), "+r"(count)
            :
            : "memory");
    log_i32(total);
    return total;
}

/* Static buffer that JS fills through the exported memory. */
#define BUFFER_LEN 1024
static int32_t buffer[BUFFER_LEN];
EXPORT(buffer_ptr) int32_t *buffer_ptr(void) { return buffer; }
EXPORT(buffer_len) size_t buffer_len(void) { return BUFFER_LEN; }
