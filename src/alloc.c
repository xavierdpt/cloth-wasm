/* First-fit allocator. Free blocks form a list sorted by address, so that
 * neighbours can be merged on free. The heap grows with memory.grow. */
#include "alloc.h"
#include "wasm.h"

#define ALIGN 16u
#define PAGE 65536u
#define MAX_ALLOC 0x40000000u /* 1 GiB, same as --max-memory in the Makefile */

typedef struct Block {
    size_t size;        /* whole block, header included; multiple of ALIGN */
    struct Block *next; /* only meaningful while the block is free */
} __attribute__((aligned(ALIGN))) Block;

_Static_assert(sizeof(Block) == ALIGN, "payload must stay aligned");

extern unsigned char __heap_base; /* provided by wasm-ld */
static Block *free_list;
static uintptr_t heap_end; /* 0 until the first allocation */

static size_t memory_pages(void) {
    size_t pages;
    __asm__("memory.size 0\n"
            "local.set %0\n"
            : "=r"(pages));
    return pages;
}

/* Returns the previous size in pages, or (size_t)-1 on failure. */
static size_t memory_grow(size_t pages) {
    size_t previous;
    __asm__("local.get %1\n"
            "memory.grow 0\n"
            "local.set %0\n"
            : "=r"(previous)
            : "r"(pages)
            : "memory");
    return previous;
}

static int touches(const Block *a, const Block *b) {
    return (uintptr_t)a + a->size == (uintptr_t)b;
}

static void release(Block *block) {
    Block *prev = NULL, *next = free_list;
    while (next && next < block) {
        prev = next;
        next = next->next;
    }
    block->next = next;
    if (next && touches(block, next)) {
        block->size += next->size;
        block->next = next->next;
    }
    if (!prev) {
        free_list = block;
    } else if (touches(prev, block)) {
        prev->size += block->size;
        prev->next = block->next;
    } else {
        prev->next = block;
    }
}

static void add_region(uintptr_t start, uintptr_t end) {
    if (end - start < sizeof(Block)) return;
    Block *block = (Block *)start;
    block->size = end - start;
    release(block);
}

static int grow_heap(size_t size) {
    size_t pages = (size + PAGE - 1) / PAGE;
    size_t previous = memory_grow(pages);
    if (previous == (size_t)-1) return 0;
    uintptr_t start = previous * PAGE;
    heap_end = start + pages * PAGE;
    add_region(start, heap_end);
    return 1;
}

EXPORT(alloc) void *wasm_alloc(size_t size) {
    if (size > MAX_ALLOC) return NULL;
    size = ((size + ALIGN - 1) & ~(size_t)(ALIGN - 1)) + sizeof(Block);

    if (!heap_end) {
        uintptr_t start = ((uintptr_t)&__heap_base + ALIGN - 1) & ~(uintptr_t)(ALIGN - 1);
        heap_end = memory_pages() * PAGE;
        if (start < heap_end) add_region(start, heap_end);
    }

    do {
        for (Block **link = &free_list; *link; link = &(*link)->next) {
            Block *block = *link;
            if (block->size < size) continue;
            if (block->size - size > sizeof(Block)) {
                Block *rest = (Block *)((uintptr_t)block + size);
                rest->size = block->size - size;
                rest->next = block->next;
                block->size = size;
                *link = rest;
            } else {
                *link = block->next;
            }
            return block + 1;
        }
    } while (grow_heap(size));
    return NULL;
}

EXPORT(free) void wasm_free(void *ptr) {
    if (ptr) release((Block *)ptr - 1);
}
