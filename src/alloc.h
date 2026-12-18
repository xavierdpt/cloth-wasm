#pragma once
#include <stddef.h>

/* Returns 16-byte aligned, uninitialized memory, or NULL if out of memory. */
void *wasm_alloc(size_t size);
/* Accepts NULL. */
void wasm_free(void *ptr);
