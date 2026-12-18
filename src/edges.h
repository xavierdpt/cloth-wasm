#pragma once
#include "sim.h"

#define NO_VERTEX UINT32_MAX

typedef struct {
    uint32_t a, b; /* a < b */
    /* The third vertex of the triangles on each side, or NO_VERTEX. An edge shared by
     * more than two triangles keeps the first two. */
    uint32_t c, d;
} Edge;

/* Lists each edge of the mesh once. Returns an array to free with wasm_free(), or
 * NULL if out of memory. */
Edge *mesh_edges(const Mesh *mesh, uint32_t *count);
