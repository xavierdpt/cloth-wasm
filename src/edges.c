#include "edges.h"
#include "alloc.h"

#define NONE UINT32_MAX

Edge *mesh_edges(const Mesh *mesh, uint32_t *count) {
    size_t max = (size_t)mesh->triangle_count * 3;
    Edge *edges = wasm_alloc(max * sizeof *edges);
    /* The edges that start at each vertex form a linked list. */
    uint32_t *first = wasm_alloc(mesh->vertex_count * sizeof *first);
    uint32_t *next = wasm_alloc(max * sizeof *next);
    *count = 0;

    if (edges && first && next) {
        for (uint32_t v = 0; v < mesh->vertex_count; v++) first[v] = NONE;
        for (size_t i = 0; i < max; i++) {
            uint32_t a = mesh->triangles[i];
            uint32_t b = mesh->triangles[i % 3 == 2 ? i - 2 : i + 1];
            uint32_t c = mesh->triangles[i % 3 == 0 ? i + 2 : i - 1];
            if (a == b) continue; /* triangle that repeats a vertex */
            Edge edge = a < b ? (Edge){a, b, c, NO_VERTEX} : (Edge){b, a, c, NO_VERTEX};
            uint32_t e = first[edge.a];
            while (e != NONE && edges[e].b != edge.b) e = next[e];
            if (e != NONE) { /* already listed */
                if (edges[e].d == NO_VERTEX && edges[e].c != c) edges[e].d = c;
                continue;
            }
            edges[*count] = edge;
            next[*count] = first[edge.a];
            first[edge.a] = (*count)++;
        }
    } else {
        wasm_free(edges);
        edges = NULL;
    }
    wasm_free(next);
    wasm_free(first);
    return edges;
}
