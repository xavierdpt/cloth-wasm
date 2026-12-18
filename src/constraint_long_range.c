/* Long-range attachments: no vertex gets further from a pin than the shortest path
 * between them along the cloth, times a small allowance. Hanging cloth then stretches
 * much less, because a pin holds every vertex directly instead of through a chain of
 * edges that the solver can only tighten a little per iteration.
 *
 * From SolveGeodesicLRA_Kernel (LongRangeAttachments.cu), with the
 * shortest paths of Geodesic.cpp (Dijkstra along edges, in the starting shape). The
 * Euclidean variant is left out: its call is commented out in the original.
 *
 * Pins never move, so the limits are worked out once, in create. Cost and memory grow
 * with pins x vertices: two pinned corners of a 101x101 cloth make 20,000 pairs, but a
 * whole pinned edge makes a million. */
#include "alloc.h"
#include "edges.h"
#include "vec3.h"

enum { STRETCH, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    /* How far a vertex may get from a pin, as a multiple of the shortest path between
     * them along the cloth. Scenes use 1.1. */
    [STRETCH] = {"stretch", 1.1f, 1, 0},
};

typedef struct { uint32_t pin, vertex; float limit; } Pair;

typedef struct {
    uint32_t count;
    Pair *pairs;
} LongRange;

static void destroy(void *data) {
    LongRange *self = data;
    wasm_free(self->pairs);
    wasm_free(self);
}

/* The mesh's edges, as lists of neighbours for each vertex. */
typedef struct {
    uint32_t *start;   /* where each vertex's neighbours start, plus the end */
    uint32_t *next;    /* the neighbours */
    float *length;     /* the length of the edge to each one */
} Graph;

typedef struct { float distance; uint32_t vertex; } Entry;

/* A binary heap of vertices to visit, closest first. A vertex can be in it more than
 * once; the extra copies are skipped when they come out. */
typedef struct { Entry *entries; uint32_t count; } Heap;

static void heap_push(Heap *heap, Entry entry) {
    uint32_t i = heap->count++;
    while (i > 0 && heap->entries[(i - 1) / 2].distance > entry.distance) {
        heap->entries[i] = heap->entries[(i - 1) / 2];
        i = (i - 1) / 2;
    }
    heap->entries[i] = entry;
}

static Entry heap_pop(Heap *heap) {
    Entry top = heap->entries[0], last = heap->entries[--heap->count];
    uint32_t i = 0;
    for (;;) {
        uint32_t child = 2 * i + 1;
        if (child >= heap->count) break;
        if (child + 1 < heap->count &&
            heap->entries[child + 1].distance < heap->entries[child].distance)
            child++;
        if (heap->entries[child].distance >= last.distance) break;
        heap->entries[i] = heap->entries[child];
        i = child;
    }
    if (heap->count) heap->entries[i] = last;
    return top;
}

/* Fills distance with the shortest path from source to every vertex, or a negative
 * number for vertices it can't reach. heap has room for every edge twice, plus one. */
static void shortest_paths(const Graph *graph, uint32_t n, uint32_t source, float *distance,
                           Heap *heap) {
    for (uint32_t v = 0; v < n; v++) distance[v] = -1;
    distance[source] = 0;
    heap->count = 0;
    heap_push(heap, (Entry){0, source});
    while (heap->count) {
        Entry e = heap_pop(heap);
        if (e.distance > distance[e.vertex]) continue; /* an older, longer copy */
        for (uint32_t k = graph->start[e.vertex]; k < graph->start[e.vertex + 1]; k++) {
            uint32_t v = graph->next[k];
            float d = e.distance + graph->length[k];
            if (distance[v] < 0 || d < distance[v]) {
                distance[v] = d;
                heap_push(heap, (Entry){d, v});
            }
        }
    }
}

/* Returns 0 if out of memory. */
static int add_pairs(LongRange *self, const World *world, const Edge *edges, uint32_t edge_count,
                     float stretch) {
    uint32_t n = world->cloth.count, pins = 0;
    const float *inv_mass = world->cloth.inv_mass;
    const Vec3 *x = world->rest.positions;
    for (uint32_t v = 0; v < n; v++) pins += inv_mass[v] <= 0;
    if (!pins || !edge_count) return 1;

    Graph graph = {
        .start = wasm_alloc((n + 1) * sizeof(uint32_t)),
        .next = wasm_alloc(edge_count * 2 * sizeof(uint32_t)),
        .length = wasm_alloc(edge_count * 2 * sizeof(float)),
    };
    Heap heap = {.entries = wasm_alloc((edge_count * 2 + 1) * sizeof(Entry))};
    float *distance = wasm_alloc(n * sizeof(float));
    int ok = graph.start && graph.next && graph.length && heap.entries && distance;

    if (ok) {
        /* Count each vertex's neighbours, then place them, with a counting sort. */
        __builtin_memset(graph.start, 0, (n + 1) * sizeof(uint32_t));
        for (uint32_t i = 0; i < edge_count; i++) graph.start[edges[i].a]++, graph.start[edges[i].b]++;
        for (uint32_t v = 1; v <= n; v++) graph.start[v] += graph.start[v - 1];
        for (uint32_t i = edge_count; i-- > 0;) {
            Edge e = edges[i];
            float length = vec3_length(vec3_sub(x[e.a], x[e.b]));
            uint32_t ka = --graph.start[e.a], kb = --graph.start[e.b];
            graph.next[ka] = e.b, graph.length[ka] = length;
            graph.next[kb] = e.a, graph.length[kb] = length;
        }

        /* One pair for each free vertex that each pin can reach. */
        uint32_t max = 0;
        for (uint32_t pin = 0; ok && pin < n; pin++) {
            if (inv_mass[pin] > 0) continue;
            shortest_paths(&graph, n, pin, distance, &heap);
            for (uint32_t v = 0; v < n; v++) {
                if (inv_mass[v] <= 0 || distance[v] < 0) continue;
                if (self->count == max) {
                    uint32_t bigger = max ? max * 2 : n;
                    Pair *pairs = wasm_alloc(bigger * sizeof(Pair));
                    if (!pairs) { ok = 0; break; }
                    if (self->count) __builtin_memcpy(pairs, self->pairs, self->count * sizeof(Pair));
                    wasm_free(self->pairs);
                    self->pairs = pairs, max = bigger;
                }
                self->pairs[self->count++] = (Pair){pin, v, distance[v] * stretch};
            }
        }
    }
    wasm_free(graph.start);
    wasm_free(graph.next);
    wasm_free(graph.length);
    wasm_free(heap.entries);
    wasm_free(distance);
    return ok;
}

static void *create(const World *world, const float *values) {
    LongRange *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    *self = (LongRange){0};
    uint32_t edge_count;
    Edge *edges = mesh_edges(&world->rest, &edge_count);
    int ok = edges && add_pairs(self, world, edges, edge_count, values[STRETCH]);
    wasm_free(edges);
    if (!ok) {
        destroy(self);
        return NULL;
    }
    return self;
}

/* Pulls each vertex that is too far from a pin straight back onto its limit. */
static void solve(void *data, World *world, const Step *step) {
    const LongRange *self = data;
    Vec3 *x = world->cloth.x;
    (void)step;
    for (uint32_t i = 0; i < self->count; i++) {
        Pair p = self->pairs[i];
        Vec3 diff = vec3_sub(x[p.vertex], x[p.pin]);
        float length = vec3_length(diff);
        if (length > p.limit) x[p.vertex] = vec3_add(x[p.pin], vec3_scale(diff, p.limit / length));
    }
}

const ConstraintType long_range_constraint = {
    .name = "long-range",
    .params = params,
    .param_count = PARAM_COUNT,
    .create = create,
    .destroy = destroy,
    .solve = solve,
};
