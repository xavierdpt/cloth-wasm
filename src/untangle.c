/* Untangling: pulls apart cloth that already passes through itself. From
 * intersection contour minimization (src/physics/icm/), the
 * "global" version that GIADetangleStep (ClothSolverBase.cpp) uses.
 *
 * Each crossing is an edge passing through a triangle. Each one gives a direction that
 * shortens the line where the two layers meet. Crossings that are linked through the
 * vertices around them form one tangle, and every crossing in a tangle uses the sum of
 * its directions, so that the whole tangle moves the same way. The edge moves along
 * that direction and the triangle the opposite way, by a small capped step, until no
 * crossing is left or the iterations run out.
 *
 * Differences from the original:
 *  - candidate pairs come from a grid instead of a BVH, and are found again at every
 *    iteration, so tangles are never out of date;
 *  - tangles are found with a union-find on vertices instead of a flood fill on one GPU
 *    thread with a fixed stack of 1024 faces;
 *  - the original drops a term of the direction whenever the edge points away from the
 *    triangle's normal (EvalGradient tests E.N < EPSILON); here the test is on |E.N|;
 *  - finding and measuring crossings use the same test. The original finds them in
 *    both directions along the edge but measures them in only one.
 *  - moves don't become speed, because this solver derives speed from what changed.
 *
 * It runs once per frame, not once per substep as in the original, to keep its cost
 * low when the cloth isn't tangled: one search for crossings per frame.
 *
 * Limits, measured in docs/after_mvp.md: it can only shorten a closed loop, such as a
 * bump poking through a layer. A cut that runs off the cloth's border can't be
 * shortened by small moves, so it stays. Cloth whose rest shape is tangled jitters,
 * because the other constraints pull it back through every frame. */
#include "untangle.h"
#include "alloc.h"
#include "edges.h"
#include "vec3.h"

/* Defaults (icm_h0, icm_g0 in Common.hpp, and 100 iterations): a vertex moves
 * at most STEP metres per iteration, and a tangle whose summed direction is much
 * shorter than SOFTNESS moves proportionally less. */
#define STEP 1e-4f
#define SOFTNESS 10.5f
#define ITERATIONS 100
#define TINY 1e-12f

typedef struct { int32_t x, y, z; } Cell;
typedef struct { Cell cell; uint32_t triangle; } Entry;
typedef struct { uint32_t edge, triangle; Vec3 direction; } Crossing;

struct Untangle {
    Edge *edges;
    uint32_t edge_count, triangle_count, vertex_count;
    Vec3 *low, *high;      /* each triangle's bounding box */
    uint32_t bucket_count; /* a power of 2 */
    uint32_t *starts;      /* where each bucket starts in entries, plus the end */
    Entry *entries;        /* the cells that each triangle's box covers, by bucket */
    Crossing *crossings;
    uint32_t crossing_count, crossing_max;
    uint32_t *parent;      /* union-find over vertices */
    Vec3 *sum;             /* each tangle's direction, at its root vertex */
    Vec3 *push;            /* each vertex's move for this iteration */
};

void untangle_free(Untangle *self) {
    if (!self) return;
    wasm_free(self->edges);
    wasm_free(self->low);
    wasm_free(self->high);
    wasm_free(self->starts);
    wasm_free(self->entries);
    wasm_free(self->crossings);
    wasm_free(self->parent);
    wasm_free(self->sum);
    wasm_free(self->push);
    wasm_free(self);
}

Untangle *untangle_new(const Mesh *rest) {
    Untangle *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    uint32_t t = rest->triangle_count, n = rest->vertex_count;
    *self = (Untangle){
        .triangle_count = t,
        .vertex_count = n,
        .bucket_count = 1,
        .crossing_max = 64,
    };
    while (self->bucket_count < t * 4) self->bucket_count *= 2;
    self->edges = mesh_edges(rest, &self->edge_count);
    self->low = wasm_alloc(t * sizeof(Vec3));
    self->high = wasm_alloc(t * sizeof(Vec3));
    self->starts = wasm_alloc((self->bucket_count + 1) * sizeof(uint32_t));
    /* A triangle's box covers at most 8 cells: see cell_range. */
    self->entries = wasm_alloc((size_t)t * 8 * sizeof(Entry));
    self->crossings = wasm_alloc(self->crossing_max * sizeof(Crossing));
    self->parent = wasm_alloc(n * sizeof(uint32_t));
    self->sum = wasm_alloc(n * sizeof(Vec3));
    self->push = wasm_alloc(n * sizeof(Vec3));
    if (!self->edges || !self->low || !self->high || !self->starts || !self->entries ||
        !self->crossings || !self->parent || !self->sum || !self->push) {
        untangle_free(self);
        return NULL;
    }
    __builtin_memset(self->push, 0, n * sizeof(Vec3));
    return self;
}

static Vec3 vmin(Vec3 a, Vec3 b) {
    return (Vec3){a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}
static Vec3 vmax(Vec3 a, Vec3 b) {
    return (Vec3){a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}
static Cell cell_of(Vec3 p, float size) {
    return (Cell){(int32_t)__builtin_floorf(p.x / size), (int32_t)__builtin_floorf(p.y / size),
                  (int32_t)__builtin_floorf(p.z / size)};
}
static int same_cell(Cell a, Cell b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
static uint32_t bucket(const Untangle *self, Cell c) {
    uint32_t h = (uint32_t)c.x * 73856093u ^ (uint32_t)c.y * 19349663u ^ (uint32_t)c.z * 83492791u;
    return (h ^ h >> 15) & (self->bucket_count - 1);
}
static Vec3 normalize(Vec3 v) {
    float length = vec3_length(v);
    return length > TINY ? vec3_scale(v, 1 / length) : (Vec3){0, 0, 0};
}

/* The cells that the box from low to high covers. No box is larger than a cell, so it
 * covers at most 2 along each axis; the limit only guards against rounding. */
static void cell_range(Vec3 low, Vec3 high, float size, Cell *lo, Cell *hi) {
    *lo = cell_of(low, size), *hi = cell_of(high, size);
    if (hi->x > lo->x + 1) hi->x = lo->x + 1;
    if (hi->y > lo->y + 1) hi->y = lo->y + 1;
    if (hi->z > lo->z + 1) hi->z = lo->z + 1;
}
#define FOR_CELLS(lo, hi, c)                                                             \
    for (c.z = lo.z; c.z <= hi.z; c.z++)                                                 \
        for (c.y = lo.y; c.y <= hi.y; c.y++)                                             \
            for (c.x = lo.x; c.x <= hi.x; c.x++)

/* 1 if the open segment from p to q passes through the inside of triangle (a, b, c). */
static int crosses(Vec3 p, Vec3 q, Vec3 a, Vec3 b, Vec3 c) {
    Vec3 along = vec3_sub(q, p), e1 = vec3_sub(b, a), e2 = vec3_sub(c, a);
    Vec3 h = vec3_cross(along, e2);
    float det = vec3_dot(e1, h);
    if (det == 0) return 0;
    Vec3 s = vec3_sub(p, a), k = vec3_cross(s, e1);
    float u = vec3_dot(s, h) / det, v = vec3_dot(along, k) / det, w = vec3_dot(e2, k) / det;
    return u > 0 && v > 0 && u + v < 1 && w > 0 && w < 1;
}

/* The direction in which moving the edge shortens the line where it meets the
 * triangle, averaged over the triangles on each side of the edge. EvalGradient and
 * CheckEFPairGIA in IntersectionContourMinimization.cu. */
static Vec3 direction(const Vec3 *x, const Edge *edge, Vec3 normal) {
    Vec3 a = x[edge->a], b = x[edge->b];
    Vec3 e = normalize(vec3_sub(b, a)), total = {0, 0, 0};
    uint32_t count = 0;
    for (int side = 0; side < 2; side++) {
        uint32_t opposite = side ? edge->d : edge->c;
        if (opposite == NO_VERTEX) continue;
        Vec3 inside = vec3_sub(x[opposite], a);
        Vec3 r = normalize(vec3_cross(normal, vec3_cross(vec3_sub(b, a), inside)));
        if (vec3_dot(r, r) == 0) continue; /* the two triangles are parallel */
        inside = vec3_sub(inside, vec3_scale(e, vec3_dot(inside, e)));
        if (vec3_dot(r, inside) < 0) r = vec3_scale(r, -1);
        float en = vec3_dot(e, normal);
        float k = __builtin_fabsf(en) < 1e-6f ? 0 : 2 * vec3_dot(e, r) / en;
        total = vec3_add(total, vec3_sub(r, vec3_scale(normal, k)));
        count++;
    }
    return count ? vec3_scale(total, 1 / (float)count) : total;
}

/* Returns 0 if out of memory. */
static int add_crossing(Untangle *self, Crossing crossing) {
    if (self->crossing_count == self->crossing_max) {
        Crossing *more = wasm_alloc(self->crossing_max * 2 * sizeof *more);
        if (!more) return 0;
        __builtin_memcpy(more, self->crossings, self->crossing_count * sizeof *more);
        wasm_free(self->crossings);
        self->crossings = more;
        self->crossing_max *= 2;
    }
    self->crossings[self->crossing_count++] = crossing;
    return 1;
}

/* Lists every crossing in self->crossings. */
static void find_crossings(Untangle *self, const Vec3 *x, const uint32_t *triangles) {
    self->crossing_count = 0;

    /* Cells slightly larger than the longest edge, so that no box spans more than 2. */
    float longest = 0;
    for (uint32_t i = 0; i < self->edge_count; i++) {
        Vec3 d = vec3_sub(x[self->edges[i].a], x[self->edges[i].b]);
        float l = vec3_dot(d, d);
        if (l > longest) longest = l;
    }
    float size = __builtin_sqrtf(longest) * 1.01f;
    if (!(size > 0)) return;

    /* Sort the cells that each triangle covers into buckets, with a counting sort. */
    __builtin_memset(self->starts, 0, (self->bucket_count + 1) * sizeof(uint32_t));
    Cell lo, hi, c;
    for (uint32_t t = 0; t < self->triangle_count; t++) {
        const uint32_t *v = &triangles[3 * t];
        self->low[t] = vmin(vmin(x[v[0]], x[v[1]]), x[v[2]]);
        self->high[t] = vmax(vmax(x[v[0]], x[v[1]]), x[v[2]]);
        cell_range(self->low[t], self->high[t], size, &lo, &hi);
        FOR_CELLS(lo, hi, c) self->starts[bucket(self, c)]++;
    }
    for (uint32_t b = 1; b <= self->bucket_count; b++) self->starts[b] += self->starts[b - 1];
    for (uint32_t t = self->triangle_count; t-- > 0;) {
        cell_range(self->low[t], self->high[t], size, &lo, &hi);
        FOR_CELLS(lo, hi, c) self->entries[--self->starts[bucket(self, c)]] = (Entry){c, t};
    }

    for (uint32_t i = 0; i < self->edge_count; i++) {
        const Edge *edge = &self->edges[i];
        Vec3 p = x[edge->a], q = x[edge->b];
        Vec3 low = vmin(p, q), high = vmax(p, q);
        cell_range(low, high, size, &lo, &hi);
        FOR_CELLS(lo, hi, c) {
            uint32_t b = bucket(self, c);
            for (uint32_t s = self->starts[b]; s < self->starts[b + 1]; s++) {
                const Entry *entry = &self->entries[s];
                uint32_t t = entry->triangle;
                if (!same_cell(entry->cell, c)) continue; /* cells can share a bucket */
                Vec3 lo = vmax(low, self->low[t]), hi = vmin(high, self->high[t]);
                if (lo.x > hi.x || lo.y > hi.y || lo.z > hi.z) continue;
                /* A pair can share several cells: keep it in only one. */
                if (!same_cell(cell_of(lo, size), c)) continue;
                const uint32_t *v = &triangles[3 * t];
                if (v[0] == edge->a || v[1] == edge->a || v[2] == edge->a ||
                    v[0] == edge->b || v[1] == edge->b || v[2] == edge->b)
                    continue;
                if (!crosses(p, q, x[v[0]], x[v[1]], x[v[2]])) continue;
                Vec3 normal = normalize(vec3_cross(vec3_sub(x[v[1]], x[v[0]]),
                                                   vec3_sub(x[v[2]], x[v[0]])));
                if (vec3_dot(normal, normal) == 0) continue;
                if (!add_crossing(self, (Crossing){i, t, direction(x, edge, normal)})) return;
            }
        }
    }
}

static uint32_t root(uint32_t *parent, uint32_t v) {
    while (parent[v] != v) v = parent[v] = parent[parent[v]];
    return v;
}
static void join(uint32_t *parent, uint32_t a, uint32_t b) {
    if (b == NO_VERTEX) return;
    a = root(parent, a), b = root(parent, b);
    if (a != b) parent[a < b ? b : a] = a < b ? a : b; /* deterministic */
}

/* One step along each tangle's summed direction. In the original, this is
 * UpdateGradientGIA, then ApplyImpulse (IntersectionContourMinimization.cu). */
static void move(Untangle *self, Particles *cloth, const uint32_t *triangles) {
    uint32_t *parent = self->parent;
    for (uint32_t v = 0; v < self->vertex_count; v++) parent[v] = v;
    for (uint32_t i = 0; i < self->crossing_count; i++) {
        const Edge *e = &self->edges[self->crossings[i].edge];
        join(parent, e->a, e->b);
        join(parent, e->a, e->c);
        join(parent, e->a, e->d);
    }
    for (uint32_t i = 0; i < self->crossing_count; i++)
        self->sum[root(parent, self->edges[self->crossings[i].edge].a)] = (Vec3){0, 0, 0};
    for (uint32_t i = 0; i < self->crossing_count; i++) {
        uint32_t r = root(parent, self->edges[self->crossings[i].edge].a);
        self->sum[r] = vec3_add(self->sum[r], self->crossings[i].direction);
    }

    for (uint32_t i = 0; i < self->crossing_count; i++) {
        const Crossing *c = &self->crossings[i];
        const Edge *e = &self->edges[c->edge];
        Vec3 g = self->sum[root(parent, e->a)];
        const uint32_t *v = &triangles[3 * c->triangle];
        self->push[e->a] = vec3_add(self->push[e->a], g);
        self->push[e->b] = vec3_add(self->push[e->b], g);
        for (int k = 0; k < 3; k++) self->push[v[k]] = vec3_sub(self->push[v[k]], g);
    }

    for (uint32_t i = 0; i < self->crossing_count; i++) {
        const Edge *e = &self->edges[self->crossings[i].edge];
        const uint32_t *t = &triangles[3 * self->crossings[i].triangle];
        uint32_t touched[5] = {e->a, e->b, t[0], t[1], t[2]};
        for (int k = 0; k < 5; k++) {
            uint32_t v = touched[k];
            Vec3 g = self->push[v];
            self->push[v] = (Vec3){0, 0, 0}; /* so that each vertex moves once */
            float length = vec3_length(g);
            if (length <= TINY || cloth->inv_mass[v] <= 0) continue;
            float step = STEP / __builtin_sqrtf(length * length + SOFTNESS * SOFTNESS);
            Vec3 change = vec3_scale(g, step);
            cloth->x[v] = vec3_add(cloth->x[v], change);
            cloth->x0[v] = vec3_add(cloth->x0[v], change);
        }
    }
}

uint32_t untangle(Untangle *self, Particles *cloth, const Mesh *rest, uint32_t *left) {
    find_crossings(self, cloth->x, rest->triangles);
    uint32_t found = self->crossing_count;
    for (int i = 0; i < ITERATIONS && self->crossing_count; i++) {
        move(self, cloth, rest->triangles);
        find_crossings(self, cloth->x, rest->triangles);
    }
    *left = self->crossing_count;
    return found;
}
