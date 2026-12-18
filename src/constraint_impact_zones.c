/* Stops the cloth from passing through itself during a substep, whatever
 * self-collision missed. From impact zones
 * (src/physics/impact_zone/, CollisionStep in Entry.cu), after Harmon et al.,
 * "Robust Treatment of Simultaneous Collisions" (2008).
 *
 * At the end of each substep, every vertex and triangle, and every pair of edges, is
 * followed along its straight path from x0 to x. Where the four points become coplanar
 * and touch, the cloth passes through itself: that is an impact. Each impact keeps the
 * two sides on the side they started, a small gap apart, along the normal it had at
 * that moment. All impacts found so far are solved together, moving the vertices as
 * little as possible for their mass, which also moves the cloth around them as one: the
 * impact zones. Then the paths are checked again, and new impacts are added, until none
 * is left.
 *
 * Differences from the original:
 *  - the gap is at most how far apart the two sides started, so that solving an impact
 *    never makes them fly apart. The original uses a fixed gap, and runs once per frame;
 *    here it runs each substep, when a fixed gap becomes a large speed;
 *  - the impacts are solved with Hildreth's method: one impact after another, each
 *    keeping a push that never pulls, until all hold. The original uses an augmented
 *    Lagrangian with gradient descent per zone. Both find the same positions, and
 *    zones need not be found first: impacts that share no vertex don't interact;
 *  - the paths are checked in double precision, and only where the four points really
 *    pass through each other, not where they touch and part;
 *  - if impacts are still found after the last round, the vertices involved stop where
 *    they started the substep, until nothing passes through. The original reports a
 *    failure and moves the body, which stays still here;
 *  - only the cloth against itself. body-contact keeps it out of the body;
 *  - a grid replaces the BVH.
 *
 * Limits: it can only keep cloth from becoming tangled. Cloth that is already tangled
 * stays so, because pulling it out would also cross. Untangling, in self-collision,
 * still works, because it moves the cloth between substeps. */
#include "alloc.h"
#include "edges.h"
#include "vec3.h"

#define ROUNDS 100     /* rounds of checking and solving: MAX_COLLISION_ITERATION */
#define SWEEPS 100     /* passes over the impacts per round */
#define TOUCH 1e-6     /* metres: closer than this, at the moment of coplanarity, is touching */
#define MIN_GAP 1e-5f  /* metres: the smallest gap an impact asks for */
#define SLACK 1e-7f    /* metres: an impact closer than this to its gap is solved */

#define STOPPED                                                                            \
    "impact-zones couldn't solve every impact, and stopped %u vertices where they were to " \
    "keep the cloth from passing through itself. If the cloth looks stuck, turn it off by "  \
    "removing { type: \"impact-zones\" } from the scene's constraints."

enum { GAP, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    /* Metres. How far apart an impact puts the two sides, at most: never further than
     * they were at the start of the substep. */
    [GAP] = {"gap", 1e-3f, 0, 0},
};

typedef struct { double x, y, z; } D3;
typedef struct { Vec3 low, high; } Box;
typedef struct { int32_t x, y, z; } Cell;
typedef struct { Cell cell; uint32_t item; } Entry;

/* Boxes sorted into a hash grid, with cells as large as the largest box. */
typedef struct {
    uint32_t capacity, bucket_count; /* bucket_count is a power of 2 */
    float size;
    const Box *boxes;
    uint32_t *starts; /* where each bucket starts in entries, plus the end */
    Entry *entries;   /* at most 8 for each box */
    uint32_t *stamp;  /* the last query that saw each box */
    uint32_t query;
} Grid;

typedef struct {
    uint32_t vertex[4];
    float weight[4]; /* separation = sum of weight x position */
    Vec3 normal;     /* the separation along it must stay at least gap */
    float gap, lambda;
} Impact;

typedef struct { uint32_t a, b; } Pair;

typedef struct {
    float gap;
    float reach; /* how far a vertex may move before the pairs are listed again */
    uint32_t vertex_count, triangle_count, edge_count;
    const uint32_t *triangles; /* the rest mesh's */
    Edge *edges;
    Box *triangle_boxes, *edge_boxes, *vertex_boxes;
    /* Pairs that may meet: vertex and triangle, then edge and edge from vf_count on.
     * They stay valid while every vertex stays inside its box in vertex_boxes. */
    Pair *pairs;
    uint32_t pair_count, pair_max, vf_count;
    int listed;
    Grid triangle_grid, edge_grid;
    Impact *impacts;
    uint32_t impact_count, impact_max;
    uint8_t *stopped;
    uint32_t stopped_count; /* in this frame */
    int out_of_memory;
} ImpactZones;

/* ---- Grid ---- */

static int grid_init(Grid *g, uint32_t capacity) {
    *g = (Grid){.capacity = capacity, .bucket_count = 1};
    while (g->bucket_count < capacity * 4) g->bucket_count *= 2;
    g->starts = wasm_alloc((g->bucket_count + 1) * sizeof(uint32_t));
    g->entries = wasm_alloc((size_t)capacity * 8 * sizeof(Entry));
    g->stamp = wasm_alloc(capacity * sizeof(uint32_t));
    if (!g->starts || !g->entries || !g->stamp) return 0;
    __builtin_memset(g->stamp, 0, capacity * sizeof(uint32_t));
    return 1;
}

static void grid_free(Grid *g) {
    wasm_free(g->starts);
    wasm_free(g->entries);
    wasm_free(g->stamp);
}

static Cell cell_of(Vec3 p, float size) {
    return (Cell){(int32_t)__builtin_floorf(p.x / size), (int32_t)__builtin_floorf(p.y / size),
                  (int32_t)__builtin_floorf(p.z / size)};
}
static uint32_t bucket_of(const Grid *g, Cell c) {
    uint32_t h = (uint32_t)c.x * 73856093u ^ (uint32_t)c.y * 19349663u ^ (uint32_t)c.z * 83492791u;
    return (h ^ h >> 15) & (g->bucket_count - 1);
}
static int overlap(const Box *a, const Box *b) {
    return a->low.x <= b->high.x && b->low.x <= a->high.x && a->low.y <= b->high.y &&
           b->low.y <= a->high.y && a->low.z <= b->high.z && b->low.z <= a->high.z;
}

/* The cells a stored box covers: at most 2 along each axis, as no box is larger than a
 * cell. The limit only guards against rounding. */
static void stored_range(const Grid *g, const Box *b, Cell *lo, Cell *hi) {
    *lo = cell_of(b->low, g->size), *hi = cell_of(b->high, g->size);
    if (hi->x > lo->x + 1) hi->x = lo->x + 1;
    if (hi->y > lo->y + 1) hi->y = lo->y + 1;
    if (hi->z > lo->z + 1) hi->z = lo->z + 1;
}

static void grid_build(Grid *g, const Box *boxes, uint32_t count) {
    g->boxes = boxes;
    float largest = 0;
    for (uint32_t i = 0; i < count; i++) {
        Vec3 d = vec3_sub(boxes[i].high, boxes[i].low);
        if (d.x > largest) largest = d.x;
        if (d.y > largest) largest = d.y;
        if (d.z > largest) largest = d.z;
    }
    g->size = largest > 1e-6f ? largest * 1.01f : 1e-6f;

    /* Counting sort of the cells each box covers into buckets. */
    __builtin_memset(g->starts, 0, (g->bucket_count + 1) * sizeof(uint32_t));
    for (int pass = 0; pass < 2; pass++) {
        for (uint32_t i = 0; i < count; i++) {
            Cell lo, hi, c;
            stored_range(g, &boxes[i], &lo, &hi);
            for (c.z = lo.z; c.z <= hi.z; c.z++)
                for (c.y = lo.y; c.y <= hi.y; c.y++)
                    for (c.x = lo.x; c.x <= hi.x; c.x++) {
                        uint32_t b = bucket_of(g, c);
                        if (pass == 0) g->starts[b + 1]++;
                        else g->entries[g->starts[b]++] = (Entry){c, i};
                    }
        }
        if (pass == 0)
            for (uint32_t b = 0; b < g->bucket_count; b++) g->starts[b + 1] += g->starts[b];
        else /* filling moved each start to the next one's: shift them back */
            for (uint32_t b = g->bucket_count; b > 0; b--) g->starts[b] = g->starts[b - 1];
    }
    g->starts[0] = 0;
}

/* Calls visit for each stored box that overlaps the box, once each. */
typedef void Visit(ImpactZones *self, uint32_t query, uint32_t item);
static void grid_query(Grid *g, const Box *box, Visit *visit, ImpactZones *self,
                       uint32_t query) {
    if (++g->query == 0) { /* the stamps wrapped around */
        __builtin_memset(g->stamp, 0, g->capacity * sizeof(uint32_t));
        g->query = 1;
    }
    Cell lo = cell_of(box->low, g->size), hi = cell_of(box->high, g->size), c;
    for (c.z = lo.z; c.z <= hi.z; c.z++)
        for (c.y = lo.y; c.y <= hi.y; c.y++)
            for (c.x = lo.x; c.x <= hi.x; c.x++) {
                uint32_t b = bucket_of(g, c);
                for (uint32_t k = g->starts[b]; k < g->starts[b + 1]; k++) {
                    Entry e = g->entries[k];
                    if (e.cell.x != c.x || e.cell.y != c.y || e.cell.z != c.z) continue;
                    if (g->stamp[e.item] == g->query) continue;
                    g->stamp[e.item] = g->query;
                    if (overlap(box, &g->boxes[e.item])) visit(self, query, e.item);
                }
            }
}

/* ---- Exact tests, in double precision ---- */

static D3 d3(Vec3 v) { return (D3){v.x, v.y, v.z}; }
static D3 d_sub(D3 a, D3 b) { return (D3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static D3 d_add(D3 a, D3 b) { return (D3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static D3 d_scale(D3 a, double s) { return (D3){a.x * s, a.y * s, a.z * s}; }
static double d_dot(D3 a, D3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static D3 d_cross(D3 a, D3 b) {
    return (D3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static double d_det(D3 a, D3 b, D3 c) { return d_dot(a, d_cross(b, c)); }
static double clamp01(double v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

/* The closest point of triangle (a, b, c) to p, as weights of a, b and c. Ericson,
 * "Real-Time Collision Detection", 5.1.5. */
static void closest_on_triangle(D3 p, D3 a, D3 b, D3 c, double w[3]) {
    D3 ab = d_sub(b, a), ac = d_sub(c, a), ap = d_sub(p, a);
    double d1 = d_dot(ab, ap), d2 = d_dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) { w[0] = 1, w[1] = 0, w[2] = 0; return; }
    D3 bp = d_sub(p, b);
    double d3_ = d_dot(ab, bp), d4 = d_dot(ac, bp);
    if (d3_ >= 0 && d4 <= d3_) { w[0] = 0, w[1] = 1, w[2] = 0; return; }
    double vc = d1 * d4 - d3_ * d2;
    if (vc <= 0 && d1 >= 0 && d3_ <= 0) {
        double v = d1 / (d1 - d3_);
        w[0] = 1 - v, w[1] = v, w[2] = 0;
        return;
    }
    D3 cp = d_sub(p, c);
    double d5 = d_dot(ab, cp), d6 = d_dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) { w[0] = 0, w[1] = 0, w[2] = 1; return; }
    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) {
        double v = d2 / (d2 - d6);
        w[0] = 1 - v, w[1] = 0, w[2] = v;
        return;
    }
    double va = d3_ * d6 - d5 * d4;
    if (va <= 0 && d4 - d3_ >= 0 && d5 - d6 >= 0) {
        double v = (d4 - d3_) / ((d4 - d3_) + (d5 - d6));
        w[0] = 0, w[1] = 1 - v, w[2] = v;
        return;
    }
    double denom = 1 / (va + vb + vc);
    w[1] = vb * denom, w[2] = vc * denom, w[0] = 1 - w[1] - w[2];
}

/* The closest points of segments p0-p1 and q0-q1, as fractions along each. Ericson,
 * 5.1.9. */
static void closest_on_segments(D3 p0, D3 p1, D3 q0, D3 q1, double *s, double *t) {
    D3 d1 = d_sub(p1, p0), d2 = d_sub(q1, q0), r = d_sub(p0, q0);
    double a = d_dot(d1, d1), e = d_dot(d2, d2), f = d_dot(d2, r);
    if (a <= 0 && e <= 0) { *s = *t = 0; return; }
    if (a <= 0) { *s = 0, *t = clamp01(f / e); return; }
    double c = d_dot(d1, r);
    if (e <= 0) { *t = 0, *s = clamp01(-c / a); return; }
    double b = d_dot(d1, d2), denom = a * e - b * b;
    *s = denom > 0 ? clamp01((b * f - c * e) / denom) : 0;
    *t = (b * *s + f) / e;
    if (*t < 0) *t = 0, *s = clamp01(-c / a);
    else if (*t > 1) *t = 1, *s = clamp01((b - c) / a);
}

/* The four points of a test along their paths: start, and motion over the substep. */
typedef struct { D3 start[4], motion[4]; } Paths;

static D3 at(const Paths *p, int k, double t) {
    return d_add(p->start[k], d_scale(p->motion[k], t));
}

/* det(A, B, C) as a cubic in t, where A, B and C move linearly. */
static void cubic(D3 a, D3 av, D3 b, D3 bv, D3 c, D3 cv, double k[4]) {
    k[0] = d_det(a, b, c);
    k[1] = d_det(av, b, c) + d_det(a, bv, c) + d_det(a, b, cv);
    k[2] = d_det(a, bv, cv) + d_det(av, b, cv) + d_det(av, bv, c);
    k[3] = d_det(av, bv, cv);
}
static double eval(const double k[4], double t) {
    return ((k[3] * t + k[2]) * t + k[1]) * t + k[0];
}

/* The times in [0, 1] where the cubic changes sign, in order, with the value just
 * before each. Returns how many. */
static int sign_changes(const double k[4], double roots[3], double before[3]) {
    /* Split [0, 1] where the cubic turns, so that it is monotonic on each piece. */
    double cut[4] = {0}, a = 3 * k[3], b = 2 * k[2], c = k[1];
    int n = 1;
    if (a != 0) {
        double disc = b * b - 4 * a * c;
        if (disc > 0) {
            double sq = __builtin_sqrt(disc);
            double r1 = (-b - sq) / (2 * a), r2 = (-b + sq) / (2 * a);
            if (r1 > r2) { double t = r1; r1 = r2; r2 = t; }
            if (r1 > 0 && r1 < 1) cut[n++] = r1;
            if (r2 > 0 && r2 < 1) cut[n++] = r2;
        }
    } else if (b != 0) {
        double r = -c / b;
        if (r > 0 && r < 1) cut[n++] = r;
    }
    cut[n] = 1;

    int found = 0;
    for (int i = 0; i < n; i++) {
        double lo = cut[i], hi = cut[i + 1], flo = eval(k, lo), fhi = eval(k, hi);
        if (!(flo * fhi < 0)) continue;
        double start = flo;
        for (int j = 0; j < 60 && hi - lo > 1e-13; j++) {
            double mid = (lo + hi) / 2, fm = eval(k, mid);
            if ((fm < 0) == (flo < 0)) lo = mid, flo = fm;
            else hi = mid;
        }
        roots[found] = (lo + hi) / 2;
        before[found++] = start;
    }
    return found;
}

/* Checks four paths for an impact. vertex_face: point 0 against triangle 1-2-3.
 * Otherwise edge 0-1 against edge 2-3. Fills weights and normal; returns 1 if found. */
static int check(const Paths *p, int vertex_face, double weight[4], D3 *normal) {
    /* The four points are coplanar where det(A, B, C) = 0. With these A, B and C, it
     * is also |B x C| times the separation along the normal B x C. */
    D3 a, av, b, bv, c, cv;
    if (vertex_face) {
        a = d_sub(p->start[0], p->start[1]), av = d_sub(p->motion[0], p->motion[1]);
        b = d_sub(p->start[2], p->start[1]), bv = d_sub(p->motion[2], p->motion[1]);
        c = d_sub(p->start[3], p->start[1]), cv = d_sub(p->motion[3], p->motion[1]);
    } else {
        a = d_sub(p->start[0], p->start[2]), av = d_sub(p->motion[0], p->motion[2]);
        b = d_sub(p->start[1], p->start[0]), bv = d_sub(p->motion[1], p->motion[0]);
        c = d_sub(p->start[3], p->start[2]), cv = d_sub(p->motion[3], p->motion[2]);
    }
    double k[4], roots[3], before[3];
    cubic(a, av, b, bv, c, cv, k);
    int n = sign_changes(k, roots, before);
    for (int i = 0; i < n; i++) {
        double t = roots[i];
        D3 x[4] = {at(p, 0, t), at(p, 1, t), at(p, 2, t), at(p, 3, t)};
        if (vertex_face) {
            double w[3];
            closest_on_triangle(x[0], x[1], x[2], x[3], w);
            weight[0] = 1, weight[1] = -w[0], weight[2] = -w[1], weight[3] = -w[2];
        } else {
            double s, u;
            closest_on_segments(x[0], x[1], x[2], x[3], &s, &u);
            weight[0] = 1 - s, weight[1] = s, weight[2] = -(1 - u), weight[3] = -u;
        }
        D3 sep = {0, 0, 0};
        for (int j = 0; j < 4; j++) sep = d_add(sep, d_scale(x[j], weight[j]));
        if (d_dot(sep, sep) > TOUCH * TOUCH) continue;

        D3 n3 = d_cross(d_add(b, d_scale(bv, t)), d_add(c, d_scale(cv, t)));
        double length = __builtin_sqrt(d_dot(n3, n3));
        if (!(length > 0)) continue;
        /* Point the normal to where the separation was just before. */
        *normal = d_scale(n3, (before[i] > 0 ? 1 : -1) / length);
        return 1;
    }
    return 0;
}

/* ---- Finding impacts ---- */

static void add_impact(ImpactZones *self, Impact impact) {
    if (self->impact_count == self->impact_max) {
        uint32_t max = self->impact_max * 2;
        Impact *more = wasm_alloc(max * sizeof *more);
        if (!more) { self->out_of_memory = 1; return; }
        __builtin_memcpy(more, self->impacts, self->impact_count * sizeof *more);
        wasm_free(self->impacts);
        self->impacts = more;
        self->impact_max = max;
    }
    self->impacts[self->impact_count++] = impact;
}

static void test(ImpactZones *self, const Particles *cloth, const uint32_t v[4],
                 int vertex_face) {
    const Vec3 *x0 = cloth->x0, *x = cloth->x;
    Paths p;
    for (int k = 0; k < 4; k++) {
        p.start[k] = d3(x0[v[k]]);
        p.motion[k] = d_sub(d3(x[v[k]]), p.start[k]);
    }
    double weight[4];
    D3 normal;
    if (!check(&p, vertex_face, weight, &normal)) return;

    Impact impact = {
        .vertex = {v[0], v[1], v[2], v[3]},
        .normal = {(float)normal.x, (float)normal.y, (float)normal.z},
    };
    D3 start = {0, 0, 0};
    for (int k = 0; k < 4; k++) {
        impact.weight[k] = (float)weight[k];
        start = d_add(start, d_scale(p.start[k], weight[k]));
    }
    float started = (float)d_dot(start, normal);
    impact.gap = started < MIN_GAP ? MIN_GAP : started > self->gap ? self->gap : started;
    add_impact(self, impact);
}

static void add_pair(ImpactZones *self, uint32_t a, uint32_t b) {
    if (self->pair_count == self->pair_max) {
        uint32_t max = self->pair_max * 2;
        Pair *more = wasm_alloc(max * sizeof *more);
        if (!more) { self->out_of_memory = 1; return; }
        __builtin_memcpy(more, self->pairs, self->pair_count * sizeof *more);
        wasm_free(self->pairs);
        self->pairs = more;
        self->pair_max = max;
    }
    self->pairs[self->pair_count++] = (Pair){a, b};
}

static void visit_triangle(ImpactZones *self, uint32_t vertex, uint32_t t) {
    const uint32_t *tri = &self->triangles[3 * t];
    if (tri[0] != vertex && tri[1] != vertex && tri[2] != vertex) add_pair(self, vertex, t);
}

static void visit_edge(ImpactZones *self, uint32_t edge, uint32_t other) {
    if (other <= edge) return; /* each pair once */
    Edge e = self->edges[edge], f = self->edges[other];
    if (e.a != f.a && e.a != f.b && e.b != f.a && e.b != f.b) add_pair(self, edge, other);
}

static Box grow(Box b, Vec3 p) {
    if (p.x < b.low.x) b.low.x = p.x;
    if (p.y < b.low.y) b.low.y = p.y;
    if (p.z < b.low.z) b.low.z = p.z;
    if (p.x > b.high.x) b.high.x = p.x;
    if (p.y > b.high.y) b.high.y = p.y;
    if (p.z > b.high.z) b.high.z = p.z;
    return b;
}
static Box join(Box a, Box b) { return grow(grow(a, b.low), b.high); }
static int inside(Box b, Vec3 p) {
    return p.x >= b.low.x && p.x <= b.high.x && p.y >= b.low.y && p.y <= b.high.y &&
           p.z >= b.low.z && p.z <= b.high.z;
}

/* Lists the pairs whose paths may meet while each vertex stays within reach of its
 * current path. */
static void list_pairs(ImpactZones *self, const Particles *cloth) {
    Vec3 pad = {self->reach, self->reach, self->reach};
    for (uint32_t i = 0; i < self->vertex_count; i++) {
        Box b = grow((Box){cloth->x0[i], cloth->x0[i]}, cloth->x[i]);
        self->vertex_boxes[i] = (Box){vec3_sub(b.low, pad), vec3_add(b.high, pad)};
    }
    const Box *vb = self->vertex_boxes;
    for (uint32_t t = 0; t < self->triangle_count; t++) {
        const uint32_t *v = &self->triangles[3 * t];
        self->triangle_boxes[t] = join(join(vb[v[0]], vb[v[1]]), vb[v[2]]);
    }
    for (uint32_t e = 0; e < self->edge_count; e++)
        self->edge_boxes[e] = join(vb[self->edges[e].a], vb[self->edges[e].b]);
    grid_build(&self->triangle_grid, self->triangle_boxes, self->triangle_count);
    grid_build(&self->edge_grid, self->edge_boxes, self->edge_count);

    self->pair_count = 0;
    for (uint32_t i = 0; i < self->vertex_count; i++)
        grid_query(&self->triangle_grid, &vb[i], visit_triangle, self, i);
    self->vf_count = self->pair_count;
    for (uint32_t e = 0; e < self->edge_count; e++)
        grid_query(&self->edge_grid, &self->edge_boxes[e], visit_edge, self, e);
    self->listed = !self->out_of_memory;
}

static Box path_box(const Particles *cloth, const uint32_t *v, int count) {
    Box b = {cloth->x0[v[0]], cloth->x0[v[0]]};
    for (int k = 0; k < count; k++) b = grow(grow(b, cloth->x0[v[k]]), cloth->x[v[k]]);
    /* Touching boxes still count, despite rounding. */
    Vec3 pad = {1e-6f, 1e-6f, 1e-6f};
    return (Box){vec3_sub(b.low, pad), vec3_add(b.high, pad)};
}

/* Adds every impact along the current paths. Returns how many it found. */
static uint32_t find_impacts(ImpactZones *self, const Particles *cloth) {
    for (uint32_t i = 0; self->listed && i < self->vertex_count; i++)
        if (!inside(self->vertex_boxes[i], cloth->x0[i]) ||
            !inside(self->vertex_boxes[i], cloth->x[i]))
            self->listed = 0;
    if (!self->listed) list_pairs(self, cloth);

    uint32_t before = self->impact_count;
    for (uint32_t t = 0; t < self->triangle_count; t++)
        self->triangle_boxes[t] = path_box(cloth, &self->triangles[3 * t], 3);
    for (uint32_t e = 0; e < self->edge_count; e++) {
        const uint32_t v[2] = {self->edges[e].a, self->edges[e].b};
        self->edge_boxes[e] = path_box(cloth, v, 2);
    }
    for (uint32_t i = 0; i < self->vf_count; i++) {
        Pair pair = self->pairs[i];
        Box box = path_box(cloth, &pair.a, 1);
        if (!overlap(&box, &self->triangle_boxes[pair.b])) continue;
        const uint32_t *tri = &self->triangles[3 * pair.b];
        const uint32_t v[4] = {pair.a, tri[0], tri[1], tri[2]};
        test(self, cloth, v, 1);
    }
    for (uint32_t i = self->vf_count; i < self->pair_count; i++) {
        Pair pair = self->pairs[i];
        if (!overlap(&self->edge_boxes[pair.a], &self->edge_boxes[pair.b])) continue;
        Edge e = self->edges[pair.a], f = self->edges[pair.b];
        const uint32_t v[4] = {e.a, e.b, f.a, f.b};
        test(self, cloth, v, 0);
    }
    return self->impact_count - before;
}

/* ---- Solving impacts ---- */

static void solve_impacts(ImpactZones *self, Particles *cloth) {
    Vec3 *x = cloth->x;
    const float *w = cloth->inv_mass;
    for (int sweep = 0; sweep < SWEEPS; sweep++) {
        float worst = 0;
        for (uint32_t i = 0; i < self->impact_count; i++) {
            Impact *im = &self->impacts[i];
            float sum = 0, along = -im->gap;
            for (int k = 0; k < 4; k++) {
                sum += w[im->vertex[k]] * im->weight[k] * im->weight[k];
                along += im->weight[k] * vec3_dot(im->normal, x[im->vertex[k]]);
            }
            if (!(sum > 0)) continue;
            if (-along > worst) worst = -along;
            /* Push apart if too close; let go, never pull, if too far. */
            float delta = -along / sum;
            if (delta < -im->lambda) delta = -im->lambda;
            if (delta == 0) continue;
            im->lambda += delta;
            for (int k = 0; k < 4; k++) {
                uint32_t v = im->vertex[k];
                x[v] = vec3_add(x[v], vec3_scale(im->normal, delta * im->weight[k] * w[v]));
            }
        }
        if (worst < SLACK) break;
    }
}

/* Puts the vertices of every impact back where they started the substep. Returns how
 * many it moved. */
static uint32_t stop(ImpactZones *self, Particles *cloth) {
    uint32_t moved = 0;
    for (uint32_t i = 0; i < self->impact_count; i++)
        for (int k = 0; k < 4; k++) {
            uint32_t v = self->impacts[i].vertex[k];
            Vec3 *x = &cloth->x[v], x0 = cloth->x0[v];
            if (x->x == x0.x && x->y == x0.y && x->z == x0.z) continue;
            *x = x0;
            moved++;
            if (!self->stopped[v]) self->stopped[v] = 1, self->stopped_count++;
        }
    return moved;
}

/* ---- The constraint ---- */

static void destroy(void *data) {
    ImpactZones *self = data;
    wasm_free(self->edges);
    wasm_free(self->triangle_boxes);
    wasm_free(self->edge_boxes);
    wasm_free(self->vertex_boxes);
    wasm_free(self->pairs);
    grid_free(&self->triangle_grid);
    grid_free(&self->edge_grid);
    wasm_free(self->impacts);
    wasm_free(self->stopped);
    wasm_free(self);
}

static void *create(const World *world, const float *values) {
    ImpactZones *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    const Mesh *rest = &world->rest;
    *self = (ImpactZones){
        .gap = values[GAP],
        .vertex_count = rest->vertex_count,
        .triangle_count = rest->triangle_count,
        .triangles = rest->triangles,
        .impact_max = 64,
        .pair_max = 1024,
    };
    self->edges = mesh_edges(rest, &self->edge_count);
    self->triangle_boxes = wasm_alloc(self->triangle_count * sizeof(Box));
    self->edge_boxes = wasm_alloc(self->edge_count * sizeof(Box));
    self->impacts = wasm_alloc(self->impact_max * sizeof(Impact));
    self->vertex_boxes = wasm_alloc(self->vertex_count * sizeof(Box));
    self->pairs = wasm_alloc(self->pair_max * sizeof(Pair));
    self->stopped = wasm_alloc(self->vertex_count);
    int grids = grid_init(&self->triangle_grid, self->triangle_count) &&
                grid_init(&self->edge_grid, self->edge_count);
    if (!self->edges || !self->triangle_boxes || !self->edge_boxes || !self->impacts ||
        !self->vertex_boxes || !self->pairs || !self->stopped || !grids) {
        destroy(self);
        return NULL;
    }
    __builtin_memset(self->stopped, 0, self->vertex_count);
    /* A quarter of the average edge: pairs are listed again every few substeps when
     * the cloth falls fast, and rarely once it rests. */
    float total = 0;
    for (uint32_t e = 0; e < self->edge_count; e++)
        total += vec3_length(vec3_sub(rest->positions[self->edges[e].a],
                                      rest->positions[self->edges[e].b]));
    self->reach = self->edge_count ? total / (float)self->edge_count / 4 : 0;
    return self;
}

static void end(void *data, World *world, const Step *step) {
    ImpactZones *self = data;
    Particles *cloth = &world->cloth;
    self->impact_count = 0;

    int solved = 0;
    for (int round = 0; round < ROUNDS && !self->out_of_memory; round++) {
        if (!find_impacts(self, cloth)) {
            solved = 1;
            break;
        }
        solve_impacts(self, cloth);
    }
    /* Last resort: stop what still passes through, until nothing does. Points that
     * don't move can't pass through each other, so each impact has a vertex that moves,
     * and each pass stops at least one more: this ends. */
    while (!solved) {
        self->impact_count = 0;
        self->out_of_memory = 0;
        if (!find_impacts(self, cloth) || !stop(self, cloth)) break;
    }

    if (step->substep + 1 == step->substeps) {
        if (self->stopped_count) world->warn(STOPPED, self->stopped_count);
        self->stopped_count = 0;
        __builtin_memset(self->stopped, 0, self->vertex_count);
    }
}

const ConstraintType impact_zones_constraint = {
    .name = "impact-zones",
    .params = params,
    .param_count = PARAM_COUNT,
    .create = create,
    .destroy = destroy,
    .end = end,
};
