/* Sharp edges and corners: keeps them out of the cloth. Vertex contacts only keep the
 * cloth's vertices outside the body, so on a coarse cloth a box's edges and corners come
 * up between them. Two more kinds of contact fix that:
 *
 *  - a cloth edge against a sharp edge of the body. 
 *    DCD::EEConstraint (PBDCollision.cu);
 *  - a cloth triangle against a corner of the body. A corner can poke up through the
 *    middle of one triangle without crossing any cloth edge, so edges alone miss it.
 *    
 *
 * Differences from  edge contacts:
 *  - the push uses the average normal of the edge's two faces, not one face's, so cloth
 *    over a sharp rim isn't pushed sideways;
 *  - outside the body, the cloth keeps the gap from the edge itself, which rounds the
 *    cloth over it, instead of a fixed 1 mm along one face's normal;
 *  - friction, and the same gentle recovery as vertex contacts;
 *  - only sharp edges are used: on smooth parts, vertex contacts are enough.
 *
 * Bodies stay still, so the sharp edges and corners are found once, in sharp_new. */
#include "sharp_contact.h"
#include "alloc.h"
#include "angle.h"
#include "edges.h"
#include "vec3.h"

/* An edge is sharp when its two faces meet at more than this angle (30 degrees), on the
 * outside of the body. Its ends are sharp corners. */
#define SHARP_COS 0.866f
/* Cloth further than gap + MARGIN from a sharp edge or corner at the start of a substep
 * is left alone until the next one. In metres. */
#define MARGIN 0.01f
/* Vertices that start too close are pushed out no faster than this, in metres per
 * second, as in body-contact. */
#define RECOVERY_SPEED 1.0f
#define TINY 1e-12f

/* collider: the index of the collider it belongs to. */
typedef struct { Vec3 a, b, normal; uint32_t collider; } SharpEdge;
typedef struct { Vec3 point, normal; uint32_t collider; } Corner;
typedef struct { int32_t x, y, z; } Cell;
typedef struct { Cell cell; uint32_t feature; } Entry;
typedef struct { uint32_t cloth, feature; } Pair;
typedef struct { Pair *items; uint32_t count, max; } Pairs;

struct SharpContact {
    SharpEdge *edges;
    Corner *corners;
    uint32_t edge_count, corner_count;
    float reach, size;     /* how close counts, and the grid's cell size */
    uint32_t bucket_count; /* a power of 2 */
    uint32_t *starts;      /* where each bucket starts in entries, plus the end */
    Entry *entries;        /* cells covered by each edge and corner, by bucket */
    uint32_t *stamp;       /* the last search that found each feature */
    uint32_t search;
    Vec3 low, high;        /* the box being searched, already grown by the reach */
    Edge *cloth_edges;
    uint32_t cloth_edge_count;
    Pairs edge_pairs;      /* cloth edge, sharp edge */
    Pairs corner_pairs;    /* cloth triangle, corner */
};

void sharp_free(SharpContact *self) {
    if (!self) return;
    wasm_free(self->edges);
    wasm_free(self->corners);
    wasm_free(self->starts);
    wasm_free(self->entries);
    wasm_free(self->stamp);
    wasm_free(self->cloth_edges);
    wasm_free(self->edge_pairs.items);
    wasm_free(self->corner_pairs.items);
    wasm_free(self);
}

static Vec3 normalize(Vec3 v) {
    float length = vec3_length(v);
    return length > TINY ? vec3_scale(v, 1 / length) : (Vec3){0, 0, 0};
}
static Vec3 vmin(Vec3 a, Vec3 b) {
    return (Vec3){a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}
static Vec3 vmax(Vec3 a, Vec3 b) {
    return (Vec3){a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}
static Vec3 lerp(Vec3 a, Vec3 b, float t) { return vec3_add(a, vec3_scale(vec3_sub(b, a), t)); }
static Cell cell_of(Vec3 p, float size) {
    return (Cell){(int32_t)__builtin_floorf(p.x / size), (int32_t)__builtin_floorf(p.y / size),
                  (int32_t)__builtin_floorf(p.z / size)};
}
static uint32_t bucket(const SharpContact *self, Cell c) {
    uint32_t h = (uint32_t)c.x * 73856093u ^ (uint32_t)c.y * 19349663u ^ (uint32_t)c.z * 83492791u;
    return (h ^ h >> 15) & (self->bucket_count - 1);
}
#define FOR_CELLS(lo, hi, c)                                                             \
    for (c.z = lo.z; c.z <= hi.z; c.z++)                                                 \
        for (c.y = lo.y; c.y <= hi.y; c.y++)                                             \
            for (c.x = lo.x; c.x <= hi.x; c.x++)

/* Returns 0 if out of memory. */
static int add_pair(Pairs *pairs, Pair pair) {
    if (pairs->count == pairs->max) {
        uint32_t max = pairs->max ? pairs->max * 2 : 256;
        Pair *items = wasm_alloc(max * sizeof *items);
        if (!items) return 0;
        if (pairs->count) __builtin_memcpy(items, pairs->items, pairs->count * sizeof *items);
        wasm_free(pairs->items);
        pairs->items = items, pairs->max = max;
    }
    pairs->items[pairs->count++] = pair;
    return 1;
}

/* ---- Finding the sharp edges and corners ---- */

/* Counts, or with out set, also copies, the sharp edges and corners of one mesh. Returns
 * 0 if out of memory. */
static int find_sharp(const Mesh *mesh, uint32_t collider, SharpEdge *edges_out,
                      Corner *corners_out, uint32_t *edge_count, uint32_t *corner_count) {
    const Vec3 *x = mesh->positions;
    uint32_t count, n = mesh->vertex_count;
    Edge *edges = mesh_edges(mesh, &count);
    Vec3 *normal = wasm_alloc(n * sizeof(Vec3)); /* angle-weighted, at each vertex */
    uint8_t *sharp = wasm_alloc(n);
    int ok = edges && normal && sharp;
    if (ok) {
        __builtin_memset(normal, 0, n * sizeof(Vec3));
        __builtin_memset(sharp, 0, n);
        for (uint32_t t = 0; t < mesh->triangle_count; t++) {
            const uint32_t *v = &mesh->triangles[3 * t];
            Vec3 face = normalize(vec3_cross(vec3_sub(x[v[1]], x[v[0]]), vec3_sub(x[v[2]], x[v[0]])));
            for (int k = 0; k < 3; k++) {
                Vec3 e1 = vec3_sub(x[v[(k + 1) % 3]], x[v[k]]), e2 = vec3_sub(x[v[(k + 2) % 3]], x[v[k]]);
                float angle = angle_of(vec3_length(vec3_cross(e1, e2)), vec3_dot(e1, e2));
                normal[v[k]] = vec3_add(normal[v[k]], vec3_scale(face, angle));
            }
        }
        for (uint32_t i = 0; i < count; i++) {
            Edge e = edges[i];
            if (e.d == NO_VERTEX) continue; /* the rim of an opening */
            Vec3 n1 = normalize(vec3_cross(vec3_sub(x[e.b], x[e.a]), vec3_sub(x[e.c], x[e.a])));
            Vec3 n2 = normalize(vec3_cross(vec3_sub(x[e.d], x[e.a]), vec3_sub(x[e.b], x[e.a])));
            /* Edges don't keep the triangles' order, so orient both normals like the
             * outward normals at the edge's ends. */
            Vec3 out = vec3_add(normal[e.a], normal[e.b]);
            if (vec3_dot(n1, out) < 0) n1 = vec3_scale(n1, -1);
            if (vec3_dot(n2, out) < 0) n2 = vec3_scale(n2, -1);
            /* Convex when the other triangle's far corner is behind this one. */
            int convex = vec3_dot(n1, vec3_sub(x[e.d], x[e.a])) < 0;
            if (!convex || vec3_dot(n1, n2) > SHARP_COS) continue;
            if (edges_out)
                edges_out[*edge_count] = (SharpEdge){x[e.a], x[e.b], normalize(vec3_add(n1, n2)), collider};
            (*edge_count)++;
            sharp[e.a] = sharp[e.b] = 1;
        }
        for (uint32_t v = 0; v < n; v++) {
            if (!sharp[v]) continue;
            if (corners_out) corners_out[*corner_count] = (Corner){x[v], normalize(normal[v]), collider};
            (*corner_count)++;
        }
    }
    wasm_free(edges);
    wasm_free(normal);
    wasm_free(sharp);
    return ok;
}

/* The box of feature f, and how many pieces it is cut into so that each piece's box is
 * no larger than a cell. */
static uint32_t pieces(const SharpContact *self, uint32_t f) {
    if (f >= self->edge_count) return 1;
    float length = vec3_length(vec3_sub(self->edges[f].b, self->edges[f].a));
    return 1 + (uint32_t)(length / self->size);
}
static void piece_box(const SharpContact *self, uint32_t f, uint32_t k, uint32_t count, Vec3 *lo,
                      Vec3 *hi) {
    if (f >= self->edge_count) {
        *lo = *hi = self->corners[f - self->edge_count].point;
        return;
    }
    Vec3 a = lerp(self->edges[f].a, self->edges[f].b, (float)k / (float)count);
    Vec3 b = lerp(self->edges[f].a, self->edges[f].b, (float)(k + 1) / (float)count);
    *lo = vmin(a, b), *hi = vmax(a, b);
}

/* Sorts the cells that each edge and corner covers into buckets. Returns 0 if out of
 * memory. */
static int build_grid(SharpContact *self) {
    uint32_t features = self->edge_count + self->corner_count, total = 0;
    for (uint32_t f = 0; f < features; f++) total += pieces(self, f) * 8;
    self->bucket_count = 1;
    while (self->bucket_count < total) self->bucket_count *= 2;
    self->starts = wasm_alloc((self->bucket_count + 1) * sizeof(uint32_t));
    self->entries = wasm_alloc((total ? total : 1) * sizeof(Entry));
    self->stamp = wasm_alloc((features ? features : 1) * sizeof(uint32_t));
    if (!self->starts || !self->entries || !self->stamp) return 0;
    __builtin_memset(self->stamp, 0, (features ? features : 1) * sizeof(uint32_t));
    __builtin_memset(self->starts, 0, (self->bucket_count + 1) * sizeof(uint32_t));

    /* Counting sort, in two passes over the same cells. Neighbouring pieces can share a
     * cell: the stamp skips repeats when searching. */
    for (int fill = 0; fill < 2; fill++) {
        for (uint32_t f = features; f-- > 0;) {
            uint32_t count = pieces(self, f);
            for (uint32_t k = 0; k < count; k++) {
                Vec3 low, high;
                piece_box(self, f, k, count, &low, &high);
                Cell lo = cell_of(low, self->size), hi = cell_of(high, self->size), c;
                if (hi.x > lo.x + 1) hi.x = lo.x + 1;
                if (hi.y > lo.y + 1) hi.y = lo.y + 1;
                if (hi.z > lo.z + 1) hi.z = lo.z + 1;
                FOR_CELLS(lo, hi, c) {
                    uint32_t b = bucket(self, c);
                    if (fill) self->entries[--self->starts[b]] = (Entry){c, f};
                    else self->starts[b]++;
                }
            }
        }
        if (!fill)
            for (uint32_t b = 1; b <= self->bucket_count; b++) self->starts[b] += self->starts[b - 1];
    }
    return 1;
}

SharpContact *sharp_new(const World *world, float gap) {
    SharpContact *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    *self = (SharpContact){.reach = gap + MARGIN};
    int ok = 1;
    for (uint32_t pass = 0; ok && pass < 2; pass++) {
        if (pass) {
            self->edges = wasm_alloc((self->edge_count ? self->edge_count : 1) * sizeof(SharpEdge));
            self->corners = wasm_alloc((self->corner_count ? self->corner_count : 1) * sizeof(Corner));
            if (!self->edges || !self->corners) { ok = 0; break; }
            self->edge_count = self->corner_count = 0;
        }
        for (uint32_t i = 0; ok && i < world->collider_count; i++) {
            const Collider *c = &world->colliders[i];
            const Mesh *mesh = c->type->surface ? c->type->surface(c->self) : NULL;
            if (mesh)
                ok = find_sharp(mesh, i, self->edges, self->corners, &self->edge_count,
                                &self->corner_count);
        }
    }

    /* Cells as large as the longest cloth edge plus the reach on both sides, so that a
     * search covers few cells. */
    self->cloth_edges = ok ? mesh_edges(&world->rest, &self->cloth_edge_count) : NULL;
    if (!self->cloth_edges) ok = 0;
    float longest = 0;
    for (uint32_t i = 0; ok && i < self->cloth_edge_count; i++) {
        Edge e = self->cloth_edges[i];
        float l = vec3_length(vec3_sub(world->rest.positions[e.a], world->rest.positions[e.b]));
        if (l > longest) longest = l;
    }
    self->size = longest + 2 * self->reach;
    if (ok) ok = build_grid(self);
    if (!ok) {
        sharp_free(self);
        return NULL;
    }
    return self;
}

/* ---- Finding what is close, each substep ---- */

/* The closest points of segments p-q and a-b, as fractions s along p-q and t along a-b.
 * ClosestPtSegmentSegment in Ericson's Real-Time Collision Detection, as in  BasicPrimitiveTests.cu. */
static void closest_points(Vec3 p, Vec3 q, Vec3 a, Vec3 b, float *s_out, float *t_out) {
    Vec3 d1 = vec3_sub(q, p), d2 = vec3_sub(b, a), r = vec3_sub(p, a);
    float aa = vec3_dot(d1, d1), e = vec3_dot(d2, d2), f = vec3_dot(d2, r);
    float s = 0, t = 0;
    if (aa <= TINY && e <= TINY) {
        s = t = 0;
    } else if (aa <= TINY) {
        t = f / e;
    } else {
        float c = vec3_dot(d1, r);
        if (e <= TINY) {
            s = -c / aa;
        } else {
            float bb = vec3_dot(d1, d2), denom = aa * e - bb * bb;
            s = denom > TINY ? (bb * f - c * e) / denom : 0;
            s = s < 0 ? 0 : s > 1 ? 1 : s;
            t = (bb * s + f) / e;
            if (t < 0) t = 0, s = -c / aa;
            else if (t > 1) t = 1, s = (bb - c) / aa;
        }
    }
    *s_out = s < 0 ? 0 : s > 1 ? 1 : s;
    *t_out = t < 0 ? 0 : t > 1 ? 1 : t;
}

static float distance2(Vec3 a, Vec3 b) {
    Vec3 d = vec3_sub(a, b);
    return vec3_dot(d, d);
}

/* Calls back with each feature whose cells meet the box, once each. Returns 0 if a
 * callback ran out of memory. */
typedef int (*Visit)(SharpContact *self, const World *world, uint32_t cloth, uint32_t feature);
static int search(SharpContact *self, const World *world, Vec3 low, Vec3 high, uint32_t cloth,
                  Visit visit) {
    Vec3 r = {self->reach, self->reach, self->reach};
    self->low = vec3_sub(low, r), self->high = vec3_add(high, r);
    Cell lo = cell_of(self->low, self->size), hi = cell_of(self->high, self->size), c;
    self->search++;
    FOR_CELLS(lo, hi, c) {
        uint32_t b = bucket(self, c);
        for (uint32_t s = self->starts[b]; s < self->starts[b + 1]; s++) {
            const Entry *e = &self->entries[s];
            if (e->cell.x != c.x || e->cell.y != c.y || e->cell.z != c.z) continue;
            if (self->stamp[e->feature] == self->search) continue;
            self->stamp[e->feature] = self->search;
            if (!visit(self, world, cloth, e->feature)) return 0;
        }
    }
    return 1;
}

static int visit_edge(SharpContact *self, const World *world, uint32_t cloth, uint32_t f) {
    if (f >= self->edge_count) return 1;
    Edge e = self->cloth_edges[cloth];
    const SharpEdge *sharp = &self->edges[f];
    Vec3 p = world->cloth.x[e.a], q = world->cloth.x[e.b];
    float s, t;
    closest_points(p, q, sharp->a, sharp->b, &s, &t);
    if (distance2(lerp(p, q, s), lerp(sharp->a, sharp->b, t)) > self->reach * self->reach) return 1;
    return add_pair(&self->edge_pairs, (Pair){cloth, f});
}

static int visit_corner(SharpContact *self, const World *world, uint32_t cloth, uint32_t f) {
    (void)world;
    if (f < self->edge_count) return 1;
    Vec3 point = self->corners[f - self->edge_count].point;
    if (point.x < self->low.x || point.y < self->low.y || point.z < self->low.z ||
        point.x > self->high.x || point.y > self->high.y || point.z > self->high.z)
        return 1;
    return add_pair(&self->corner_pairs, (Pair){cloth, f - self->edge_count});
}

void sharp_begin(SharpContact *self, const World *world) {
    const Vec3 *x = world->cloth.x;
    self->edge_pairs.count = self->corner_pairs.count = 0;
    if (!self->edge_count) return; /* corners come from sharp edges */
    for (uint32_t i = 0; i < self->cloth_edge_count; i++) {
        Edge e = self->cloth_edges[i];
        if (!search(self, world, vmin(x[e.a], x[e.b]), vmax(x[e.a], x[e.b]), i, visit_edge)) return;
    }
    for (uint32_t t = 0; t < world->rest.triangle_count; t++) {
        const uint32_t *v = &world->rest.triangles[3 * t];
        Vec3 lo = vmin(vmin(x[v[0]], x[v[1]]), x[v[2]]), hi = vmax(vmax(x[v[0]], x[v[1]]), x[v[2]]);
        if (!search(self, world, lo, hi, t, visit_corner)) return;
    }
}

/* ---- Pushing the cloth out, each iteration ---- */

/* Moves a point of the cloth that is a weighted sum of up to 3 vertices, by moving each
 * vertex in proportion to its weight and inverse mass. */
static void move_point(Particles *p, const uint32_t *v, const float *weight, int count, Vec3 change) {
    float total = 0;
    for (int k = 0; k < count; k++) total += weight[k] * weight[k] * p->inv_mass[v[k]];
    if (total <= TINY) return;
    for (int k = 0; k < count; k++) {
        float share = weight[k] * p->inv_mass[v[k]] / total;
        p->x[v[k]] = vec3_add(p->x[v[k]], vec3_scale(change, share));
    }
}

static Vec3 point_of(const Vec3 *x, const uint32_t *v, const float *weight, int count) {
    Vec3 sum = {0, 0, 0};
    for (int k = 0; k < count; k++) sum = vec3_add(sum, vec3_scale(x[v[k]], weight[k]));
    return sum;
}

/* 1 if the point is inside the collider, as its nearest surface says. Behind a sharp
 * edge or corner isn't always inside: near a thin part of the body, it can be outside
 * on the other side, and pulling the cloth through would be wrong. */
static int inside(const World *world, uint32_t collider, Vec3 point, float depth) {
    const Collider *c = &world->colliders[collider];
    Hit hit;
    return c->type->nearest(c->self, point, depth, &hit) && hit.distance < 0;
}

/* Pushes the cloth point along normal until it is target away from the body point,
 * then applies friction against its sliding during the substep. distance and start are
 * its current distance and the one at the start of the substep, along normal. */
static void push(Particles *p, const uint32_t *v, const float *weight, int count, Vec3 normal,
                 float distance, float start, float gap, float friction, float dt) {
    float target = start + RECOVERY_SPEED * dt;
    if (target > gap) target = gap;
    float amount = target - distance;
    if (amount <= 0) return;
    Vec3 before = point_of(p->x0, v, weight, count);
    move_point(p, v, weight, count, vec3_scale(normal, amount));

    Vec3 moved = vec3_sub(point_of(p->x, v, weight, count), before);
    Vec3 sliding = vec3_sub(moved, vec3_scale(normal, vec3_dot(moved, normal)));
    float length = vec3_length(sliding), limit = friction * amount;
    if (length > 0)
        move_point(p, v, weight, count, vec3_scale(sliding, -(limit < length ? limit / length : 1)));
}

static void solve_edge(const SharpContact *self, const World *world, Particles *p, Pair pair,
                       float gap, float friction, float depth, float dt) {
    Edge e = self->cloth_edges[pair.cloth];
    const SharpEdge *sharp = &self->edges[pair.feature];
    float s, t;
    closest_points(p->x[e.a], p->x[e.b], sharp->a, sharp->b, &s, &t);
    Vec3 on_body = lerp(sharp->a, sharp->b, t);
    Vec3 on_cloth = lerp(p->x[e.a], p->x[e.b], s), apart = vec3_sub(on_cloth, on_body);
    float along = vec3_dot(apart, sharp->normal);
    if (along < -depth) return; /* too deep to tell which way is out */
    if (along < 0 && !inside(world, sharp->collider, on_cloth, depth)) return;

    /* Outside, keep the gap from the edge itself; through the body, push along the
     * edge's normal. */
    Vec3 normal = sharp->normal;
    float distance = along, length = vec3_length(apart);
    if (along > 0 && length > TINY) normal = vec3_scale(apart, 1 / length), distance = length;
    float start = vec3_dot(vec3_sub(lerp(p->x0[e.a], p->x0[e.b], s), on_body), normal);
    uint32_t v[2] = {e.a, e.b};
    float weight[2] = {1 - s, s};
    push(p, v, weight, 2, normal, distance, start, gap, friction, dt);
}

static void solve_corner(const SharpContact *self, const World *world, Particles *p,
                         const uint32_t *triangles, Pair pair, float gap, float friction,
                         float depth, float dt) {
    const uint32_t *v = &triangles[3 * pair.cloth];
    const Corner *corner = &self->corners[pair.feature];
    Vec3 a = p->x[v[0]], e1 = vec3_sub(p->x[v[1]], a), e2 = vec3_sub(p->x[v[2]], a);

    /* Where the line through the corner, along its normal, meets the triangle. */
    Vec3 n = corner->normal, h = vec3_cross(n, e2);
    float det = vec3_dot(e1, h);
    Vec3 face = normalize(vec3_cross(e1, e2));
    if (__builtin_fabsf(vec3_dot(face, n)) < 0.2f || det == 0) return; /* nearly edge-on */
    Vec3 s = vec3_sub(corner->point, a), k = vec3_cross(s, e1);
    float u = vec3_dot(s, h) / det, w = vec3_dot(n, k) / det, along = vec3_dot(e2, k) / det;
    if (u < 0 || w < 0 || u + w > 1) return; /* another triangle's job */
    if (along < -depth || along > self->reach) return;
    if (along < 0 && !inside(world, corner->collider, vec3_add(corner->point, vec3_scale(n, along)), depth))
        return;

    float weight[3] = {1 - u - w, u, w};
    float start = vec3_dot(vec3_sub(point_of(p->x0, v, weight, 3), corner->point), n);
    push(p, v, weight, 3, n, along, start, gap, friction, dt);
}

void sharp_solve(const SharpContact *self, World *world, float gap, float friction, float depth,
                 float dt) {
    Particles *p = &world->cloth;
    for (uint32_t i = 0; i < self->edge_pairs.count; i++)
        solve_edge(self, world, p, self->edge_pairs.items[i], gap, friction, depth, dt);
    for (uint32_t i = 0; i < self->corner_pairs.count; i++)
        solve_corner(self, world, p, world->rest.triangles, self->corner_pairs.items[i], gap,
                     friction, depth, dt);
}
