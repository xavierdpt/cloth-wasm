/* Keeps the cloth from passing through itself, by treating vertices as small balls that
 * can't overlap, with friction. Replaces SpatialHashGPU.cu and
 * CollideParticles_Kernel (ClothSolverHelper.cu). At the end of each frame, it also
 * untangles places where the cloth got through anyway: see untangle.c. */
#include "alloc.h"
#include "edges.h"
#include "untangle.h"
#include "vec3.h"

enum { THICKNESS, FRICTION, UNTANGLE, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    /* Distance to keep between vertices. 0 means the average edge length. Much less than
     * that lets vertices slip between each other. */
    [THICKNESS] = {"thickness", 0, 0, 0},
    [FRICTION] = {"friction", 0.1f, 0, 0},
    /* 1 to untangle, 0 not to. New and little tested: it warns whenever it acts. */
    [UNTANGLE] = {"untangle", 1, 0, 1},
};

#define UNTANGLED                                                                         \
    "self-collision found %u places where the cloth passes through itself, and moved it " \
    "to untangle them. Untangling is new and little tested: if the cloth jumps or "       \
    "jitters, turn it off with { type: \"self-collision\", untangle: 0 } in the scene's "  \
    "constraints."
#define LEFT                                                                              \
    "self-collision couldn't untangle %u places where the cloth passes through itself. "  \
    "To turn untangling off, use { type: \"self-collision\", untangle: 0 } in the "        \
    "scene's constraints."

/* Vertices that start a substep too close are separated no faster than this, in metres
 * per second. Otherwise they would bounce. */
#define RECOVERY_SPEED 1.0f
/* Pairs are listed from a bit further than the thickness, as a fraction of it. The list
 * stays valid until a vertex has moved half of this margin. */
#define MARGIN 0.3f

typedef struct { int32_t x, y, z; } Cell;
typedef struct { uint32_t a, b; } Pair;

typedef struct {
    float thickness, friction;
    uint32_t pair_count, pair_max;
    Pair *pairs;          /* vertices that may touch */
    int ready;            /* 0 until the first list is made */
    Vec3 *listed;         /* positions when the list was made */
    Cell *cells;          /* the grid cell that contains each vertex */
    uint32_t bucket_count; /* a power of 2 */
    uint32_t *starts;     /* where each bucket starts in sorted, plus the end */
    uint32_t *sorted;     /* vertices, grouped by bucket */
    Untangle *untangle;   /* NULL if turned off or the cloth has no triangles */
} SelfCollision;

static void destroy(void *data) {
    SelfCollision *self = data;
    wasm_free(self->pairs);
    wasm_free(self->listed);
    wasm_free(self->cells);
    wasm_free(self->starts);
    wasm_free(self->sorted);
    untangle_free(self->untangle);
    wasm_free(self);
}

/* Returns a negative number if out of memory. */
static float average_edge(const Mesh *mesh) {
    uint32_t count;
    Edge *edges = mesh_edges(mesh, &count);
    if (!edges) return -1;
    float total = 0;
    for (uint32_t i = 0; i < count; i++)
        total += vec3_length(vec3_sub(mesh->positions[edges[i].a], mesh->positions[edges[i].b]));
    wasm_free(edges);
    return count ? total / (float)count : 0;
}

static void *create(const World *world, const float *values) {
    SelfCollision *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    uint32_t n = world->cloth.count;
    *self = (SelfCollision){
        .thickness = values[THICKNESS] > 0 ? values[THICKNESS] : average_edge(&world->rest),
        .friction = values[FRICTION],
        .pair_max = n * 4,
        .bucket_count = 1,
    };
    while (self->bucket_count < n) self->bucket_count *= 2;
    self->pairs = wasm_alloc(self->pair_max * sizeof(Pair));
    self->listed = wasm_alloc(n * sizeof(Vec3));
    self->cells = wasm_alloc(n * sizeof(Cell));
    self->starts = wasm_alloc((self->bucket_count + 1) * sizeof(uint32_t));
    self->sorted = wasm_alloc(n * sizeof(uint32_t));
    int untangling = values[UNTANGLE] != 0 && world->rest.triangle_count > 0;
    if (untangling) self->untangle = untangle_new(&world->rest);
    if (self->thickness < 0 || !self->pairs || !self->listed || !self->cells ||
        !self->starts || !self->sorted || (untangling && !self->untangle)) {
        destroy(self);
        return NULL;
    }
    return self;
}

static uint32_t bucket(const SelfCollision *self, Cell c) {
    uint32_t h = (uint32_t)c.x * 73856093u ^ (uint32_t)c.y * 19349663u ^ (uint32_t)c.z * 83492791u;
    return (h ^ h >> 15) & (self->bucket_count - 1);
}

static float distance2(Vec3 a, Vec3 b) {
    Vec3 d = vec3_sub(a, b);
    return vec3_dot(d, d);
}

/* Returns 0 if out of memory. */
static int add_pair(SelfCollision *self, uint32_t a, uint32_t b) {
    if (self->pair_count == self->pair_max) {
        Pair *pairs = wasm_alloc(self->pair_max * 2 * sizeof *pairs);
        if (!pairs) return 0;
        __builtin_memcpy(pairs, self->pairs, self->pair_count * sizeof *pairs);
        wasm_free(self->pairs);
        self->pairs = pairs;
        self->pair_max *= 2;
    }
    self->pairs[self->pair_count++] = (Pair){a, b};
    return 1;
}

static void list_pairs(SelfCollision *self, const World *world) {
    const Vec3 *x = world->cloth.x, *rest = world->rest.positions;
    const float *inv_mass = world->cloth.inv_mass;
    uint32_t n = world->cloth.count;
    float reach = self->thickness * (1 + MARGIN);

    /* Group the vertices by bucket, with a counting sort. Going backwards, starts ends
     * up holding the start of each bucket. */
    __builtin_memset(self->starts, 0, (self->bucket_count + 1) * sizeof(uint32_t));
    for (uint32_t i = 0; i < n; i++) {
        self->listed[i] = x[i];
        self->cells[i] = (Cell){(int32_t)__builtin_floorf(x[i].x / reach),
                                (int32_t)__builtin_floorf(x[i].y / reach),
                                (int32_t)__builtin_floorf(x[i].z / reach)};
        self->starts[bucket(self, self->cells[i])]++;
    }
    for (uint32_t b = 1; b <= self->bucket_count; b++) self->starts[b] += self->starts[b - 1];
    for (uint32_t i = n; i-- > 0;) self->sorted[--self->starts[bucket(self, self->cells[i])]] = i;

    /* Vertices that start out close, such as neighbours, must be free to stay close. The
     * small allowance absorbs rounding when the thickness equals the edge length. */
    float near = self->thickness * 1.01f;
    self->pair_count = 0;
    for (uint32_t i = 0; i < n; i++) {
        for (int k = 0; k < 27; k++) {
            Cell c = self->cells[i];
            /* Unsigned, so that cells at the limits wrap around. */
            c.x = (int32_t)((uint32_t)c.x + (uint32_t)(k % 3) - 1);
            c.y = (int32_t)((uint32_t)c.y + (uint32_t)(k / 3 % 3) - 1);
            c.z = (int32_t)((uint32_t)c.z + (uint32_t)(k / 9) - 1);
            uint32_t b = bucket(self, c);
            for (uint32_t s = self->starts[b]; s < self->starts[b + 1]; s++) {
                uint32_t j = self->sorted[s];
                Cell other = self->cells[j];
                /* Different cells can share a bucket. */
                if (j <= i || other.x != c.x || other.y != c.y || other.z != c.z) continue;
                if (inv_mass[i] + inv_mass[j] <= 0) continue;
                if (!(distance2(x[i], x[j]) < reach * reach)) continue;
                if (distance2(rest[i], rest[j]) < near * near) continue;
                if (!add_pair(self, i, j)) return;
            }
        }
    }
}

static void begin(void *data, World *world, const Step *step) {
    SelfCollision *self = data;
    (void)step;
    if (self->thickness <= 0) return;
    float limit = self->thickness * MARGIN / 2;
    uint32_t i = 0, n = world->cloth.count;
    if (self->ready)
        while (i < n && distance2(world->cloth.x[i], self->listed[i]) < limit * limit) i++;
    if (i < n) list_pairs(self, world);
    self->ready = 1;
}

static void solve(void *data, World *world, const Step *step) {
    const SelfCollision *self = data;
    const Particles *p = &world->cloth;

    for (uint32_t i = 0; i < self->pair_count; i++) {
        Pair pair = self->pairs[i];
        Vec3 diff = vec3_sub(p->x[pair.a], p->x[pair.b]);
        float length = vec3_length(diff);
        if (length >= self->thickness || length <= 0) continue;

        Vec3 start = vec3_sub(p->x0[pair.a], p->x0[pair.b]);
        float target = vec3_length(start) + RECOVERY_SPEED * step->dt;
        if (target > self->thickness) target = self->thickness;
        float push = target - length;
        if (push <= 0) continue;
        Vec3 normal = vec3_scale(diff, 1 / length);
        Vec3 change = vec3_scale(normal, push);

        /* Friction cancels sliding, up to a limit proportional to the push. */
        Vec3 moved = vec3_sub(vec3_add(diff, change), start);
        Vec3 sliding = vec3_sub(moved, vec3_scale(normal, vec3_dot(moved, normal)));
        float slid = vec3_length(sliding), limit = self->friction * push;
        if (slid > 0)
            change = vec3_sub(change, vec3_scale(sliding, limit < slid ? limit / slid : 1));

        float wa = p->inv_mass[pair.a], wb = p->inv_mass[pair.b];
        p->x[pair.a] = vec3_add(p->x[pair.a], vec3_scale(change, wa / (wa + wb)));
        p->x[pair.b] = vec3_sub(p->x[pair.b], vec3_scale(change, wb / (wa + wb)));
    }
}

/* Once per frame, after the last substep's iterations. */
static void end(void *data, World *world, const Step *step) {
    SelfCollision *self = data;
    if (!self->untangle || step->substep + 1 < step->substeps) return;
    uint32_t left, found = untangle(self->untangle, &world->cloth, &world->rest, &left);
    if (found) world->warn(UNTANGLED, found);
    if (left) world->warn(LEFT, left);
}

const ConstraintType self_collision_constraint = {
    .name = "self-collision",
    .params = params,
    .param_count = PARAM_COUNT,
    .create = create,
    .destroy = destroy,
    .begin = begin,
    .solve = solve,
    .end = end,
};
