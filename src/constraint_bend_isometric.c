/* Resists bending with the energy of an elastic shell whose rest shape is flat. An
 * alternative to bend-xpbd: use one or the other. From isometric
 * bending (SolveIsometricBending_Kernel in FEMHelper.cu), after Bergou et al., "A
 * Quadratic Bending Model for Inextensible Surfaces" (2006).
 *
 * For each pair of triangles that share an edge, a weighted sum of their four vertices,
 * with weights fixed at the start, is zero when they lie flat. Its length grows with
 * the angle between them: about the angle x the edge's length x the square root of 3 /
 * the two triangles' area. That vector is the constraint. It is linear in the
 * positions, so it needs no angle, no square root and no division per iteration, and
 * one step solves it exactly.
 *
 * Differences from the original:
 *  - the constraint is that vector, not the energy (its squared length). With the
 *    energy, the push back fades with the square of the angle, so small bends are
 *    almost free. The compliance here is in the same units as bend-xpbd's;
 *  - damping, as in bend-xpbd: without it, stiff fabric never settles;
 *  - pairs are solved one after another, so the graph coloring is gone.
 *
 * Limit: it bends the cloth back towards flat, even if the cloth's original shape is
 * folded. Use bend-xpbd for cloth that starts folded on purpose. */
#include "alloc.h"
#include "edges.h"
#include "vec3.h"

enum { COMPLIANCE, DAMPING, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    /* Each pair of triangles bends like bend-xpbd's with this compliance x their area /
     * (3 x their edge's length squared), so pairs that are wide for their edge bend more
     * easily. On a square grid that is a third to a sixth of it: 1 gives about the same
     * folds as bend-xpbd's default, 0.3. */
    [COMPLIANCE] = {"compliance", 1, 0, 0},
    /* How long a fold takes to open, in seconds, if nothing else resists. As in
     * bend-xpbd. */
    [DAMPING] = {"damping", 0.1f, 0, 0},
};

typedef struct {
    uint32_t vertex[4];
    float weight[4]; /* already scaled by the square root of 3 / area */
} Hinge;

typedef struct {
    uint32_t count;
    float compliance, damping;
    Hinge *hinges;
    Vec3 *start;  /* each constraint at the start of the substep */
    Vec3 *lambda; /* correction so far in this substep */
} Bend;

static float cotangent(Vec3 u, Vec3 v) {
    float sine = vec3_length(vec3_cross(u, v));
    return sine > 0 ? vec3_dot(u, v) / sine : 0;
}

static Vec3 measure(const Vec3 *x, const Hinge *h) {
    Vec3 sum = {0, 0, 0};
    for (int k = 0; k < 4; k++) sum = vec3_add(sum, vec3_scale(x[h->vertex[k]], h->weight[k]));
    return sum;
}

static void destroy(void *data) {
    Bend *self = data;
    wasm_free(self->hinges);
    wasm_free(self->start);
    wasm_free(self->lambda);
    wasm_free(self);
}

static void *create(const World *world, const float *values) {
    Bend *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    *self = (Bend){.compliance = values[COMPLIANCE], .damping = values[DAMPING]};
    uint32_t total;
    Edge *edges = mesh_edges(&world->rest, &total);
    self->hinges = wasm_alloc(total * sizeof *self->hinges);
    self->start = wasm_alloc(total * sizeof(Vec3));
    self->lambda = wasm_alloc(total * sizeof(Vec3));
    if (!edges || !self->hinges || !self->start || !self->lambda) {
        wasm_free(edges);
        destroy(self);
        return NULL;
    }
    const Vec3 *x = world->rest.positions;
    for (uint32_t i = 0; i < total; i++) {
        Edge e = edges[i];
        if (e.d == NO_VERTEX) continue;
        /* The weights of ComputeHessianEnergy, from the cotangents of the
         * angles at each end of the edge. */
        Vec3 e0 = vec3_sub(x[e.b], x[e.a]), e1 = vec3_sub(x[e.c], x[e.a]);
        Vec3 e2 = vec3_sub(x[e.d], x[e.a]), e3 = vec3_sub(x[e.c], x[e.b]);
        Vec3 e4 = vec3_sub(x[e.d], x[e.b]), back = vec3_scale(e0, -1);
        float area = (vec3_length(vec3_cross(e0, e1)) + vec3_length(vec3_cross(e0, e2))) / 2;
        if (!(area > 0)) continue;
        float c01 = cotangent(e0, e1), c02 = cotangent(e0, e2);
        float c03 = cotangent(back, e3), c04 = cotangent(back, e4);
        float scale = __builtin_sqrtf(3 / area);
        self->hinges[self->count++] = (Hinge){
            .vertex = {e.a, e.b, e.c, e.d},
            .weight = {(c03 + c04) * scale, (c01 + c02) * scale,
                       -(c01 + c03) * scale, -(c02 + c04) * scale},
        };
    }
    wasm_free(edges);
    return self;
}

static void begin(void *data, World *world, const Step *step) {
    Bend *self = data;
    (void)step;
    for (uint32_t i = 0; i < self->count; i++) {
        self->start[i] = measure(world->cloth.x0, &self->hinges[i]);
        self->lambda[i] = (Vec3){0, 0, 0};
    }
}

static void solve(void *data, World *world, const Step *step) {
    Bend *self = data;
    Vec3 *x = world->cloth.x;
    const float *w = world->cloth.inv_mass;
    float alpha = self->compliance / (step->dt * step->dt);
    float gamma = self->damping / step->dt;

    for (uint32_t i = 0; i < self->count; i++) {
        const Hinge *h = &self->hinges[i];
        float sum = 0;
        for (int k = 0; k < 4; k++) sum += w[h->vertex[k]] * h->weight[k] * h->weight[k];
        sum = sum * (1 + gamma) + alpha;
        if (!(sum > 0)) continue;

        /* The three components are independent and share the same gradient. */
        Vec3 now = measure(x, h);
        Vec3 error = vec3_add(now, vec3_scale(vec3_sub(now, self->start[i]), gamma));
        Vec3 delta = vec3_scale(vec3_add(error, vec3_scale(self->lambda[i], alpha)), -1 / sum);
        self->lambda[i] = vec3_add(self->lambda[i], delta);
        for (int k = 0; k < 4; k++) {
            uint32_t v = h->vertex[k];
            x[v] = vec3_add(x[v], vec3_scale(delta, h->weight[k] * w[v]));
        }
    }
}

const ConstraintType bend_isometric_constraint = {
    .name = "bend-isometric",
    .params = params,
    .param_count = PARAM_COUNT,
    .create = create,
    .destroy = destroy,
    .begin = begin,
    .solve = solve,
};
