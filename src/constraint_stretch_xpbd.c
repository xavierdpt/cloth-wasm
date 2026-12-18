/* Keeps every edge close to its rest length. From SolveStretch_Kernel (BasicSolverHelper.cu).
 * Edges are solved one after another, so
 * the graph coloring that the GPU version needs is gone. */
#include "alloc.h"
#include "edges.h"
#include "vec3.h"

static const Param params[] = {
    {"compliance", 0, 0, 0}, /* metres per newton; 0 is as stiff as possible */
};

typedef struct {
    uint32_t count;
    float compliance;
    Edge *edges;
    float *rest;   /* rest lengths */
    float *lambda; /* correction so far in this substep */
} Stretch;

static void destroy(void *data) {
    Stretch *self = data;
    wasm_free(self->edges);
    wasm_free(self->rest);
    wasm_free(self->lambda);
    wasm_free(self);
}

static void *create(const World *world, const float *values) {
    Stretch *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    *self = (Stretch){.compliance = values[0]};
    self->edges = mesh_edges(&world->rest, &self->count);
    self->rest = wasm_alloc(self->count * sizeof(float));
    self->lambda = wasm_alloc(self->count * sizeof(float));
    if (!self->edges || !self->rest || !self->lambda) {
        destroy(self);
        return NULL;
    }
    const Vec3 *x = world->rest.positions;
    for (uint32_t i = 0; i < self->count; i++)
        self->rest[i] = vec3_length(vec3_sub(x[self->edges[i].a], x[self->edges[i].b]));
    return self;
}

static void begin(void *data, World *world, const Step *step) {
    Stretch *self = data;
    (void)world, (void)step;
    __builtin_memset(self->lambda, 0, self->count * sizeof(float));
}

static void solve(void *data, World *world, const Step *step) {
    Stretch *self = data;
    Vec3 *x = world->cloth.x;
    const float *inv_mass = world->cloth.inv_mass;
    float alpha = self->compliance / (step->dt * step->dt);

    for (uint32_t i = 0; i < self->count; i++) {
        Edge e = self->edges[i];
        float wa = inv_mass[e.a], wb = inv_mass[e.b];
        Vec3 diff = vec3_sub(x[e.a], x[e.b]);
        float length = vec3_length(diff);
        if (wa + wb <= 0 || length <= 0) continue;

        float delta = (self->rest[i] - length - alpha * self->lambda[i]) / (wa + wb + alpha);
        self->lambda[i] += delta;
        Vec3 push = vec3_scale(diff, delta / length);
        x[e.a] = vec3_add(x[e.a], vec3_scale(push, wa));
        x[e.b] = vec3_sub(x[e.b], vec3_scale(push, wb));
    }
}

const ConstraintType stretch_xpbd_constraint = {
    .name = "stretch-xpbd",
    .params = params,
    .param_count = sizeof params / sizeof *params,
    .create = create,
    .destroy = destroy,
    .begin = begin,
    .solve = solve,
};
