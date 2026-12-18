/* Makes each pair of neighbouring triangles return to its rest angle. Replaces
 *  SolveBend_Kernel (BasicSolverHelper.cu), which measures the rest angle and
 * the current angle differently and can't tell angles above 90 degrees apart. This one
 * uses a signed angle, which works from -180 to 180 degrees.
 *
 * Put it before the stretch constraint in the scene. It slightly changes edge lengths, and
 * if they aren't corrected in the same substep, stiff fabric gains energy. */
#include "alloc.h"
#include "angle.h"
#include "edges.h"
#include "vec3.h"

enum { COMPLIANCE, DAMPING, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    [COMPLIANCE] = {"compliance", 0.3f, 0, 0}, /* radians per newton metre */
    /* How long a fold takes to open, in seconds, if nothing else resists. Fabric loses
     * energy as it bends. With too little of this, stiff fabric never settles: what the
     * iterations leave unsolved is corrected in the next substep, which adds speed. */
    [DAMPING] = {"damping", 0.1f, 0, 0},
};

typedef struct {
    uint32_t count;
    float compliance, damping;
    Edge *edges;   /* only those with a triangle on each side */
    float *rest;   /* rest angles */
    float *start;  /* angles at the start of the substep */
    float *lambda; /* correction so far in this substep */
} Bend;

/* Returns the angle between the two triangles, 0 when flat, and how it changes when
 * each of the vertices a, b, c, d moves. Returns 0 if a triangle has no area. */
static int measure(const Vec3 *x, Edge edge, float *angle, Vec3 gradient[4]) {
    Vec3 e = vec3_sub(x[edge.b], x[edge.a]);
    Vec3 c = vec3_sub(x[edge.c], x[edge.a]), d = vec3_sub(x[edge.d], x[edge.a]);
    Vec3 n1 = vec3_cross(e, c), n2 = vec3_cross(d, e);
    float ee = vec3_dot(e, e), nn1 = vec3_dot(n1, n1), nn2 = vec3_dot(n2, n2);
    if (!(ee > 0 && nn1 > 0 && nn2 > 0)) return 0;

    float length = __builtin_sqrtf(ee);
    *angle = angle_of(vec3_dot(vec3_cross(n1, n2), e) / length, vec3_dot(n1, n2));
    Vec3 gc = vec3_scale(n1, -length / nn1), gd = vec3_scale(n2, -length / nn2);
    float s = vec3_dot(c, e) / ee, t = vec3_dot(d, e) / ee; /* where c and d lie along e */
    gradient[0] = vec3_add(vec3_scale(gc, s - 1), vec3_scale(gd, t - 1));
    gradient[1] = vec3_add(vec3_scale(gc, -s), vec3_scale(gd, -t));
    gradient[2] = gc;
    gradient[3] = gd;
    return 1;
}

/* The change from one angle to another, the short way around. */
static float turn(float from, float to) {
    float change = to - from;
    if (change > PI) return change - 2 * PI;
    if (change < -PI) return change + 2 * PI;
    return change;
}

static void destroy(void *data) {
    Bend *self = data;
    wasm_free(self->edges);
    wasm_free(self->rest);
    wasm_free(self->start);
    wasm_free(self->lambda);
    wasm_free(self);
}

static void *create(const World *world, const float *values) {
    Bend *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    uint32_t total;
    *self = (Bend){
        .compliance = values[COMPLIANCE],
        .damping = values[DAMPING],
        .edges = mesh_edges(&world->rest, &total),
    };
    self->rest = wasm_alloc(total * sizeof(float));
    self->start = wasm_alloc(total * sizeof(float));
    self->lambda = wasm_alloc(total * sizeof(float));
    if (!self->edges || !self->rest || !self->start || !self->lambda) {
        destroy(self);
        return NULL;
    }
    for (uint32_t i = 0; i < total; i++) {
        Edge edge = self->edges[i];
        Vec3 gradient[4];
        if (edge.d == NO_VERTEX ||
            !measure(world->rest.positions, edge, &self->rest[self->count], gradient))
            continue;
        self->edges[self->count++] = edge;
    }
    return self;
}

static void begin(void *data, World *world, const Step *step) {
    Bend *self = data;
    (void)step;
    for (uint32_t i = 0; i < self->count; i++) {
        Vec3 gradient[4];
        if (!measure(world->cloth.x0, self->edges[i], &self->start[i], gradient))
            self->start[i] = self->rest[i];
        self->lambda[i] = 0;
    }
}

static void solve(void *data, World *world, const Step *step) {
    Bend *self = data;
    Vec3 *x = world->cloth.x;
    float alpha = self->compliance / (step->dt * step->dt);
    float gamma = self->damping / step->dt;

    for (uint32_t i = 0; i < self->count; i++) {
        Edge edge = self->edges[i];
        const uint32_t vertex[4] = {edge.a, edge.b, edge.c, edge.d};
        Vec3 gradient[4];
        float angle, sum = 0;
        if (!measure(x, edge, &angle, gradient)) continue;
        for (int k = 0; k < 4; k++)
            sum += world->cloth.inv_mass[vertex[k]] * vec3_dot(gradient[k], gradient[k]);
        sum = sum * (1 + gamma) + alpha;
        if (sum <= 0) continue;

        float error = turn(self->rest[i], angle) + gamma * turn(self->start[i], angle);
        float delta = (-error - alpha * self->lambda[i]) / sum;
        self->lambda[i] += delta;
        for (int k = 0; k < 4; k++)
            x[vertex[k]] = vec3_add(x[vertex[k]],
                vec3_scale(gradient[k], delta * world->cloth.inv_mass[vertex[k]]));
    }
}

const ConstraintType bend_xpbd_constraint = {
    .name = "bend-xpbd",
    .params = params,
    .param_count = PARAM_COUNT,
    .create = create,
    .destroy = destroy,
    .begin = begin,
    .solve = solve,
};
