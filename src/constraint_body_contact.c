/* Keeps vertices outside every collider, with friction. Combines discrete
 * and continuous vertex-face contacts (PBDCollision.cu) and ComputeFriction
 * (ClothSolverHelper.cu).  It applies friction to the body and
 * leaves pinned vertices alone. With the edges setting, it also keeps the sharp edges
 * and corners of mesh bodies out of the cloth: see sharp_contact.c. */
#include "alloc.h"
#include "sharp_contact.h"
#include "vec3.h"

enum { GAP, FRICTION, DEPTH, EDGES, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    [GAP] = {"gap", 0.004f, 0, 0},      /* distance to keep from the surface */
    [FRICTION] = {"friction", 0.3f, 0, 0},
    [DEPTH] = {"depth", 0.05f, 0, 0},   /* how deep a vertex can be and still get out */
    /* 1 to also keep sharp edges and corners of mesh bodies out of the cloth, 0 not to. */
    [EDGES] = {"edges", 1, 0, 1},
};

typedef struct {
    float values[PARAM_COUNT];
    SharpContact *sharp; /* NULL if edges is 0 */
} BodyContact;

static void destroy(void *data) {
    BodyContact *self = data;
    sharp_free(self->sharp);
    wasm_free(self);
}

/* Vertices that start a substep too close are pushed out no faster than this, in
 * metres per second. Otherwise they would be thrown off the body. */
#define RECOVERY_SPEED 1.0f

static void *create(const World *world, const float *values) {
    BodyContact *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    __builtin_memcpy(self->values, values, sizeof self->values);
    self->sharp = NULL;
    if (values[EDGES] != 0 && !(self->sharp = sharp_new(world, values[GAP]))) {
        destroy(self);
        return NULL;
    }
    return self;
}

static void begin(void *data, World *world, const Step *step) {
    BodyContact *self = data;
    (void)step;
    if (self->sharp) sharp_begin(self->sharp, world);
}

static Vec3 resolve(Vec3 x, Vec3 x0, const Hit *hit, const float *values, float dt) {
    /* Where the vertex would be if it had moved with the surface. */
    Vec3 carried = vec3_add(x0, hit->motion);
    float start = vec3_dot(vec3_sub(carried, hit->point), hit->normal);
    float target = start + RECOVERY_SPEED * dt;
    if (target > values[GAP]) target = values[GAP];

    float push = target - vec3_dot(vec3_sub(x, hit->point), hit->normal);
    if (push <= 0) return x;
    x = vec3_add(x, vec3_scale(hit->normal, push));

    /* Friction cancels sliding, up to a limit proportional to the push. */
    Vec3 moved = vec3_sub(x, carried);
    Vec3 sliding = vec3_sub(moved, vec3_scale(hit->normal, vec3_dot(moved, hit->normal)));
    float length = vec3_length(sliding), limit = values[FRICTION] * push;
    if (length <= 0) return x;
    return vec3_sub(x, vec3_scale(sliding, limit < length ? limit / length : 1));
}

static void solve(void *data, World *world, const Step *step) {
    const BodyContact *contact = data;
    const float *values = contact->values;
    Particles *p = &world->cloth;
    float radius = values[DEPTH] > values[GAP] ? values[DEPTH] : values[GAP];

    for (uint32_t c = 0; c < world->collider_count; c++) {
        const ColliderType *type = world->colliders[c].type;
        const void *self = world->colliders[c].self;
        for (uint32_t i = 0; i < p->count; i++) {
            if (p->inv_mass[i] <= 0) continue;
            Hit hit;
            /* First stop fast vertices from jumping through the body. */
            if (type->sweep(self, p->x0[i], p->x[i], &hit))
                p->x[i] = resolve(p->x[i], p->x0[i], &hit, values, step->dt);
            if (type->nearest(self, p->x[i], radius, &hit))
                p->x[i] = resolve(p->x[i], p->x0[i], &hit, values, step->dt);
        }
    }
    if (contact->sharp)
        sharp_solve(contact->sharp, world, values[GAP], values[FRICTION], values[DEPTH], step->dt);
}

const ConstraintType body_contact_constraint = {
    .name = "body-contact",
    .params = params,
    .param_count = PARAM_COUNT,
    .create = create,
    .destroy = destroy,
    .begin = begin,
    .solve = solve,
};
