/* Position-based solver: predict positions, let the constraints correct them,
 * then work out velocities from the result. From SimulateSwift
 * (ClothSolverBase.cpp), PredictPositions and Finalize (ClothSolverHelper.cu). */
#include "vec3.h"

enum { SUBSTEPS, ITERATIONS, DAMPING, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    /* Many substeps with few iterations stretch much less than the opposite, for
     * the same work. These defaults suit 30 frames per second. */
    [SUBSTEPS] = {"substeps", 50, 1, 1},
    [ITERATIONS] = {"iterations", 2, 1, 1},
    [DAMPING] = {"damping", 0.98f, 0, 0}, /* fraction of speed lost per second */
};

static Vec3 advance(Vec3 x, Vec3 v, float dt) { return vec3_add(x, vec3_scale(v, dt)); }

static void predict(Particles *p, Vec3 gravity, float dt) {
    for (uint32_t i = 0; i < p->count; i++) {
        if (p->inv_mass[i] > 0) p->v[i] = advance(p->v[i], gravity, dt);
        p->x[i] = advance(p->x0[i], p->v[i], dt);
    }
}

/* Probably doesn't use v = (x - x0) / dt, which magnifies rounding errors when dt is
 * small. Adding only what the constraints changed gives the same velocity without
 * that: where nothing changed, the difference is exactly 0. */
static void finalize(Particles *p, float damping, float dt) {
    float keep = 1 - damping * dt;
    if (keep < 0) keep = 0; /* damping must not reverse the motion */
    for (uint32_t i = 0; i < p->count; i++) {
        Vec3 x = p->x[i], v = p->v[i];
        Vec3 correction = vec3_sub(x, advance(p->x0[i], v, dt));
        p->v[i] = vec3_scale(advance(v, correction, 1 / dt), keep);
        p->x0[i] = x;
    }
}

static void step_frame(World *world, const Constraint *constraints, uint32_t count,
                       const float *values, Vec3 gravity, float frame_dt) {
    Step step = {
        .substeps = (uint32_t)values[SUBSTEPS],
        .iterations = (uint32_t)values[ITERATIONS],
    };
    step.dt = frame_dt / (float)step.substeps;

    for (; step.substep < step.substeps; step.substep++) {
        for (uint32_t i = 0; i < world->collider_count; i++) {
            const Collider *c = &world->colliders[i];
            if (c->type->seek)
                c->type->seek(c->self, (float)step.substep / (float)step.substeps,
                              (float)(step.substep + 1) / (float)step.substeps);
        }
        predict(&world->cloth, gravity, step.dt);

        step.iteration = 0;
        for (uint32_t i = 0; i < count; i++)
            if (constraints[i].type->begin)
                constraints[i].type->begin(constraints[i].self, world, &step);
        for (; step.iteration < step.iterations; step.iteration++)
            for (uint32_t i = 0; i < count; i++)
                if (constraints[i].type->solve)
                    constraints[i].type->solve(constraints[i].self, world, &step);
        for (uint32_t i = 0; i < count; i++)
            if (constraints[i].type->end)
                constraints[i].type->end(constraints[i].self, world, &step);

        finalize(&world->cloth, values[DAMPING], step.dt);
    }
}

const SolverType xpbd_solver = {
    .name = "xpbd",
    .params = params,
    .param_count = PARAM_COUNT,
    .step = step_frame,
};
