/* The exported simulation functions, called by web/wasm-backend.js. */
#include "sim.h"
#include "alloc.h"
#include "wasm.h"

/* Provided by JS: see web/wasm-backend.js. */
IMPORT(sim_warn) void sim_warn(const char *message, uint32_t count);

static void warn(const char *message, uint32_t count) { sim_warn(message, count); }

typedef struct {
    World world;
    Collider *colliders; /* also world.colliders, which is read-only */
    Constraint *constraints;
    uint32_t constraint_count;
    uint32_t max_colliders, max_constraints; /* the room in the two arrays above */
    const SolverType *solver;
    float *solver_params;
} Sim;

/* A plug-in type, or NULL past the last one. Every type starts with the fields
 * name, params and param_count, so JS can read them all the same way. */
EXPORT(sim_type) const void *sim_type(uint32_t kind, uint32_t index) {
    switch (kind) {
    case 0: return solver_types[index];
    case 1: return collider_types[index];
    case 2: return constraint_types[index];
    default: return NULL;
    }
}

static void *copy(const void *source, size_t size) {
    void *result = wasm_alloc(size);
    if (result) __builtin_memcpy(result, source, size);
    return result;
}

EXPORT(sim_free) void sim_free(Sim *sim) {
    if (!sim) return;
    for (uint32_t i = 0; i < sim->constraint_count; i++)
        sim->constraints[i].type->destroy(sim->constraints[i].self);
    wasm_free(sim->constraints);
    for (uint32_t i = 0; i < sim->world.collider_count; i++)
        sim->colliders[i].type->destroy(sim->colliders[i].self);
    wasm_free(sim->colliders);
    wasm_free(sim->world.cloth.x0);
    wasm_free(sim->world.cloth.x);
    wasm_free(sim->world.cloth.v);
    wasm_free((void *)sim->world.cloth.inv_mass);
    wasm_free((void *)sim->world.rest.positions);
    wasm_free((void *)sim->world.rest.triangles);
    wasm_free(sim->solver_params);
    wasm_free(sim);
}

/* Copies its inputs. The caller has checked them. Adding more colliders or constraints
 * than announced here fails. Returns NULL if out of memory. */
EXPORT(sim_new) Sim *sim_new(uint32_t vertex_count, const Vec3 *positions,
                             const float *inv_mass, uint32_t triangle_count,
                             const uint32_t *triangles, uint32_t solver,
                             const float *solver_params,
                             uint32_t max_colliders, uint32_t max_constraints) {
    Sim *sim = wasm_alloc(sizeof *sim);
    if (!sim) return NULL;
    size_t size = vertex_count * sizeof(Vec3);
    *sim = (Sim){
        .world = {
            .cloth = {
                .count = vertex_count,
                .x0 = copy(positions, size),
                .x = copy(positions, size),
                .v = wasm_alloc(size),
                .inv_mass = copy(inv_mass, vertex_count * sizeof *inv_mass),
            },
            .rest = {
                .vertex_count = vertex_count,
                .triangle_count = triangle_count,
                .positions = copy(positions, size),
                .triangles = copy(triangles, triangle_count * 3 * sizeof *triangles),
            },
        },
        .colliders = wasm_alloc(max_colliders * sizeof(Collider)),
        .constraints = wasm_alloc(max_constraints * sizeof(Constraint)),
        .max_colliders = max_colliders,
        .max_constraints = max_constraints,
        .solver = solver_types[solver],
        .solver_params = copy(solver_params,
                              solver_types[solver]->param_count * sizeof *solver_params),
    };
    const World *w = &sim->world;
    if (!w->cloth.x0 || !w->cloth.x || !w->cloth.v || !w->cloth.inv_mass ||
        !w->rest.positions || !w->rest.triangles || !sim->solver_params ||
        !sim->colliders || !sim->constraints) {
        sim_free(sim);
        return NULL;
    }
    __builtin_memset(w->cloth.v, 0, size);
    sim->world.colliders = sim->colliders;
    sim->world.warn = warn;
    return sim;
}

/* vertex_count is 0 if the collider isn't a mesh. Returns 0 if out of memory, or if
 * sim_new announced fewer colliders. */
EXPORT(sim_add_collider) int sim_add_collider(Sim *sim, uint32_t index,
                                              const float *params, uint32_t vertex_count,
                                              const Vec3 *positions, uint32_t triangle_count,
                                              const uint32_t *triangles) {
    if (sim->world.collider_count >= sim->max_colliders) return 0;
    const ColliderType *type = collider_types[index];
    Mesh mesh = {vertex_count, triangle_count, positions, triangles};
    void *self = type->create(vertex_count ? &mesh : NULL, params);
    if (!self) return 0;
    sim->colliders[sim->world.collider_count++] = (Collider){type, self};
    return 1;
}

/* Constraints run in the order they are added. Returns 0 if out of memory, or if
 * sim_new announced fewer constraints. */
EXPORT(sim_add_constraint) int sim_add_constraint(Sim *sim, uint32_t index,
                                                  const float *params) {
    if (sim->constraint_count >= sim->max_constraints) return 0;
    const ConstraintType *type = constraint_types[index];
    void *self = type->create(&sim->world, params);
    if (!self) return 0;
    sim->constraints[sim->constraint_count++] = (Constraint){type, self};
    return 1;
}

/* Advance by one frame. */
EXPORT(sim_step) void sim_step(Sim *sim, float gx, float gy, float gz, float dt) {
    sim->solver->step(&sim->world, sim->constraints, sim->constraint_count,
                      sim->solver_params, (Vec3){gx, gy, gz}, dt);
}

EXPORT(sim_positions) const Vec3 *sim_positions(const Sim *sim) {
    return sim->world.cloth.x0;
}
