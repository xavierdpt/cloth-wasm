/* Every available technique. Add new ones here, before the NULL. */
#include "sim.h"

extern const SolverType xpbd_solver;
extern const ColliderType mesh_bvh_collider;
extern const ColliderType sphere_collider;
extern const ConstraintType bend_isometric_constraint;
extern const ConstraintType bend_xpbd_constraint;
extern const ConstraintType body_contact_constraint;
extern const ConstraintType impact_zones_constraint;
extern const ConstraintType long_range_constraint;
extern const ConstraintType self_collision_constraint;
extern const ConstraintType stretch_fem_constraint;
extern const ConstraintType stretch_xpbd_constraint;

const SolverType *const solver_types[] = {&xpbd_solver, NULL};
const ColliderType *const collider_types[] = {
    &sphere_collider, &mesh_bvh_collider, NULL};
const ConstraintType *const constraint_types[] = {
    &stretch_xpbd_constraint, &bend_xpbd_constraint, &self_collision_constraint,
    &body_contact_constraint, &long_range_constraint, &stretch_fem_constraint,
    &bend_isometric_constraint, &impact_zones_constraint, NULL};
