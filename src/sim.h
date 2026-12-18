#pragma once
#include <stddef.h>
#include <stdint.h>

typedef struct { float x, y, z; } Vec3;

/* ---- Shared data ---- */

/* Vertices that share a position must already be merged. */
typedef struct {
    uint32_t vertex_count, triangle_count;
    const Vec3 *positions;
    const uint32_t *triangles; /* 3 per triangle, facing outward */
} Mesh;

typedef struct {
    uint32_t count;
    Vec3 *x0;              /* position at the start of the substep */
    Vec3 *x;               /* position being solved */
    Vec3 *v;               /* velocity */
    const float *inv_mass; /* 0 means pinned */
} Particles;

typedef struct {
    float dt; /* length of a substep, in seconds */
    uint32_t substep, substeps;
    uint32_t iteration, iterations;
} Step;

/* A setting. A type's settings reach it as an array of floats, already checked, in
 * the order the type declares them. */
typedef struct {
    const char *name;
    float value;    /* default */
    float min;      /* smallest value allowed */
    uint32_t whole; /* 1 if it must be a whole number */
} Param;

/* ---- Collider: where is the body's surface? ---- */

typedef struct {
    Vec3 point;     /* nearest point, or point of impact, on the surface */
    Vec3 normal;    /* unit length, pointing out of the body */
    Vec3 motion;    /* how far this surface point moved during the substep */
    float distance; /* nearest: negative inside the body. sweep: from the start */
} Hit;

typedef struct {
    const char *name;
    const Param *params;
    uint32_t param_count;

    /* mesh is NULL for shapes such as spheres. It is only valid during this call, so
     * copy what you need. Returns NULL on failure. */
    void *(*create)(const Mesh *mesh, const float *params);
    void (*destroy)(void *self);

    /* Once per frame: the body's vertices at its end. The previous call gives
     * the start. Optional: NULL if this collider can't change shape. */
    void (*move)(void *self, const Vec3 *positions);
    /* Once per substep: the part of the frame it covers, from 0 to 1.
     * Optional: NULL if this collider never moves. */
    void (*seek)(void *self, float start, float end);

    /* Both return 1 and fill *hit, or return 0 if nothing is found.
     * nearest: the closest surface point within radius, from inside or outside.
     * sweep: where a path first enters the body; leaving it doesn't count. */
    int (*nearest)(const void *self, Vec3 point, float radius, Hit *hit);
    int (*sweep)(const void *self, Vec3 from, Vec3 to, Hit *hit);

    /* Optional: the current triangles, for techniques that need them, such as
     * edge contacts. NULL if this collider isn't a mesh. */
    const Mesh *(*surface)(const void *self);
} ColliderType;

typedef struct { const ColliderType *type; void *self; } Collider;

/* ---- World: everything a technique can see ---- */

typedef struct {
    Particles cloth;
    Mesh rest; /* the cloth's original shape */
    const Collider *colliders;
    uint32_t collider_count;
    /* Tells the user something they should know, such as a technique repairing a
     * problem. message must stay valid; each %u in it is replaced by count. Call it at
     * most once per frame for each message. */
    void (*warn)(const char *message, uint32_t count);
} World;

/* ---- Constraint: how should the vertices move? ---- */

typedef struct {
    const char *name;
    const Param *params;
    uint32_t param_count;

    void *(*create)(const World *world, const float *params);
    void (*destroy)(void *self);

    /* All optional. Each call handles the whole cloth. */
    void (*begin)(void *self, World *world, const Step *step); /* each substep */
    void (*solve)(void *self, World *world, const Step *step); /* each iteration */
    void (*end)(void *self, World *world, const Step *step);   /* each substep */
} ConstraintType;

typedef struct { const ConstraintType *type; void *self; } Constraint;

/* ---- Solver: how does one frame advance? ---- */

typedef struct {
    const char *name;
    const Param *params;
    uint32_t param_count;
    void (*step)(World *world, const Constraint *constraints, uint32_t count,
                 const float *params, Vec3 gravity, float frame_dt);
} SolverType;

/* ---- Registry: the only file to edit when adding a technique ---- */

extern const ColliderType *const collider_types[];     /* each ends with NULL */
extern const ConstraintType *const constraint_types[];
extern const SolverType *const solver_types[];
