/* A sphere that doesn't move. The distance comes from SDFCollider. */
#include <float.h>
#include "alloc.h"
#include "vec3.h"

enum { X, Y, Z, RADIUS, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    [X] = {"x", 0, -FLT_MAX, 0},
    [Y] = {"y", 0, -FLT_MAX, 0},
    [Z] = {"z", 0, -FLT_MAX, 0},
    [RADIUS] = {"radius", 0.5f, 0, 0},
};

typedef struct {
    Vec3 center;
    float radius;
} Sphere;

static void *create(const Mesh *mesh, const float *values) {
    (void)mesh;
    Sphere *self = wasm_alloc(sizeof *self);
    if (self) *self = (Sphere){{values[X], values[Y], values[Z]}, values[RADIUS]};
    return self;
}

static int nearest(const void *data, Vec3 point, float radius, Hit *hit) {
    const Sphere *self = data;
    Vec3 offset = vec3_sub(point, self->center);
    float length = vec3_length(offset);
    float distance = length - self->radius;
    if (distance > radius || distance < -radius) return 0;
    /* At the exact center every direction is as good. */
    Vec3 normal = length > 0 ? vec3_scale(offset, 1 / length) : (Vec3){0, 1, 0};
    *hit = (Hit){
        .point = vec3_add(self->center, vec3_scale(normal, self->radius)),
        .normal = normal,
        .distance = distance,
    };
    return 1;
}

static int sweep(const void *data, Vec3 from, Vec3 to, Hit *hit) {
    const Sphere *self = data;
    Vec3 path = vec3_sub(to, from), offset = vec3_sub(from, self->center);
    float length = vec3_length(path);
    float outside = vec3_dot(offset, offset) - self->radius * self->radius;
    if (length <= 0 || outside < 0 || self->radius <= 0) return 0;

    /* Solve |offset + t * direction| = radius for the smallest t. */
    Vec3 direction = vec3_scale(path, 1 / length);
    float b = vec3_dot(offset, direction);
    float discriminant = b * b - outside;
    if (b >= 0 || discriminant < 0) return 0; /* moving away, or passing beside */
    float t = -b - __builtin_sqrtf(discriminant);
    if (t > length) return 0;

    Vec3 point = vec3_add(from, vec3_scale(direction, t));
    *hit = (Hit){
        .point = point,
        .normal = vec3_scale(vec3_sub(point, self->center), 1 / self->radius),
        .distance = t,
    };
    return 1;
}

const ColliderType sphere_collider = {
    .name = "sphere",
    .params = params,
    .param_count = PARAM_COUNT,
    .create = create,
    .destroy = wasm_free,
    .nearest = nearest,
    .sweep = sweep,
};
