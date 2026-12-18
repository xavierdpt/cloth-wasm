/* Resists stretching, shearing and change of area inside each triangle, as an elastic
 * sheet does. An alternative to stretch-xpbd, which only keeps the edges' lengths: use
 * one or the other. From FEM strain (SolveStrain_Kernel in
 * FEMHelper.cu), a Saint Venant-Kirchhoff material on the Green strain.
 *
 * Differences from the original:
 *  - the material is the same in every direction. The original has separate stiffness
 *    along x and y, but measures them along each triangle's first edge, which points
 *    anywhere, so the difference was meaningless;
 *  - it is XPBD with a compliance, so the result doesn't depend on the number of
 *    iterations. The original projects the energy straight to zero with no stiffness:
 *    its stiffness values only set the ratios between directions. The constraint here is
 *    the square root of twice the energy, so that the compliance is in the same units as
 *    stretch-xpbd's, metres per newton;
 *  - triangles are solved one after another, so the graph coloring is gone. */
#include "alloc.h"
#include "vec3.h"

enum { COMPLIANCE, AREA, PARAM_COUNT };

static const Param params[PARAM_COUNT] = {
    /* Metres per newton, for the shape of each triangle; 0 is as stiff as possible. */
    [COMPLIANCE] = {"compliance", 0, 0, 0},
    /* How much more a change of area resists than a change of shape. 0.43 matches a
     * Poisson's ratio of 0.3,  default: area = ratio / (1 - ratio). */
    [AREA] = {"area", 0.43f, 0, 0},
};

typedef struct {
    uint32_t a, b, c;
    float rest_area;
    float inverse[4]; /* the rest shape, flattened, inverted: row by row */
} Element;

typedef struct {
    uint32_t count;
    float compliance, area;
    Element *elements;
    float *lambda; /* correction so far in this substep */
} Strain;

static void destroy(void *data) {
    Strain *self = data;
    wasm_free(self->elements);
    wasm_free(self->lambda);
    wasm_free(self);
}

static void *create(const World *world, const float *values) {
    const Mesh *rest = &world->rest;
    Strain *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    *self = (Strain){.compliance = values[COMPLIANCE], .area = values[AREA]};
    self->elements = wasm_alloc(rest->triangle_count * sizeof *self->elements);
    self->lambda = wasm_alloc(rest->triangle_count * sizeof(float));
    if (!self->elements || !self->lambda) {
        destroy(self);
        return NULL;
    }
    for (uint32_t t = 0; t < rest->triangle_count; t++) {
        const uint32_t *v = &rest->triangles[3 * t];
        Vec3 e1 = vec3_sub(rest->positions[v[1]], rest->positions[v[0]]);
        Vec3 e2 = vec3_sub(rest->positions[v[2]], rest->positions[v[0]]);
        /* The rest triangle drawn flat, with e1 along the first axis. */
        float length = vec3_length(e1), twice_area = vec3_length(vec3_cross(e1, e2));
        if (!(length > 0 && twice_area > 0)) continue;
        float m00 = length, m01 = vec3_dot(e1, e2) / length, m11 = twice_area / length;
        self->elements[self->count++] = (Element){
            .a = v[0], .b = v[1], .c = v[2],
            .rest_area = twice_area / 2,
            .inverse = {1 / m00, -m01 / (m00 * m11), 0, 1 / m11},
        };
    }
    return self;
}

static void begin(void *data, World *world, const Step *step) {
    Strain *self = data;
    (void)world, (void)step;
    for (uint32_t i = 0; i < self->count; i++) self->lambda[i] = 0;
}

static void solve(void *data, World *world, const Step *step) {
    Strain *self = data;
    Vec3 *x = world->cloth.x;
    const float *w = world->cloth.inv_mass;
    float alpha = self->compliance / (step->dt * step->dt);

    for (uint32_t i = 0; i < self->count; i++) {
        const Element *el = &self->elements[i];
        const float *m = el->inverse;
        Vec3 d1 = vec3_sub(x[el->b], x[el->a]), d2 = vec3_sub(x[el->c], x[el->a]);
        /* Deformation: the columns f1 and f2 are where the rest axes went. */
        Vec3 f1 = vec3_scale(d1, m[0]);
        Vec3 f2 = vec3_add(vec3_scale(d1, m[1]), vec3_scale(d2, m[3]));
        /* Green strain, and the energy per unit of compliance. */
        float sxx = (vec3_dot(f1, f1) - 1) / 2, syy = (vec3_dot(f2, f2) - 1) / 2;
        float sxy = vec3_dot(f1, f2) / 2, trace = sxx + syy;
        float energy = el->rest_area * (sxx * sxx + syy * syy + 2 * sxy * sxy
                                        + self->area * trace * trace);
        if (!(energy > 1e-14f)) continue;
        float constraint = __builtin_sqrtf(2 * energy);

        /* Gradient of the energy: rest area x 2 F (strain + area x trace), then by the
         * rest shape, then divided by the constraint. */
        float pxx = sxx + self->area * trace, pyy = syy + self->area * trace;
        Vec3 p1 = vec3_add(vec3_scale(f1, pxx), vec3_scale(f2, sxy));
        Vec3 p2 = vec3_add(vec3_scale(f1, sxy), vec3_scale(f2, pyy));
        float scale = 2 * el->rest_area / constraint;
        Vec3 gb = vec3_scale(vec3_add(vec3_scale(p1, m[0]), vec3_scale(p2, m[1])), scale);
        Vec3 gc = vec3_scale(p2, m[3] * scale);
        Vec3 ga = vec3_scale(vec3_add(gb, gc), -1);

        float sum = w[el->a] * vec3_dot(ga, ga) + w[el->b] * vec3_dot(gb, gb)
                  + w[el->c] * vec3_dot(gc, gc) + alpha;
        if (!(sum > 0)) continue;
        float delta = (-constraint - alpha * self->lambda[i]) / sum;
        self->lambda[i] += delta;
        x[el->a] = vec3_add(x[el->a], vec3_scale(ga, delta * w[el->a]));
        x[el->b] = vec3_add(x[el->b], vec3_scale(gb, delta * w[el->b]));
        x[el->c] = vec3_add(x[el->c], vec3_scale(gc, delta * w[el->c]));
    }
}

const ConstraintType stretch_fem_constraint = {
    .name = "stretch-fem",
    .params = params,
    .param_count = PARAM_COUNT,
    .create = create,
    .destroy = destroy,
    .begin = begin,
    .solve = solve,
};
