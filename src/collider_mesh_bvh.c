/* A triangle mesh that doesn't move. Triangles are kept in a tree of boxes, so that a
 * search only looks at those nearby. Replaces BVH.cu and parts of
 * BasicPrimitiveTests.cu, which build the tree in parallel and can push the wrong way
 * near sharp edges.
 *
 * The mesh can have openings. Behind the rim of one, a point is neither inside nor
 * outside, so nearest() finds nothing there. */
#include "alloc.h"
#include "angle.h"
#include "vec3.h"

#define NONE UINT32_MAX
#define STACK 64 /* the tree is balanced, so it is at most 33 levels deep */
/* Closer than this to the surface, in metres, the direction to it is mostly rounding. */
#define TOUCHING 1e-5f

typedef struct {
    Vec3 low, high;
    uint32_t right;    /* index of the second child; the first is the next node */
    uint32_t triangle; /* NONE if this node has children */
} Node;

typedef struct {
    Mesh mesh;
    Node *nodes;
    Vec3 *normals;        /* one per triangle */
    uint32_t *neighbours; /* the triangle across each of a triangle's 3 edges, or NONE */
    Vec3 *vertex_normals; /* average around each vertex, weighted by angle */
    uint8_t *rim;         /* 1 if a vertex is at an opening */
} MeshBvh;

static const uint32_t *corners(const MeshBvh *self, uint32_t triangle) {
    return &self->mesh.triangles[triangle * 3];
}

static float axis_of(Vec3 v, int axis) { return axis == 0 ? v.x : axis == 1 ? v.y : v.z; }
static Vec3 vec3_min(Vec3 a, Vec3 b) {
    return (Vec3){a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}
static Vec3 vec3_max(Vec3 a, Vec3 b) {
    return (Vec3){a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}

/* ---- Building ---- */

/* Three times the triangle's center along an axis. */
static float center(const MeshBvh *self, uint32_t triangle, int axis) {
    const uint32_t *v = corners(self, triangle);
    const Vec3 *x = self->mesh.positions;
    return axis_of(x[v[0]], axis) + axis_of(x[v[1]], axis) + axis_of(x[v[2]], axis);
}

/* Reorders the list so that the `middle` smallest triangles along the axis come first. */
static void split(const MeshBvh *self, uint32_t *list, int64_t count, int64_t middle, int axis) {
    int64_t first = 0, last = count - 1;
    while (first < last) {
        float pivot = center(self, list[(first + last) / 2], axis);
        int64_t i = first, j = last;
        while (i <= j) {
            while (center(self, list[i], axis) < pivot) i++;
            while (center(self, list[j], axis) > pivot) j--;
            if (i > j) break;
            uint32_t swap = list[i];
            list[i++] = list[j];
            list[j--] = swap;
        }
        if (middle <= j) last = j;
        else if (middle >= i) first = i;
        else return;
    }
}

/* Adds a node for these triangles and everything under it. Returns the next free node. */
static uint32_t build(MeshBvh *self, uint32_t index, uint32_t *list, uint32_t count) {
    const Vec3 *x = self->mesh.positions;
    Node *node = &self->nodes[index];
    node->low = node->high = x[corners(self, list[0])[0]];
    for (uint32_t i = 0; i < count * 3; i++) {
        Vec3 corner = x[corners(self, list[i / 3])[i % 3]];
        node->low = vec3_min(node->low, corner);
        node->high = vec3_max(node->high, corner);
    }
    node->triangle = count == 1 ? list[0] : NONE;
    if (count == 1) return index + 1;

    Vec3 size = vec3_sub(node->high, node->low);
    int axis = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;
    uint32_t half = count / 2;
    split(self, list, count, half, axis);
    node->right = build(self, index + 1, list, half);
    return build(self, node->right, list + half, count - half);
}

static void find_neighbours(MeshBvh *self, uint32_t *first, uint32_t *next) {
    const Mesh *mesh = &self->mesh;
    const uint32_t *v = mesh->triangles;
    uint32_t sides = mesh->triangle_count * 3;
#define END(side) ((side) % 3 == 2 ? (side) - 2 : (side) + 1)
    /* The sides that start at each vertex form a linked list. */
    for (uint32_t i = 0; i < mesh->vertex_count; i++) first[i] = NONE;
    for (uint32_t s = 0; s < sides; s++) {
        next[s] = first[v[s]];
        first[v[s]] = s;
    }
    /* Across a side is the triangle that has it in the opposite direction. */
    __builtin_memset(self->rim, 0, mesh->vertex_count);
    for (uint32_t s = 0; s < sides; s++) {
        uint32_t other = first[v[END(s)]];
        while (other != NONE && v[END(other)] != v[s]) other = next[other];
        self->neighbours[s] = other == NONE ? NONE : other / 3;
        if (other == NONE) self->rim[v[s]] = self->rim[v[END(s)]] = 1;
    }
#undef END
}

static void find_normals(MeshBvh *self) {
    const Mesh *mesh = &self->mesh;
    __builtin_memset(self->vertex_normals, 0, mesh->vertex_count * sizeof(Vec3));
    for (uint32_t t = 0; t < mesh->triangle_count; t++) {
        const uint32_t *v = corners(self, t);
        Vec3 x[3] = {mesh->positions[v[0]], mesh->positions[v[1]], mesh->positions[v[2]]};
        Vec3 normal = vec3_cross(vec3_sub(x[1], x[0]), vec3_sub(x[2], x[0]));
        float length = vec3_length(normal);
        self->normals[t] = normal = vec3_scale(normal, length > 0 ? 1 / length : 0);
        for (int k = 0; k < 3; k++) {
            Vec3 a = vec3_sub(x[(k + 1) % 3], x[k]), b = vec3_sub(x[(k + 2) % 3], x[k]);
            float angle = angle_of(length, vec3_dot(a, b));
            self->vertex_normals[v[k]] =
                vec3_add(self->vertex_normals[v[k]], vec3_scale(normal, angle));
        }
    }
}

static void destroy(void *data) {
    MeshBvh *self = data;
    wasm_free((void *)self->mesh.positions);
    wasm_free((void *)self->mesh.triangles);
    wasm_free(self->nodes);
    wasm_free(self->normals);
    wasm_free(self->neighbours);
    wasm_free(self->vertex_normals);
    wasm_free(self->rim);
    wasm_free(self);
}

static void *create(const Mesh *mesh, const float *values) {
    (void)values;
    if (!mesh || !mesh->triangle_count) return NULL;
    MeshBvh *self = wasm_alloc(sizeof *self);
    if (!self) return NULL;
    uint32_t vertices = mesh->vertex_count, triangles = mesh->triangle_count;
    size_t positions_size = vertices * sizeof(Vec3);
    size_t sides_size = (size_t)triangles * 3 * sizeof(uint32_t);
    Vec3 *positions = wasm_alloc(positions_size);
    uint32_t *indices = wasm_alloc(sides_size);
    *self = (MeshBvh){
        .mesh = {vertices, triangles, positions, indices},
        .nodes = wasm_alloc(((size_t)triangles * 2 - 1) * sizeof(Node)),
        .normals = wasm_alloc(triangles * sizeof(Vec3)),
        .neighbours = wasm_alloc(sides_size),
        .vertex_normals = wasm_alloc(positions_size),
        .rim = wasm_alloc(vertices),
    };
    uint32_t *first = wasm_alloc(vertices * sizeof *first);
    uint32_t *list = wasm_alloc(sides_size);
    int ok = positions && indices && self->nodes && self->normals && self->neighbours &&
             self->vertex_normals && self->rim && first && list;
    if (ok) {
        __builtin_memcpy(positions, mesh->positions, positions_size);
        __builtin_memcpy(indices, mesh->triangles, sides_size);
        find_neighbours(self, first, list);
        find_normals(self);
        for (uint32_t t = 0; t < triangles; t++) list[t] = t;
        build(self, 0, list, triangles);
    }
    wasm_free(first);
    wasm_free(list);
    if (ok) return self;
    destroy(self);
    return NULL;
}

/* ---- Searching ---- */

/* The part of a triangle that is nearest to a point: its inside, the side that starts at
 * corner k, or corner k itself. */
enum { FACE, SIDE, CORNER = SIDE + 3 };

/* From Ericson, Real-Time Collision Detection, as in NearestPoint. */
static Vec3 nearest_on_triangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c, int *part) {
    Vec3 ab = vec3_sub(b, a), ac = vec3_sub(c, a), bc = vec3_sub(c, b);
    Vec3 ap = vec3_sub(p, a), bp = vec3_sub(p, b), cp = vec3_sub(p, c);
    float d1 = vec3_dot(ab, ap), d2 = vec3_dot(ac, ap);
    float d3 = vec3_dot(ab, bp), d4 = vec3_dot(ac, bp);
    float d5 = vec3_dot(ab, cp), d6 = vec3_dot(ac, cp);
    if (d1 <= 0 && d2 <= 0) return *part = CORNER, a;
    if (d3 >= 0 && d4 <= d3) return *part = CORNER + 1, b;
    if (d6 >= 0 && d5 <= d6) return *part = CORNER + 2, c;

    /* How far the point is inside each side. Using the normal instead of products of the
     * distances above keeps this accurate for points far from the triangle. */
    Vec3 n = vec3_cross(ab, ac);
    float in_ab = vec3_dot(n, vec3_cross(ab, ap));
    float in_bc = vec3_dot(n, vec3_cross(bc, bp));
    float in_ca = vec3_dot(n, vec3_cross(cp, ac));
    if (in_ab <= 0 && d1 >= 0 && d3 <= 0)
        return *part = SIDE, vec3_add(a, vec3_scale(ab, d1 / (d1 - d3)));
    if (in_ca <= 0 && d2 >= 0 && d6 <= 0)
        return *part = SIDE + 2, vec3_add(a, vec3_scale(ac, d2 / (d2 - d6)));
    if (in_bc <= 0)
        return *part = SIDE + 1,
               vec3_add(b, vec3_scale(bc, (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    float total = vec3_dot(n, n);
    *part = FACE;
    return vec3_add(a, vec3_add(vec3_scale(ab, in_ca / total), vec3_scale(ac, in_ab / total)));
}

static float box_distance2(const Node *node, Vec3 p) {
    Vec3 inside = vec3_min(vec3_max(p, node->low), node->high);
    Vec3 d = vec3_sub(p, inside);
    return vec3_dot(d, d);
}

static int nearest(const void *data, Vec3 point, float radius, Hit *hit) {
    const MeshBvh *self = data;
    const Vec3 *x = self->mesh.positions;
    float best = radius * radius;
    uint32_t triangle = NONE;
    int part = FACE;
    Vec3 found = {0};

    struct { uint32_t node; float distance2; } stack[STACK];
    uint32_t size = 1;
    stack[0].node = 0;
    stack[0].distance2 = box_distance2(&self->nodes[0], point);
    while (size) {
        size--;
        if (!(stack[size].distance2 <= best)) continue;
        uint32_t index = stack[size].node;
        const Node *node = &self->nodes[index];
        if (node->triangle != NONE) {
            const uint32_t *v = corners(self, node->triangle);
            int candidate;
            Vec3 q = nearest_on_triangle(point, x[v[0]], x[v[1]], x[v[2]], &candidate);
            Vec3 d = vec3_sub(point, q);
            float distance2 = vec3_dot(d, d);
            if (distance2 > best || (distance2 == best && triangle != NONE)) continue;
            best = distance2;
            triangle = node->triangle;
            part = candidate;
            found = q;
            continue;
        }
        /* Put the nearer child on top, so that it is searched first. */
        float left = box_distance2(&self->nodes[index + 1], point);
        float right = box_distance2(&self->nodes[node->right], point);
        int swap = left < right;
        stack[size].node = swap ? node->right : index + 1;
        stack[size++].distance2 = swap ? right : left;
        stack[size].node = swap ? index + 1 : node->right;
        stack[size++].distance2 = swap ? left : right;
    }
    if (triangle == NONE) return 0;

    /* Which way is out? On a side or a corner, one triangle alone can give the wrong
     * answer, so combine all those that meet there. */
    Vec3 out = self->normals[triangle];
    int rim = 0;
    if (part >= CORNER) {
        uint32_t vertex = corners(self, triangle)[part - CORNER];
        out = self->vertex_normals[vertex];
        rim = self->rim[vertex];
    } else if (part >= SIDE) {
        uint32_t across = self->neighbours[triangle * 3 + (uint32_t)(part - SIDE)];
        if (across == NONE) rim = 1;
        else out = vec3_add(out, self->normals[across]);
    }
    Vec3 offset = vec3_sub(point, found);
    float distance = __builtin_sqrtf(best);
    int inside = vec3_dot(offset, out) < 0;
    if (inside && rim && distance > TOUCHING) return 0;

    Vec3 normal;
    if (distance > TOUCHING) {
        normal = vec3_scale(offset, (inside ? -1 : 1) / distance);
    } else {
        float length = vec3_length(out);
        normal = length > 0 ? vec3_scale(out, 1 / length) : self->normals[triangle];
    }
    *hit = (Hit){.point = found, .normal = normal, .distance = inside ? -distance : distance};
    return 1;
}

static int sweep(const void *data, Vec3 from, Vec3 to, Hit *hit) {
    const MeshBvh *self = data;
    const Vec3 *x = self->mesh.positions;
    Vec3 path = vec3_sub(to, from);
    Vec3 low = vec3_min(from, to), high = vec3_max(from, to);
    float first = 2; /* how far along the path, from 0 to 1 */

    uint32_t stack[STACK], size = 1;
    stack[0] = 0;
    while (size) {
        uint32_t index = stack[--size];
        const Node *node = &self->nodes[index];
        if (!(low.x <= node->high.x && high.x >= node->low.x && low.y <= node->high.y &&
              high.y >= node->low.y && low.z <= node->high.z && high.z >= node->low.z))
            continue;
        if (node->triangle == NONE) {
            stack[size++] = node->right;
            stack[size++] = index + 1;
            continue;
        }
        /* The path enters if it starts in front of the triangle and ends behind it. */
        const uint32_t *v = corners(self, node->triangle);
        Vec3 normal = self->normals[node->triangle];
        float start = vec3_dot(vec3_sub(from, x[v[0]]), normal);
        float end = vec3_dot(vec3_sub(to, x[v[0]]), normal);
        if (!(start >= 0 && end < 0)) continue;
        float t = start / (start - end);
        if (t >= first) continue;

        /* Reach slightly past each side, so that no path slips between two triangles. */
        Vec3 point = vec3_add(from, vec3_scale(path, t));
        Vec3 a = x[v[0]], b = x[v[1]], c = x[v[2]], size = vec3_sub(b, a);
        float reach2 = vec3_dot(size, size);
        size = vec3_sub(c, a);
        reach2 = (reach2 + vec3_dot(size, size)) * 1e-10f;
        int part;
        Vec3 past = vec3_sub(point, nearest_on_triangle(point, a, b, c, &part));
        if (vec3_dot(past, past) > reach2) continue;
        first = t;
        *hit = (Hit){.point = point, .normal = normal, .distance = t * vec3_length(path)};
    }
    return first <= 1;
}

static const Mesh *surface(const void *data) { return &((const MeshBvh *)data)->mesh; }

const ColliderType mesh_bvh_collider = {
    .name = "mesh-bvh",
    .create = create,
    .destroy = destroy,
    .nearest = nearest,
    .sweep = sweep,
    .surface = surface,
};
