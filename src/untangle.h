#pragma once
#include "sim.h"

/* Repairs places where the cloth already passes through itself. Used by the
 * self-collision constraint. See untangle.c. */
typedef struct Untangle Untangle;

/* Returns NULL if out of memory. The mesh must have at least one triangle. */
Untangle *untangle_new(const Mesh *rest);
void untangle_free(Untangle *self); /* accepts NULL */

/* Finds every place where an edge of the cloth passes through one of its triangles, and
 * moves the vertices around them to undo it. Moves x0 along with x, so that the repair
 * adds no speed. Returns how many crossings it found, and sets *left to how many
 * remain. */
uint32_t untangle(Untangle *self, Particles *cloth, const Mesh *rest, uint32_t *left);
