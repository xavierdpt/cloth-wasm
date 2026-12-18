#pragma once
#include "sim.h"

/* Keeps the body's sharp edges and corners out of the cloth. Used by the body-contact
 * constraint. See sharp_contact.c. */
typedef struct SharpContact SharpContact;

/* Copies the sharp edges and corners of every mesh collider in the world. Returns NULL
 * if out of memory. */
SharpContact *sharp_new(const World *world, float gap);
void sharp_free(SharpContact *self); /* accepts NULL */

/* Once per substep: lists the cloth edges and triangles that are close to a sharp edge
 * or corner. */
void sharp_begin(SharpContact *self, const World *world);

/* Once per iteration: pushes those cloth edges and triangles out to the gap, with
 * friction. */
void sharp_solve(const SharpContact *self, World *world, float gap, float friction, float depth,
                 float dt);
