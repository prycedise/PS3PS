#ifndef LIQUID_H
#define LIQUID_H

#include "spus.h"

typedef struct {
	float gravity, dt;
	u32 steps_per_frame, substeps;
	u32 workers;            /* 1..MAX_WORKERS */
	float spacing, viscosity;
} liquid_settings;

/* A fixed box, or a circle if half_height is 0. */
typedef struct {
	float x, y, angle, half_width, half_height, friction;
} liquid_body;

/* A moving body: particles that hold together, as in docs/PROTOCOL.md. */
typedef struct {
	u32 first, count, material;
	float mass, volume, stiffness, friction;
	u32 edge;
} liquid_group;

#define LIQUID_PASSES   3       /* density corrections per substep */

/* particles: x, y, vx, vy for each, with those of the groups at the end. Copies everything.
 * Returns 0 if the SPUs stopped answering. */
int liquid_load(const liquid_settings *settings, u32 body_count, const liquid_body *bodies,
	u32 count, const float *particles, u32 group_count, const liquid_group *groups);

/* While down, drags the moving body at x, y there, or else pulls nearby liquid towards it. */
void liquid_pointer(int down, float x, float y);

/* Advances one frame and writes x, y pairs. Returns 0 if the SPUs stopped answering. */
int liquid_frame_compute(solver_frame *frame, float *positions);

/* As a node of a cluster: after liquid_load with only the particles of the groups, goes one step
 * on with these: x, y, vx, vy for each, first the liquid and then the groups. Writes the first
 * \wanted\ of the liquid and all of the groups to result. held is what the mouse holds, counted from
 * the first particle of the groups, or -1. Returns 0 if the SPUs stopped answering. */
int liquid_node_step(u32 count, u32 liquid, u32 wanted, const float *state, s32 held, int down, float x, float y, float *result);

#endif
