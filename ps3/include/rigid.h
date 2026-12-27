#ifndef RIGID_H
#define RIGID_H

#include "spus.h"

typedef struct {
	float gravity, dt;
	u32 steps_per_frame, substeps;
	u32 workers;            /* 1..MAX_WORKERS */
} rigid_settings;

/* A box, or a circle if half_height is 0. Fixed in place if density is 0. */
typedef struct {
	float x, y, angle, half_width, half_height;
	float vx, vy, spin, density, friction, bounce, reserved;
} rigid_body;

/* Copies everything. count is at most RIGID_MAX_BODIES. */
void rigid_load(const rigid_settings *settings, u32 count, const rigid_body *bodies);

/* Pressing on a body takes hold of it; it then follows until the pointer is up. */
void rigid_pointer(int down, float x, float y);

/* Advances one frame and writes x, y, angle, 0 for each body. Returns 0 if the SPUs stopped answering. */
int rigid_frame_compute(solver_frame *frame, float *positions);

/* As a node of a cluster: after rigid_load, puts another body in place of one, and goes one step
 * on. Poses and motions are those of the first count bodies, as in docs/PROTOCOL.md, and
 * come back in arrays that are valid until the next call. body is what the mouse holds, or
 * RIGID_NOBODY, at x and y in its own frame; the impulses are those of the last step and of this one. */
typedef struct { u32 body; float x, y, impulse_x, impulse_y, pointer_x, pointer_y; } rigid_hold;
void rigid_replace(u32 slot, const rigid_body *body);
int rigid_node_step(u32 count, const float *state, rigid_hold *hold, const void **new_poses, const void **new_motions);

#endif
