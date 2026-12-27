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

#endif
