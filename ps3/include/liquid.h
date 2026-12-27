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
	float x, y, angle, half_width, half_height;
} liquid_body;

/* particles: x, y, vx, vy for each. Copies everything. Returns 0 if the SPUs stopped answering. */
int liquid_load(const liquid_settings *settings, u32 body_count, const liquid_body *bodies,
	u32 count, const float *particles);

/* While down, pulls nearby particles towards x, y. */
void liquid_pointer(int down, float x, float y);

/* Advances one frame and writes x, y pairs. Returns 0 if the SPUs stopped answering. */
int liquid_frame_compute(solver_frame *frame, float *positions);

#endif
