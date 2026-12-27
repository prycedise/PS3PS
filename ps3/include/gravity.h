#ifndef GRAVITY_H
#define GRAVITY_H

#include "spus.h"

typedef struct {
	float gravity, softening, dt;
	u32 steps_per_frame;
	u32 workers;            /* 1..MAX_WORKERS */
} gravity_settings;

/* count is at most MAX_GRAVITY_PARTICLES. body: x, y, mass, reserved for each particle; velocity: vx, vy. Copies both.
 * Returns 0 if the SPUs stopped answering. */
int gravity_load(const gravity_settings *settings, u32 count, const float *body, const float *velocity);

/* Advances one frame and writes x, y pairs. Returns 0 if the SPUs stopped answering. */
int gravity_frame_compute(solver_frame *frame, float *positions);

/* As a node of a cluster, which moves the particles itself and has us work out accelerations.
 * The arrays are padded to a multiple of CHUNK, and so are from and to. There can be up to
 * MAX_GRAVITY_PARTICLES. x and y must be 16-byte aligned. The results are valid until the next call.
 * Both return 0 if the SPUs stopped answering. */
int gravity_node_load(float gravity, float softening, u32 padded_count, const float *masses);
int gravity_node_accelerate(u32 from, u32 to, const float *all_x, const float *all_y,
	const float **result_x, const float **result_y);

#endif
