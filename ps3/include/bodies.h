/* Solid and soft bodies and ropes among the liquid. Only liquid.c uses this. */
#ifndef BODIES_H
#define BODIES_H

#include "liquid.h"

/* How many places these groups need; see liquid_job.h. */
u32 bodies_places(u32 group_count, const liquid_group *groups);

/* Sets up everything, including the jobs. `liquid` is the number of particles before the first
 * body; both of the pointers are to those of the whole world. */
void bodies_load(const liquid_settings *settings, u32 fixed_count, const liquid_body *fixed,
	u32 group_count, const liquid_group *groups, u32 liquid, const float *particles);

/* The mouse. Call the latter before every substep. Returns whether a body is being held. */
void bodies_pointer(int down, float x, float y);
int bodies_grab(float *vx, float *vy);

/* What to do in each substep, before the liquid is sorted, before it is pressed, and so on.
 * These return 0 if the SPUs stopped answering. */
int bodies_predict(void);
int bodies_find_near(void);
int bodies_touch(void);
int bodies_hold(int last);

/* Writes x, y pairs over those of the particles of bodies. */
void bodies_positions(float *positions);

/* As a node of a cluster: puts the particles of the bodies here, which come after so much liquid,
 * and takes hold of one of them, or of none if held is negative. Call it after bodies_pointer. */
void bodies_place(u32 liquid, const float *state, s32 held);

extern u8 body_tags[MAX_PARTICLES];

#endif