/* What the PPU and SPU programs share about rigid bodies. Addresses are main-memory effective
 * addresses. The method is that of the stand-in's RigidSolver.cs. */
#ifndef RIGID_JOB_H
#define RIGID_JOB_H

#include <stdint.h>

#define RIGID_MAX_BODIES    2000
#define RIGID_NOBODY        2047    /* stands for every fixed body while solving: nothing moves it */
#define RIGID_MAX_CONTACTS  24576   /* shared out equally among the workers; more are ignored */
#define RIGID_MAX_GROUPS    12288   /* of up to 4 contacts */

/* Bodies are kept as separate arrays of 16 bytes each. */
typedef struct { float x, y, angle, reserved; } rigid_pose_t;
typedef struct { float vx, vy, spin, reserved; } rigid_motion_t;
typedef struct { float half_width, half_height, inverse_mass, inverse_inertia; } rigid_shape_t; /* fixed: 0, 0 */
typedef struct { float friction, bounce, reserved[2]; } rigid_surface_t;

typedef struct {
	float ax, ay, bx, by;           /* from each centre to the contact */
	float separation;               /* minus the arms' share, so it can be updated cheaply */
	float normal_mass, tangent_mass;/* 0 if there is no such point */
	float normal_impulse, tangent_impulse, largest_impulse;
	float approach_speed;           /* before solving; negative if approaching */
} rigid_point_t;

/* Everything about one contact is a 4-byte number, so that turning 4 contacts on their side
 * gives a group: one vector for each number. */
typedef struct {
	uint32_t bodies;                /* a << 16 | b */
	uint32_t slot;                  /* where to remember its impulses */
	float nx, ny;                   /* from a to b */
	float friction, bounce;
	float mass_a, inertia_a, mass_b, inertia_b; /* inverse */
	rigid_point_t points[2];
} rigid_contact_t;

/* What the next step needs to start from this one's answer. Sorted by body. */
typedef struct {
	uint32_t bodies;                /* a << 16 | b, with the real numbers of fixed bodies */
	uint32_t features[2];           /* which corners and edges met; 0 = no such point */
	uint32_t reserved;
	float normal[2], tangent[2];    /* impulses */
} rigid_memory_t;

typedef struct { uint32_t contacts, reserved[3]; } rigid_count_t;
typedef struct { float x, y; uint32_t groups, reserved; } rigid_result_t; /* impulse of the pointer's spring */

typedef struct {
	uint32_t count;                 /* bodies */
	uint32_t worker, workers;
	uint32_t from, to;              /* bodies whose contacts with later ones this SPU finds */
	uint32_t capacity;              /* contacts per worker */
	uint32_t poses, motions, shapes, surfaces;
	uint32_t contacts, counts;      /* worker w writes from w * capacity on */
	uint32_t old_memory, new_memory;
	uint32_t old_count;             /* entries of this worker in old_memory */
	uint32_t groups, result;
	float dt, gravity;
	uint32_t substeps;
	uint32_t held;                  /* body that the pointer holds, or RIGID_NOBODY */
	float held_x, held_y;           /* where, in the body's own frame */
	float held_impulse_x, held_impulse_y;
	float pointer_x, pointer_y;
} rigid_job_t;

#endif
