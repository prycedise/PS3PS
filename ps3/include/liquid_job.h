/* What the PPU and SPU programs share about liquids. Addresses are main-memory effective addresses. */
#ifndef LIQUID_JOB_H
#define LIQUID_JOB_H

#include <stdint.h>

/* Particles are sorted by grid cell, row by row, so that a cell and its neighbours to the left
 * and right are one stretch of memory. The grid repeats beyond its edges: far-apart cells may
 * then share a place, which costs a little time but is harmless, as distances are checked. */
#define GRID_COLUMNS    256
#define GRID_ROWS       128
#define GRID_CELLS      (GRID_COLUMNS * GRID_ROWS)

#define MAX_OBSTACLES   256
#define MAX_RANGES      6   /* 3 rows, each cut in two at the grid's edge */

/* The particles of one cell that has any, and where to find everything near them. */
typedef struct {
	uint16_t first, end;
	uint16_t range_count, reserved;
	struct { uint16_t first, end; } ranges[MAX_RANGES];
} liquid_cell_t;

typedef struct {
	float x, y, half_width, half_height;    /* half_height 0 = a circle */
	float sin, cos;
	float reach;                            /* particles beyond this distance cannot touch it */
	float root_friction;                    /* square root */
} liquid_obstacle_t;

#define GATHERED        5   /* columns that are put in order: x, y, from_x, from_y, id */

/* Where each worker's slice begins in the list of cells. */
typedef struct {
	uint32_t cell_from[7];
	uint32_t cell_count;
} liquid_split_t;

/* ---- Solid and soft bodies and ropes among the liquid ----
 *
 * Their particles are sorted into cells along with the liquid, so that it feels them. But what
 * is known about each is kept in the order of the scene, so that a body is one stretch of
 * memory: a "place" is an index there. Every body starts at a multiple of BODY_ALIGN, and
 * the places left over are not used. */
#define MAX_BODY_PLACES     4096
#define MAX_GROUP           2048    /* particles in one body */
#define MAX_GROUPS          240
#define MAX_KNOTS           256
#define MAX_ROPES           (MAX_KNOTS / 2)
#define BODY_ALIGN          8
#define MAX_CANDIDATES      32      /* particles of bodies that might touch one of them */
#define MAX_LINKS           12      /* neighbours within a soft body; about 8 is normal */
#define NOWHERE             0xffff

#define MATERIAL_SOLID      0
#define MATERIAL_SOFT       1
#define MATERIAL_ROPE       2

typedef struct {
	uint16_t first, count;      /* places */
	uint32_t material;
	float inverse_mass;         /* of each particle */
	float inverse_total;        /* of all of them together */
	float reach;                /* mean square distance from the middle */
	float root_friction;
	float part;                 /* soft: how far back to its shape it goes per pass; rope: length of a link */
	float reserved;
} body_group_t;

/* The end of a rope, tied to a body at (u, v) from one of its particles at rest. */
typedef struct {
	uint16_t end, particle;     /* places */
	uint16_t rope, shape;       /* groups */
	float u, v;
	float pull_x, pull_y;       /* how far the rope moved its end; written by the rope's SPU */
	float inverse_total;        /* of the body */
	float reserved;
} body_knot_t;

typedef struct { float x, y, from_x, from_y; } body_state_t;
typedef struct {
	float depth, out_x, out_y;  /* how far inside its body, and the way out of it, at rest */
	uint32_t group;             /* and PINNED */
} body_info_t;
#define PINNED              0x10000
typedef struct { float x, y, sin, cos; } body_pose_t;
typedef struct { float x, y; } body_pair_t;
typedef struct { float volume, weight; } body_share_t; /* weight: 1 / mass; 0 if pinned */

/* A tag says what a sorted particle belongs to: 0 = liquid, or 1 + the group. */
#define TAG_PINNED          255

/* What COMMAND_BODIES_HOLD does, in this order */
#define STAGE_APPLY         1   /* the shifts and contacts */
#define STAGE_ROPES         2
#define STAGE_SHAPES        4
#define STAGE_LAST          8   /* work out the velocities as well */

typedef struct {
	uint32_t count;             /* padded to a multiple of CHUNK */
	uint32_t particles;         /* without the padding */
	uint32_t workers;
	uint32_t from, to;          /* this SPU's slice, multiples of CHUNK */
	uint32_t cell_from, cell_to;/* cells to look at for the slice, as indices into cells */
	uint32_t cells, obstacles, obstacle_count;
	uint32_t x, y;              /* positions being worked out */
	uint32_t from_x, from_y;    /* positions before the substep */
	uint32_t vx, vy;
	uint32_t pressure, place;   /* place: the grid cell of each particle */
	uint32_t order, split;      /* order: 16 bits each, the unsorted index of each sorted particle */
	uint32_t unsorted[GATHERED], sorted[GATHERED];
	float h, gravity;           /* h: length of a substep */
	float spacing, range;
	float density_scale, gradient_scale, softness, viscosity;
	uint32_t pointer_down;
	float pointer_x, pointer_y;

	uint32_t places;            /* of particles of bodies, padded to a multiple of CHUNK; 0 = there are none */
	uint32_t liquid;            /* particles before the first body */
	uint32_t group_count, knot_count;
	uint32_t group_from, group_to; /* this SPU's share of the bodies, */
	uint32_t place_from, place_to; /* and of the places, multiples of CHUNK */
	uint32_t stages;
	uint32_t groups, knots, poses, shares;  /* shares: by tag */
	uint32_t state, info, rest, contact, motion, where; /* by place; where: 16 bits, the sorted index */
	uint32_t touching, candidates, links;
	uint32_t tags;              /* by sorted index, 8 bits */
	uint32_t place_of;          /* by index in the scene, from the first body on: place | tag << 16 */
} liquid_job_t;

#endif
