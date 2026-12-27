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
	float reserved;
} liquid_obstacle_t;

#define GATHERED        5   /* columns that are put in order: x, y, from_x, from_y, id */

/* Where each worker's slice begins in the list of cells. */
typedef struct {
	uint32_t cell_from[7];
	uint32_t cell_count;
} liquid_split_t;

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
} liquid_job_t;

#endif
