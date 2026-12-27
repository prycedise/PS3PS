/* Shared by the PPU and SPU programs. All addresses are main-memory effective addresses. */
#ifndef JOB_H
#define JOB_H

#include <stdint.h>
#include "liquid_job.h"
#include "rigid_job.h"

#define MAX_WORKERS     6
/* x, y and mass of every particle take 96 KB of an SPU's 256 KB at this size. */
#define MAX_PARTICLES   8192
/* Gravity can come from more, which the SPUs fetch in parts. Every step at this size takes seconds. */
#define MAX_GRAVITY_PARTICLES   131072
/* Work is split, and arrays are padded, in units of one 128-byte cache line of floats. */
#define CHUNK           32

/* Commands, sent as the value of SPU signal 1. The SPU fetches its job, does the work and
 * answers through its job_done. */
#define COMMAND_QUIT            1   /* exit the thread; no answer */
#define COMMAND_GRAVITY_LOAD    2   /* fetch the masses */
#define COMMAND_GRAVITY_FORCES  3   /* fetch positions, compute accelerations from..to */
#define COMMAND_LIQUID_LOAD     4   /* fetch the obstacles */
#define COMMAND_LIQUID_PREDICT  5   /* from_x, vx -> x, place */
#define COMMAND_LIQUID_SORT     6   /* place -> order, cells, split; for one SPU only */
#define COMMAND_LIQUID_GATHER   7   /* unsorted, order -> sorted */
#define COMMAND_LIQUID_PRESSURE 8   /* x -> pressure; keeps x for the next command */
#define COMMAND_LIQUID_SHIFT    9   /* pressure -> x */
#define COMMAND_LIQUID_VELOCITY 10  /* x, from_x -> vx */
/* For bodies among the liquid */
#define COMMAND_BODIES_FIRST    11
#define COMMAND_BODIES_PREDICT  11  /* vx -> state; comes before the same for liquid */
#define COMMAND_BODIES_LABEL    12  /* sorted id -> where, tags; for one SPU only */
#define COMMAND_BODIES_NEAR     13  /* state -> candidates */
#define COMMAND_BODIES_TOUCH    14  /* state -> touching, poses */
#define COMMAND_BODIES_CONTACT  15  /* those -> contact */
#define COMMAND_BODIES_HOLD     16  /* x, contact -> state, back in shape */
#define COMMAND_RIGID_FIRST     17
#define COMMAND_RIGID_COLLIDE   17  /* bodies -> contacts */
#define COMMAND_RIGID_SOLVE     18  /* contacts -> bodies; for one SPU only */

typedef struct {
	uint32_t count;         /* padded to a multiple of CHUNK; padding has mass 0 */
	uint32_t from, to;      /* this SPU's slice, multiples of CHUNK */
	float gravity;
	float softening_squared;
	uint32_t x, y, mass;    /* inputs */
	uint32_t ax, ay;        /* outputs */
} gravity_job_t;

typedef union {
	gravity_job_t gravity;
	liquid_job_t liquid;
	rigid_job_t rigid;
} __attribute__((aligned(128))) job_t;

/* One cache line each, so that SPUs do not fight over lines. The first 16 bytes are written
 * by a single DMA, after the results. */
typedef struct {
	uint32_t sequence;      /* number of commands completed */
	uint32_t ticks;         /* time the last command took, in timebase ticks */
	uint32_t reserved[30];
} __attribute__((aligned(128))) job_done_t;

#endif
