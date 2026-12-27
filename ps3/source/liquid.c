/* The PPU side of the liquid: only sets things up and tells the SPUs what to do next. The stand-in's LiquidSolver.cs is the same method in C#. */

#include <math.h>
#include <string.h>

#include <ppu-asm.h>

#include "app.h"
#include "bodies.h"
#include "liquid.h"

#define REACH   2.5f    /* range of influence, in particle spacings */

typedef float column[MAX_PARTICLES] CACHE_ALIGNED;

static column storage[8];
/* Before the substep; where gravity takes them; and the latter two sorted by cell. */
static float *start_x = storage[0], *start_y = storage[1];
static float *const moved_x = storage[2], *const moved_y = storage[3];
static float *x = storage[4], *y = storage[5];
static float *const from_x = storage[6], *const from_y = storage[7];
static column vx, vy, pressure;
static u32 place[MAX_PARTICLES] CACHE_ALIGNED;

static u32 ids[2][MAX_PARTICLES] CACHE_ALIGNED;
static u32 *id = ids[0], *sorted_id = ids[1];   /* index in the scene */

static u16 order[MAX_PARTICLES] CACHE_ALIGNED;
static volatile liquid_split_t split CACHE_ALIGNED;
static liquid_cell_t cells[MAX_PARTICLES] CACHE_ALIGNED;
static liquid_obstacle_t obstacles[MAX_OBSTACLES] CACHE_ALIGNED;

static liquid_settings settings;
static u32 count, padded, step;
static int has_bodies, pointer_down;

static void set_particles(u32 n, const float *particles)
{
	u32 k;

	count = n;
	padded = (n + CHUNK - 1) / CHUNK * CHUNK;
	for (k = 0; k < padded; k++) {
		const int real = k < n;
		start_x[k] = real ? particles[k * 4] : 0;
		start_y[k] = real ? particles[k * 4 + 1] : 0;
		vx[k] = real ? particles[k * 4 + 2] : 0;
		vy[k] = real ? particles[k * 4 + 3] : 0;
		id[k] = k;
	}
	for (k = 0; k < settings.workers; k++) {
		liquid_job_t *job = &spu_jobs[k].liquid;
		job->count = padded;
		job->particles = n;
		job->from = slice_start(padded, k, settings.workers);
		job->to = slice_start(padded, k + 1, settings.workers);
	}
}

int liquid_load(const liquid_settings *s, u32 body_count, const liquid_body *bodies, u32 n, const float *particles,
	u32 group_count, const liquid_group *groups)
{
	const float range = REACH * s->spacing, range_squared = range * range;
	const int edge = (int)REACH + 1;
	float density = 0, gradients = 0, density_scale, gradient_scale;
	u32 k;
	int i, j;

	settings = *s;
	step = 0;
	has_bodies = group_count > 0;
	pointer_down = 0;
	for (k = 0; k < body_count; k++) {
		const liquid_body *b = &bodies[k];
		liquid_obstacle_t *o = &obstacles[k];
		o->x = b->x;
		o->y = b->y;
		o->half_width = b->half_width;
		o->half_height = b->half_height;
		o->sin = sinf(b->angle);
		o->cos = cosf(b->angle);
		o->reach = sqrtf(b->half_width * b->half_width + b->half_height * b->half_height) + s->spacing / 2;
		o->root_friction = sqrtf(b->friction);
	}

	/* Measure a square grid at the given spacing, and scale the kernels so that its density is 1. */
	for (i = -edge; i <= edge; i++) {
		for (j = -edge; j <= edge; j++) {
			const float a = 1 - (i * i + j * j) * s->spacing * s->spacing / range_squared;
			if (a > 0) density += a * a * a;
		}
	}
	density_scale = 1 / density;
	gradient_scale = 6 * density_scale;
	for (i = -edge; i <= edge; i++) {
		for (j = -edge; j <= edge; j++) {
			const float a = 1 - sqrtf(i * i + j * j) * s->spacing / range;
			const float g = gradient_scale * a * a / range; /* times the distance, which cancels */
			if (a > 0 && (i || j)) gradients += g * g;
		}
	}

	for (k = 0; k < settings.workers; k++) {
		liquid_job_t *job = &spu_jobs[k].liquid;
		memset(job, 0, sizeof(*job));
		job->workers = settings.workers;
		job->cells = ADDRESS(cells);
		job->obstacles = ADDRESS(obstacles);
		job->obstacle_count = body_count;
		job->from_x = ADDRESS(from_x);
		job->from_y = ADDRESS(from_y);
		job->vx = ADDRESS(vx);
		job->vy = ADDRESS(vy);
		job->pressure = ADDRESS(pressure);
		job->place = ADDRESS(place);
		job->order = ADDRESS(order);
		job->split = ADDRESS(&split);
		job->h = s->dt / s->substeps;
		job->gravity = s->gravity;
		job->spacing = s->spacing;
		job->range = range;
		job->density_scale = density_scale;
		job->gradient_scale = gradient_scale;
		job->softness = 0.1f * gradients; /* keeps lone pairs from being flung apart */
		job->viscosity = s->viscosity;
	}
	set_particles(n, particles);
	bodies_load(s, body_count, bodies, group_count, groups, group_count ? groups[0].first : n, particles);
	return spus_run(COMMAND_LIQUID_LOAD, settings.workers);
}

void liquid_pointer(int down, float px, float py)
{
	u32 i;
	pointer_down = down;
	bodies_pointer(down, px, py);
	for (i = 0; i < settings.workers; i++) {
		liquid_job_t *job = &spu_jobs[i].liquid;
		job->pointer_down = down;
		job->pointer_x = px;
		job->pointer_y = py;
	}
}

/* Has the SPUs sort moved_x and start_x into x and from_x, and list the cells. */
static int sort_into_cells(void)
{
	const u32 unsorted[GATHERED] = { ADDRESS(moved_x), ADDRESS(moved_y), ADDRESS(start_x), ADDRESS(start_y), ADDRESS(id) };
	const u32 sorted[GATHERED] = { ADDRESS(x), ADDRESS(y), ADDRESS(from_x), ADDRESS(from_y), ADDRESS(sorted_id) };
	u32 i, *t;

	if (!spus_run(COMMAND_LIQUID_SORT, 1)) return 0;
	for (i = 0; i < settings.workers; i++) {
		liquid_job_t *job = &spu_jobs[i].liquid;
		job->cell_from = split.cell_from[i];
		job->cell_to = split.cell_count;
		memcpy(job->unsorted, unsorted, sizeof(unsorted));
		memcpy(job->sorted, sorted, sizeof(sorted));
	}
	if (!spus_run(COMMAND_LIQUID_GATHER, settings.workers)) return 0;
	t = id;
	id = sorted_id;
	sorted_id = t;
	return 1;
}

static void swap(float **a, float **b)
{
	float *const t = *a;
	*a = *b;
	*b = t;
}

static int substep(u64 *sorting)
{
	u64 sort_start;
	u32 i;
	const int holding = has_bodies && bodies_grab(vx, vy);

	for (i = 0; i < settings.workers; i++) {
		liquid_job_t *job = &spu_jobs[i].liquid;
		job->from_x = ADDRESS(start_x);
		job->from_y = ADDRESS(start_y);
		job->x = ADDRESS(moved_x);
		job->y = ADDRESS(moved_y);
		job->pointer_down = pointer_down && !holding;
	}
	if (has_bodies && !bodies_predict()) return 0;
	if (!spus_run(COMMAND_LIQUID_PREDICT, settings.workers)) return 0;

	sort_start = __gettime();
	if (!sort_into_cells()) return 0;
	if (has_bodies && !bodies_find_near()) return 0;
	*sorting += __gettime() - sort_start;

	for (i = 0; i < settings.workers; i++) {
		liquid_job_t *job = &spu_jobs[i].liquid;
		job->from_x = ADDRESS(from_x);
		job->from_y = ADDRESS(from_y);
		job->x = ADDRESS(x);
		job->y = ADDRESS(y);
	}
	for (i = 0; i < LIQUID_PASSES; i++) {
		if (has_bodies && !bodies_touch()) return 0;
		if (!spus_run(COMMAND_LIQUID_PRESSURE, settings.workers)) return 0;
		if (!spus_run(COMMAND_LIQUID_SHIFT, settings.workers)) return 0;
		if (has_bodies && !bodies_hold(i == LIQUID_PASSES - 1)) return 0;
	}
	if (!spus_run(COMMAND_LIQUID_VELOCITY, settings.workers)) return 0;
	swap(&x, &start_x);
	swap(&y, &start_y);
	return 1;
}

int liquid_node_step(u32 n, u32 liquid, u32 wanted, const float *state, s32 held, int down, float px, float py, float *result)
{
	static float middle[MAX_PARTICLES * 2]; /* only those of bodies are used */
	u64 sorting = 0;
	u32 i;

	set_particles(n, state);
	liquid_pointer(down, px, py);
	if (has_bodies) bodies_place(liquid, state + liquid * 4, held);
	for (i = 0; i < settings.substeps && !app_quitting; i++)
		if (!substep(&sorting)) return 0;
	if (has_bodies) bodies_positions(middle);
	for (i = 0; i < n; i++) {
		const u32 from = id[i];
		float *const to = &result[(from < wanted ? from : wanted + from - liquid) * 4];
		if (from >= wanted && from < liquid) continue;
		to[0] = from < liquid ? start_x[i] : middle[from * 2];
		to[1] = from < liquid ? start_y[i] : middle[from * 2 + 1];
		to[2] = vx[i];
		to[3] = vy[i];
	}
	return 1;
}

int liquid_frame_compute(solver_frame *frame, float *positions)
{
	const u64 start = __gettime();
	u64 sorting = 0;
	u32 i;

	spus_reset_times();
	for (i = 0; i < settings.steps_per_frame * settings.substeps && !app_quitting; i++)
		if (!substep(&sorting)) return 0;
	spus_report(frame, __gettime() - start, sorting);
	step += settings.steps_per_frame;
	frame->step = step;

	for (i = 0; i < count; i++) {
		positions[id[i] * 2] = start_x[i];
		positions[id[i] * 2 + 1] = start_y[i];
	}
	if (has_bodies) bodies_positions(positions);
	return 1;
}
