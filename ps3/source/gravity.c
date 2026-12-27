/* The PPU side of the solver: integrates, and hands the force calculation to the SPUs.
 * The equations are in docs/PROTOCOL.md; the stand-in's GravitySolver.cs is the same thing in C#. */

#include <ppu-asm.h>

#include "app.h"
#include "gravity.h"

static float x[MAX_GRAVITY_PARTICLES] CACHE_ALIGNED, y[MAX_GRAVITY_PARTICLES] CACHE_ALIGNED;
static float vx[MAX_GRAVITY_PARTICLES] CACHE_ALIGNED, vy[MAX_GRAVITY_PARTICLES] CACHE_ALIGNED;
/* These also serve when we are a node of a cluster. */
static float ax[MAX_GRAVITY_PARTICLES] CACHE_ALIGNED, ay[MAX_GRAVITY_PARTICLES] CACHE_ALIGNED;
static float mass[MAX_GRAVITY_PARTICLES] CACHE_ALIGNED;

static gravity_settings settings;
static u32 count, padded, step;

int gravity_load(const gravity_settings *s, u32 n, const float *body, const float *velocity)
{
	u32 i;

	settings = *s;
	count = n;
	padded = (n + CHUNK - 1) / CHUNK * CHUNK;
	step = 0;

	for (i = 0; i < padded; i++) {
		const int real = i < n;
		x[i] = real ? body[i * 4] : 0;
		y[i] = real ? body[i * 4 + 1] : 0;
		mass[i] = real ? body[i * 4 + 2] : 0;
		vx[i] = real ? velocity[i * 2] : 0;
		vy[i] = real ? velocity[i * 2 + 1] : 0;
	}

	for (i = 0; i < settings.workers; i++) {
		gravity_job_t *job = &spu_jobs[i].gravity;
		job->count = padded;
		job->from = slice_start(padded, i, settings.workers);
		job->to = slice_start(padded, i + 1, settings.workers);
		job->gravity = settings.gravity;
		job->softening_squared = settings.softening * settings.softening;
		job->x = ADDRESS(x);
		job->y = ADDRESS(y);
		job->mass = ADDRESS(mass);
		job->ax = ADDRESS(ax);
		job->ay = ADDRESS(ay);
	}
	return spus_run(COMMAND_GRAVITY_LOAD, settings.workers) &&
		spus_run(COMMAND_GRAVITY_FORCES, settings.workers);
}

static void add_scaled(float *restrict to, const float *restrict from, float scale)
{
	u32 i;
	for (i = 0; i < padded; i++) to[i] += from[i] * scale;
}

int gravity_frame_compute(solver_frame *frame, float *positions)
{
	const float dt = settings.dt;
	const u64 start = __gettime();
	u64 force = 0;
	u32 i, s;

	spus_reset_times();
	for (s = 0; s < settings.steps_per_frame && !app_quitting; s++) {
		u64 force_start;

		add_scaled(vx, ax, dt / 2);
		add_scaled(vy, ay, dt / 2);
		add_scaled(x, vx, dt);
		add_scaled(y, vy, dt);

		force_start = __gettime();
		if (!spus_run(COMMAND_GRAVITY_FORCES, settings.workers)) return 0;
		force += __gettime() - force_start;

		add_scaled(vx, ax, dt / 2);
		add_scaled(vy, ay, dt / 2);
	}
	spus_report(frame, __gettime() - start, force);
	step += settings.steps_per_frame;
	frame->step = step;

	for (i = 0; i < count; i++) {
		positions[i * 2] = x[i];
		positions[i * 2 + 1] = y[i];
	}
	return 1;
}

int gravity_node_load(float gravity, float softening, u32 n, const float *masses)
{
	u32 i;

	settings.workers = MAX_WORKERS;
	for (i = 0; i < n; i++) mass[i] = masses[i];
	for (i = 0; i < MAX_WORKERS; i++) {
		gravity_job_t *job = &spu_jobs[i].gravity;
		job->count = n;
		job->gravity = gravity;
		job->softening_squared = softening * softening;
		job->mass = ADDRESS(mass);
		job->ax = ADDRESS(ax);
		job->ay = ADDRESS(ay);
	}
	return spus_run(COMMAND_GRAVITY_LOAD, MAX_WORKERS);
}

int gravity_node_accelerate(u32 from, u32 to, const float *all_x, const float *all_y,
	const float **result_x, const float **result_y)
{
	u32 i;

	for (i = 0; i < MAX_WORKERS; i++) {
		gravity_job_t *job = &spu_jobs[i].gravity;
		job->from = from + slice_start(to - from, i, MAX_WORKERS);
		job->to = from + slice_start(to - from, i + 1, MAX_WORKERS);
		job->x = ADDRESS(all_x);
		job->y = ADDRESS(all_y);
	}
	*result_x = ax + from;
	*result_y = ay + from;
	return spus_run(COMMAND_GRAVITY_FORCES, MAX_WORKERS);
}