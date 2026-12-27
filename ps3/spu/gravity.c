/* Gravity: accelerations of a slice of the particles due to all of them. */

#include "solver.h"

#define OUT_BLOCK   512     /* results are sent in blocks of this many particles */

static vec_float4 *const x = big[0];
static vec_float4 *const y = big[1];
static vec_float4 *const mass = big[2];
static float ax[OUT_BLOCK] __attribute__((aligned(128)));
static float ay[OUT_BLOCK] __attribute__((aligned(128)));

#define AT_ONCE     16      /* vectors per turn of the loop; two chunks */

/* Vector n of four sources acting on particle (px, py), added to sum k. The estimate e of
 * 1 / distance is good to 12 bits. Correcting its cube, which is what we need, takes one
 * operation less than correcting e first, and is as good as single precision allows. */
#define ATTRACT(n, k) do { \
		vec_float4 dx = spu_sub(x[j + n], px); \
		vec_float4 dy = spu_sub(y[j + n], py); \
		vec_float4 r2 = spu_madd(dx, dx, spu_madd(dy, dy, softening)); \
		vec_float4 e = spu_rsqrte(r2); \
		vec_float4 e2 = spu_mul(e, e); \
		vec_float4 error = spu_nmsub(r2, e2, one); \
		vec_float4 cube = spu_mul(spu_mul(mass[j + n], e), e2); \
		vec_float4 pull = spu_madd(spu_mul(cube, error), more, cube); \
		sum_x##k = spu_madd(dx, pull, sum_x##k); \
		sum_y##k = spu_madd(dy, pull, sum_y##k); \
	} while (0)

static void accelerate(uint32_t from, uint32_t n)
{
	const vec_float4 zero = spu_splats(0.0f), one = spu_splats(1.0f), more = spu_splats(1.5f);
	const vec_float4 softening = spu_splats(job.gravity.softening_squared);
	const uint32_t vectors = job.gravity.count / 4;
	uint32_t i, j;

	for (i = 0; i < n; i++) {
		const vec_float4 px = spu_splats(((const float *)x)[from + i]);
		const vec_float4 py = spu_splats(((const float *)y)[from + i]);
		vec_float4 sum_x0 = zero, sum_x1 = zero, sum_x2 = zero, sum_x3 = zero;
		vec_float4 sum_x4 = zero, sum_x5 = zero, sum_x6 = zero, sum_x7 = zero;
		vec_float4 sum_y0 = zero, sum_y1 = zero, sum_y2 = zero, sum_y3 = zero;
		vec_float4 sum_y4 = zero, sum_y5 = zero, sum_y6 = zero, sum_y7 = zero;

		/* This many independent vectors at a time keep the pipeline full despite its latency. */
		for (j = 0; j < vectors; j += AT_ONCE) {
			ATTRACT(0, 0); ATTRACT(1, 1); ATTRACT(2, 2); ATTRACT(3, 3);
			ATTRACT(4, 4); ATTRACT(5, 5); ATTRACT(6, 6); ATTRACT(7, 7);
			ATTRACT(8, 0); ATTRACT(9, 1); ATTRACT(10, 2); ATTRACT(11, 3);
			ATTRACT(12, 4); ATTRACT(13, 5); ATTRACT(14, 6); ATTRACT(15, 7);
		}
		ax[i] = job.gravity.gravity * add_up(sum_x0 + sum_x1 + sum_x2 + sum_x3 + sum_x4 + sum_x5 + sum_x6 + sum_x7);
		ay[i] = job.gravity.gravity * add_up(sum_y0 + sum_y1 + sum_y2 + sum_y3 + sum_y4 + sum_y5 + sum_y6 + sum_y7);
	}
}

void gravity_command(uint32_t command)
{
	const gravity_job_t *g = &job.gravity;
	uint32_t at;

	if (command == COMMAND_GRAVITY_LOAD) {
		uint32_t i;
		get(mass, g->mass, g->count * 4);
		wait_for_dma();
		/* The loop may run on for a chunk; nothing there may pull. */
		for (i = g->count / 4; i % AT_ONCE != 0; i++) mass[i] = spu_splats(0.0f);
		return;
	}

	get(x, g->x, g->count * 4);
	get(y, g->y, g->count * 4);
	wait_for_dma();
	for (at = g->from; at < g->to; at += OUT_BLOCK) {
		uint32_t n = g->to - at < OUT_BLOCK ? g->to - at : OUT_BLOCK;
		wait_for_dma(); /* the previous block must have left the buffers */
		accelerate(at, n);
		put(ax, g->ax + at * 4, n * 4);
		put(ay, g->ay + at * 4, n * 4);
	}
}
