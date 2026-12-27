/* Gravity: accelerations of a slice of the particles due to all of them.
 *
 * Up to MAX_PARTICLES fit in our memory. A node of a cluster can get more; then each block of the
 * slice meets them in parts of MAX_PARTICLES. Fetching a part takes far less time than using it. */

#include "solver.h"

#define BLOCK       2048    /* particles of the slice that are worked on at a time */

/* What pulls */
static vec_float4 *const x = big[0];
static vec_float4 *const y = big[1];
static vec_float4 *const mass = big[2];
/* What is pulled, if it is not among the above */
static float *const own_x = (float *)big[3];
static float *const own_y = (float *)big[3] + BLOCK;
/* The results */
static float *const ax = (float *)big[3] + 2 * BLOCK;
static float *const ay = (float *)big[3] + 3 * BLOCK;

_Static_assert(4 * BLOCK <= MAX_PARTICLES, "big[3] is too small");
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

/* Adds the pull of the first `sources` particles in our memory to ax and ay. */
static void attract(const float *to_x, const float *to_y, uint32_t n, uint32_t sources)
{
	const vec_float4 zero = spu_splats(0.0f), one = spu_splats(1.0f), more = spu_splats(1.5f);
	const vec_float4 softening = spu_splats(job.gravity.softening_squared);
	const uint32_t vectors = sources / 4;
	uint32_t i, j;

	for (i = 0; i < n; i++) {
		const vec_float4 px = spu_splats(to_x[i]);
		const vec_float4 py = spu_splats(to_y[i]);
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
		ax[i] += job.gravity.gravity * add_up(sum_x0 + sum_x1 + sum_x2 + sum_x3 + sum_x4 + sum_x5 + sum_x6 + sum_x7);
		ay[i] += job.gravity.gravity * add_up(sum_y0 + sum_y1 + sum_y2 + sum_y3 + sum_y4 + sum_y5 + sum_y6 + sum_y7);
	}
}

/* The loop may run on for a chunk; nothing there may pull. */
static void clear_after(uint32_t sources)
{
	uint32_t i;
	for (i = sources / 4; i % AT_ONCE != 0; i++) mass[i] = spu_splats(0.0f);
}

static void get_positions(uint32_t from, uint32_t n)
{
	get(x, job.gravity.x + from * 4, n * 4);
	get(y, job.gravity.y + from * 4, n * 4);
}

void gravity_command(uint32_t command)
{
	const gravity_job_t *g = &job.gravity;
	const int all_fit = g->count <= MAX_PARTICLES;
	uint32_t at, part, i;

	if (command == COMMAND_GRAVITY_LOAD) {
		if (!all_fit) return; /* the masses will come with the positions */
		get(mass, g->mass, g->count * 4);
		wait_for_dma();
		clear_after(g->count);
		return;
	}
	if (g->from == g->to) return;

	if (all_fit) get_positions(0, g->count);
	for (at = g->from; at < g->to; at += BLOCK) {
		const uint32_t n = g->to - at < BLOCK ? g->to - at : BLOCK;

		if (!all_fit) {
			get(own_x, g->x + at * 4, n * 4);
			get(own_y, g->y + at * 4, n * 4);
		}
		wait_for_dma(); /* the previous block must have left the buffers */
		for (i = 0; i < n; i++) ax[i] = ay[i] = 0;

		if (all_fit) {
			attract((const float *)x + at, (const float *)y + at, n, g->count);
		} else {
			for (part = 0; part < g->count; part += MAX_PARTICLES) {
				const uint32_t sources = g->count - part < MAX_PARTICLES ? g->count - part : MAX_PARTICLES;
				get_positions(part, sources);
				get(mass, g->mass + part * 4, sources * 4);
				wait_for_dma();
				clear_after(sources);
				attract(own_x, own_y, n, sources);
			}
		}
		put(ax, g->ax + at * 4, n * 4);
		put(ay, g->ay + at * 4, n * 4);
	}
}
