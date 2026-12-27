/* What the liquid and the bodies among it share on an SPU: memory, and the obstacles. */
#ifndef SPU_LIQUID_H
#define SPU_LIQUID_H

#include "solver.h"

#define OUT_BLOCK       512     /* results are sent in blocks of this many particles */
#define CELL_BLOCK      128     /* cells fetched at once */
#define MAX_NEARBY      256     /* vectors; about 17 is normal. More are left out. */

/* more[]: first buffers that only last as long as a command, then the obstacles and cells,
 * which must survive, then another buffer. */
#define SCRATCH_VECTORS (4 * MAX_NEARBY + 2 * (OUT_BLOCK / 4))
#define EXTRA_AT        (SCRATCH_VECTORS + MAX_OBSTACLES * 2 + CELL_BLOCK * 2)
#define EXTRA_VECTORS   (MORE_VECTORS - EXTRA_AT)
static liquid_obstacle_t *const obstacles __attribute__((unused)) = (liquid_obstacle_t *)(more + SCRATCH_VECTORS);
static liquid_cell_t *const cells __attribute__((unused)) = (liquid_cell_t *)(more + SCRATCH_VECTORS + MAX_OBSTACLES * 2);
_Static_assert(sizeof(liquid_obstacle_t) == 32 && sizeof(liquid_cell_t) == 32, "layout");
_Static_assert(EXTRA_VECTORS >= MAX_NEARBY, "too much for more[]");

#define L job.liquid

static inline __attribute__((always_inline)) vec_float4 at_least(vec_float4 v, vec_float4 least)
{
	return spu_sel(v, least, spu_cmpgt(least, v));
}

static inline __attribute__((always_inline)) vec_float4 at_most(vec_float4 v, vec_float4 most)
{
	return spu_sel(v, most, spu_cmpgt(v, most));
}

static inline __attribute__((always_inline)) vec_float4 size_of(vec_float4 v)
{
	return spu_andc(v, (vec_float4)spu_splats(0x80000000u));
}

static inline __attribute__((always_inline)) vec_int4 round_down(vec_float4 v)
{
	const vec_int4 i = spu_convts(v, 0);
	return spu_add(i, (vec_int4)spu_cmpgt(spu_convtf(i, 0), v)); /* the mask is -1 */
}

/* Where an obstacle pushes these four particles. Returns which of them are in it. */
static inline vec_uint4 push_from(const liquid_obstacle_t *o, vec_float4 vx, vec_float4 vy, vec_float4 *to_x, vec_float4 *to_y)
{
	const vec_float4 zero = spu_splats(0.0f), tiny = spu_splats(1e-12f);
	const vec_uint4 sign = spu_splats(0x80000000u);
	const vec_float4 radius = spu_splats(L.spacing / 2);
	const vec_float4 ox = spu_splats(o->x), oy = spu_splats(o->y), reach = spu_splats(o->reach);
	const vec_float4 dx = spu_sub(vx, ox), dy = spu_sub(vy, oy);
	const vec_float4 d2 = spu_madd(dx, dx, spu_mul(dy, dy));
	vec_uint4 hit = spu_cmpgt(spu_mul(reach, reach), d2);

	if (spu_extract(spu_gather(hit), 0) == 0) return hit;
	if (o->half_height == 0) {
		const vec_float4 scale = spu_mul(inverse_root(at_least(d2, tiny)), reach);
		*to_x = spu_madd(dx, scale, ox);
		*to_y = spu_madd(dy, scale, oy);
	} else {
		const vec_float4 sin = spu_splats(o->sin), cos = spu_splats(o->cos);
		const vec_float4 width = spu_splats(o->half_width), height = spu_splats(o->half_height);
		const vec_float4 u = spu_madd(cos, dx, spu_mul(sin, dy));
		const vec_float4 v = spu_nmsub(sin, dx, spu_mul(cos, dy));
		const vec_float4 size_u = size_of(u), size_v = size_of(v);
		const vec_float4 gap_u = spu_sub(size_u, width), gap_v = spu_sub(size_v, height);
		const vec_uint4 corner = spu_and(spu_cmpgt(gap_u, zero), spu_cmpgt(gap_v, zero));
		const vec_uint4 by_u = spu_cmpgt(gap_u, gap_v);
		const vec_float4 gap2 = at_least(spu_madd(gap_u, gap_u, spu_mul(gap_v, gap_v)), tiny);
		const vec_float4 inverse = inverse_root(gap2);
		const vec_float4 distance = spu_mul(gap2, inverse);
		const vec_float4 push = spu_mul(spu_sub(radius, distance), inverse);
		vec_float4 new_u, new_v;

		hit = spu_and(hit, spu_and(spu_cmpgt(radius, gap_u), spu_cmpgt(radius, gap_v)));
		hit = spu_andc(hit, spu_andc(corner, spu_cmpgt(radius, distance)));
		new_u = spu_sel(size_u, spu_add(width, radius), by_u);
		new_v = spu_sel(spu_add(height, radius), size_v, by_u);
		new_u = spu_sel(new_u, spu_madd(gap_u, push, size_u), corner);
		new_v = spu_sel(new_v, spu_madd(gap_v, push, size_v), corner);
		new_u = spu_sel(new_u, u, sign);
		new_v = spu_sel(new_v, v, sign);
		*to_x = spu_add(ox, spu_nmsub(sin, new_v, spu_mul(cos, new_u)));
		*to_y = spu_add(oy, spu_madd(sin, new_u, spu_mul(cos, new_v)));
	}
	return hit;
}

#endif