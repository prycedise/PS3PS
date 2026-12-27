/* Solid and soft bodies and ropes among the liquid, all made of particles. The stand-in's
 * LiquidSolver.Bodies.cs explains the method. liquid.c lets the liquid press on them; the
 * rest is here. "Places" are explained in liquid_job.h. */

#include "liquid.h"

#define FLAT            (4 * VECTORS)           /* vectors in all of big[] */
/* Where most of the time goes; the rest of this file is compiled to be small. */
#define FAST            __attribute__((noinline, optimize("O2")))

#define OWN             0x8000                  /* a candidate from the same body */
#define SQUASHED        0.9f                    /* those touch below this share of the squared spacing */

static vec_float4 *const flat = big[0];

/* Scratch memory that lasts for one command */
static body_group_t *const groups = (body_group_t *)more;
static body_knot_t *const knots = (body_knot_t *)(more + 2 * MAX_GROUPS);
static body_pose_t *const poses = (body_pose_t *)(more + 2 * MAX_GROUPS + 2 * MAX_KNOTS);
_Static_assert(sizeof(body_group_t) == 32 && sizeof(body_knot_t) == 32 && sizeof(body_info_t) == 16, "layout");
_Static_assert(3 * MAX_GROUPS + 2 * MAX_KNOTS <= SCRATCH_VECTORS, "too much for more[]");
_Static_assert(2 * MAX_BODY_PLACES <= FLAT, "too much for big[]");

/* ---- Small things ---- */

static inline float root(float v)
{
	const vec_float4 s = spu_splats(v < 1e-24f ? 1e-24f : v);
	return spu_extract(spu_mul(s, inverse_root(s)), 0);
}

/* v + d, rounded to the nearest number. An SPU always rounds towards zero, which in thousands of
 * small steps would drag bodies towards the origin. */
static inline __attribute__((always_inline)) vec_float4 add_nearest(vec_float4 v, vec_float4 d)
{
	const vec_float4 sum = spu_add(v, d), lost = spu_add(spu_sub(v, sum), d);
	return spu_add(sum, spu_add(lost, lost));
}

static inline float add_nearest1(float v, float d)
{
	return spu_extract(add_nearest(spu_splats(v), spu_splats(d)), 0);
}

/* 1 / v, for v > 0 */
static inline __attribute__((always_inline)) vec_float4 inverse_of(vec_float4 v)
{
	const vec_float4 r = inverse_root(v);
	return spu_mul(r, r);
}

static inline float limit(float v, float most)
{
	return v > most ? most : v < -most ? -most : v;
}

/* Which of the four particles from i on are among the first n. */
static inline __attribute__((always_inline)) vec_uint4 real_ones(uint32_t i, uint32_t n)
{
	const vec_int4 lanes = { 0, 1, 2, 3 };
	return spu_cmpgt(spu_splats((int)n), spu_add(spu_splats((int)i), lanes));
}

static inline __attribute__((always_inline)) vec_float4 keep(vec_float4 v, vec_uint4 which)
{
	return spu_and(v, (vec_float4)which);
}

/* Four rows to four columns, and back. */
static inline __attribute__((always_inline)) void turn_over(vec_float4 *p, vec_float4 *q, vec_float4 *r, vec_float4 *s)
{
	const vec_uchar16 high = { 0, 1, 2, 3, 16, 17, 18, 19, 4, 5, 6, 7, 20, 21, 22, 23 };
	const vec_uchar16 low = { 8, 9, 10, 11, 24, 25, 26, 27, 12, 13, 14, 15, 28, 29, 30, 31 };
	const vec_float4 t0 = spu_shuffle(*p, *r, high), t1 = spu_shuffle(*q, *s, high);
	const vec_float4 t2 = spu_shuffle(*p, *r, low), t3 = spu_shuffle(*q, *s, low);
	*p = spu_shuffle(t0, t1, high);
	*q = spu_shuffle(t0, t1, low);
	*r = spu_shuffle(t2, t3, high);
	*s = spu_shuffle(t2, t3, low);
}

/* x and y of four particles that are stored as pairs. */
static inline __attribute__((always_inline)) void split_pairs(vec_float4 p, vec_float4 q, vec_float4 *px, vec_float4 *py)
{
	const vec_uchar16 even = { 0, 1, 2, 3, 8, 9, 10, 11, 16, 17, 18, 19, 24, 25, 26, 27 };
	const vec_uchar16 odd = { 4, 5, 6, 7, 12, 13, 14, 15, 20, 21, 22, 23, 28, 29, 30, 31 };
	*px = spu_shuffle(p, q, even);
	*py = spu_shuffle(p, q, odd);
}

/* The furthest to push two things apart that have already moved apart by this much in this
 * substep: things that started out overlapping should not explode. */
static inline float gently(float apart)
{
	const float most = 25 * L.spacing * L.h - apart;
	return most > 0 ? most : 0;
}

/* Out of the obstacles, with friction. */
static __attribute__((noinline)) void keep_out(vec_float4 *px, vec_float4 *py, vec_float4 from_x, vec_float4 from_y, float root_friction)
{
	const vec_float4 zero = spu_splats(0.0f), tiny = spu_splats(1e-18f), most_apart = spu_splats(25 * L.spacing * L.h);
	uint32_t k;

	for (k = 0; k < L.obstacle_count; k++) {
		const liquid_obstacle_t *const o = &obstacles[k];
		const vec_float4 vx = *px, vy = *py;
		vec_float4 to_x = vx, to_y = vy, nx, ny, d2, inverse, depth, most, slide;
		vec_uint4 hit = push_from(o, vx, vy, &to_x, &to_y);

		if (spu_extract(spu_gather(hit), 0) == 0) continue;
		nx = spu_sub(to_x, vx);
		ny = spu_sub(to_y, vy);
		d2 = spu_madd(nx, nx, spu_mul(ny, ny));
		hit = spu_and(hit, spu_cmpgt(d2, tiny));
		inverse = inverse_root(at_least(d2, tiny));
		depth = spu_mul(d2, inverse);
		nx = spu_mul(nx, inverse);
		ny = spu_mul(ny, inverse);
		depth = at_most(depth, at_least(spu_sub(most_apart,
			spu_madd(spu_sub(vx, from_x), nx, spu_mul(spu_sub(vy, from_y), ny))), zero));
		to_x = spu_madd(nx, depth, vx);
		to_y = spu_madd(ny, depth, vy);

		most = spu_mul(spu_splats(root_friction * o->root_friction), depth);
		slide = spu_nmsub(spu_sub(to_x, from_x), ny, spu_mul(spu_sub(to_y, from_y), nx));
		slide = at_least(at_most(slide, most), spu_sub(zero, most));
		*px = spu_sel(vx, spu_madd(ny, slide, to_x), hit);
		*py = spu_sel(vy, spu_nmsub(nx, slide, to_y), hit);
	}
}

static void get_groups(void)
{
	get(groups, L.groups, L.group_count * sizeof(body_group_t));
}

/* ---- Before the liquid moves ---- */

/* Where velocities and gravity take the bodies. */
static void predict_bodies(void)
{
	enum { BLOCK = 512 };
	const float *const vx = (const float *)big[0], *const vy = (const float *)big[1];
	vec_float4 *const state = big[2];
	const body_info_t *const info = (const body_info_t *)(big[2] + BLOCK);
	const uint16_t *const where = (const uint16_t *)(big[2] + 2 * BLOCK);
	const float fastest = 0.8f * L.spacing / L.h; /* they must not jump over each other's particles */
	uint32_t at, i;

	get(big[0], L.vx, L.count * 4);
	get(big[1], L.vy, L.count * 4);
	for (at = L.place_from; at < L.place_to; at += BLOCK) {
		const uint32_t n = L.place_to - at < BLOCK ? L.place_to - at : BLOCK;
		get(state, L.state + at * 16, n * 16);
		get(big[2] + BLOCK, L.info + at * 16, n * 16);
		get(big[2] + 2 * BLOCK, L.where + at * 2, n * 2);
		wait_for_dma();
		for (i = 0; i < n; i++) {
			const float x = spu_extract(state[i], 0), y = spu_extract(state[i], 1);
			vec_float4 next = { x, y, x, y };
			if (where[i] != NOWHERE && !(info[i].group & PINNED)) {
				float u = vx[where[i]], v = vy[where[i]] + L.h * L.gravity;
				const float speed2 = u * u + v * v;
				if (speed2 > fastest * fastest) {
					const float scale = fastest / root(speed2);
					u *= scale;
					v *= scale;
				}
				next = add_nearest(next, (vec_float4){ L.h * u, L.h * v, 0, 0 });
			}
			state[i] = next;
		}
		put(state, L.state + at * 16, n * 16);
		wait_for_dma();
	}
}

/* Notes where the sort has put the particles of bodies. One SPU does it alone, for all. */
static FAST void label(void)
{
	const uint32_t *const ids = (const uint32_t *)big[0];
	const uint32_t *const place_of = (const uint32_t *)big[1];
	uint16_t *const where = (uint16_t *)big[2];
	uint8_t *const tags = (uint8_t *)big[3];
	uint32_t i;

	get(big[0], L.sorted[GATHERED - 1], L.count * 4);
	get(big[1], L.place_of, MAX_BODY_PLACES * 4);
	for (i = 0; i < L.places / 8; i++) ((vec_uint4 *)where)[i] = spu_splats(0xffffffffu);
	for (i = 0; i < L.count / 16; i++) ((vec_uint4 *)tags)[i] = spu_splats(0u);
	wait_for_dma();
	for (i = 0; i < L.particles; i++) {
		const uint32_t id = ids[i];
		if (id < L.liquid) continue;
		where[place_of[id - L.liquid] & 0xffff] = i;
		tags[i] = place_of[id - L.liquid] >> 16;
	}
	put(where, L.where, L.places * 2);
	put(tags, L.tags, L.count);
	wait_for_dma();
}

/* ---- Contacts between bodies ---- */

#define NEAR_BLOCK      64      /* particles whose candidates are in memory at once */

/* Lists which particles of bodies might touch each other during this substep. Everybody sorts
 * all of them into the same grid, but only searches around its own. */
static FAST void find_candidates(void)
{
	enum { SIDE = 32, CELLS = SIDE * SIDE, COLUMN = MAX_BODY_PLACES / 4 /* vectors */ };
	vec_float4 *const px = flat, *const py = px + COLUMN;                   /* by place */
	vec_float4 *const sx = py + COLUMN, *const sy = sx + COLUMN;            /* sorted by cell */
	uint32_t *const who = (uint32_t *)(sy + COLUMN);                        /* sorted: group << 16 | place */
	uint16_t *const keys = (uint16_t *)(sy + 2 * COLUMN);                   /* by place: the cell */
	uint16_t *const ends = keys + MAX_BODY_PLACES;                          /* by cell, and one more in front */
	uint16_t *const lists = ends + CELLS + 8;                               /* NEAR_BLOCK * MAX_CANDIDATES */
	uint8_t *const group_of = (uint8_t *)(lists + NEAR_BLOCK * MAX_CANDIDATES);
	uint8_t *const tied = group_of + MAX_BODY_PLACES;                       /* two for each rope */
	vec_float4 *const block = more + EXTRA_AT;
	const vec_float4 range2 = spu_splats(4 * L.spacing * L.spacing), per_cell = spu_splats(1 / (2 * L.spacing));
	const vec_uint4 wrap = spu_splats((uint32_t)SIDE - 1);
	uint32_t i, k, at, sum;

	_Static_assert(5 * COLUMN * 16 + 2 * (MAX_BODY_PLACES + CELLS + 8 + NEAR_BLOCK * MAX_CANDIDATES) + MAX_BODY_PLACES + 2 * MAX_GROUPS
		<= FLAT * 16, "too much for big[]");
	get_groups();
	get(knots, L.knots, L.knot_count * sizeof(body_knot_t));
	for (i = 0; i < (CELLS + 8) / 8; i++) ((vec_uint4 *)ends)[i] = spu_splats(0u);
	for (i = 0; i < MAX_BODY_PLACES / 16; i++) ((vec_uint4 *)group_of)[i] = spu_splats(0xffffffffu);
	for (i = 0; i < 2 * MAX_GROUPS; i++) tied[i] = 0xff;
	for (at = 0; at < L.places; at += 128) {
		const uint32_t n = L.places - at < 128 ? L.places - at : 128;
		get(block, L.state + at * 16, n * 16);
		wait_for_dma();
		for (i = 0; i < n; i += 4) {
			vec_float4 p = block[i], q = block[i + 1], r = block[i + 2], s = block[i + 3];
			vec_uint4 key;
			turn_over(&p, &q, &r, &s);
			px[(at + i) / 4] = p;
			py[(at + i) / 4] = q;
			key = spu_add(spu_sl(spu_and((vec_uint4)round_down(spu_mul(q, per_cell)), wrap), 5), /* times SIDE */
				spu_and((vec_uint4)round_down(spu_mul(p, per_cell)), wrap));
			for (k = 0; k < 4; k++) keys[at + i + k] = ((const uint32_t *)&key)[k];
		}
	}
	for (i = 0; i < L.knot_count; i++) {
		uint8_t *const t = &tied[knots[i].rope * 2];
		t[t[0] != 0xff] = knots[i].shape;
	}

	/* A counting sort. Ends[1 + c] is where the next particle of cell c goes, and so where the cell ends. */
	for (k = 0; k < L.group_count; k++)
		for (i = groups[k].first; i < (uint32_t)groups[k].first + groups[k].count; i++) {
			group_of[i] = k;
			ends[1 + keys[i]]++;
		}
	for (i = sum = 0; i < CELLS; i++) {
		const uint32_t n = ends[1 + i];
		ends[1 + i] = sum;
		sum += n;
	}
	for (k = 0; k < L.group_count; k++)
		for (i = groups[k].first; i < (uint32_t)groups[k].first + groups[k].count; i++) {
			const uint32_t to = ends[1 + keys[i]]++;
			((float *)sx)[to] = ((const float *)px)[i];
			((float *)sy)[to] = ((const float *)py)[i];
			who[to] = k << 16 | i;
		}

	for (at = L.place_from; at < L.place_to; at += NEAR_BLOCK) {
		const uint32_t n = L.place_to - at < NEAR_BLOCK ? L.place_to - at : NEAR_BLOCK;
		wait_for_dma();
		for (i = at; i < at + n; i++) {
			uint16_t *const list = lists + (i - at) * MAX_CANDIDATES;
			const uint32_t g = group_of[i], column = keys[i] % SIDE;
			const vec_float4 x = spu_splats(((const float *)px)[i]), y = spu_splats(((const float *)py)[i]);
			const vec_uint4 mine = spu_splats(g);
			vec_uint4 skip;
			uint32_t found = 0, material;
			int row;

			list[0] = NOWHERE;
			if (g == 0xff) continue; /* this place is not used */
			material = groups[g].material;
			skip = spu_splats(material == MATERIAL_SOLID ? 0xffffffffu : 0u);
			for (row = -1; row <= 1; row++) {
				const uint32_t start = ((keys[i] / SIDE + row) & (SIDE - 1)) * SIDE;
				/* Three cells side by side, unless they are at different ends of the grid */
				const int split = column == 0 || column == SIDE - 1;
				int part;
				for (part = split ? -1 : 0; part <= split; part++) {
					const uint32_t c = start + ((column + part) & (SIDE - 1));
					const uint32_t first = ends[split ? c : c - 1], end = ends[split ? c + 1 : c + 2];
					uint32_t j;
					for (j = first / 4; j * 4 < end; j++) {
						const vec_float4 dx = spu_sub(x, sx[j]), dy = spu_sub(y, sy[j]);
						const vec_uint4 others = spu_rlmask(((const vec_uint4 *)who)[j], -16);
						vec_uint4 close = spu_cmpgt(range2, spu_madd(dx, dx, spu_mul(dy, dy)));
						uint32_t bits;
						close = spu_andc(close, spu_and(skip, spu_cmpeq(others, mine)));
						bits = spu_extract(spu_gather(close), 0);
						for (k = j * 4; bits; k++, bits = bits << 1 & 15) {
							const uint32_t other = who[k] >> 16, place = who[k] & 0xffff;
							if (!(bits & 8) || k < first || k >= end || found == MAX_CANDIDATES) continue;
							if (other == g) {
								const int apart = (int)i - (int)place;
								if (apart == 0 || (material == MATERIAL_ROPE && apart >= -2 && apart <= 2)) continue;
								list[found++] = place | OWN;
							} else if (tied[g * 2] != other && tied[g * 2 + 1] != other && tied[other * 2] != g && tied[other * 2 + 1] != g) {
								list[found++] = place;
							}
						}
					}
				}
			}
			if (found < MAX_CANDIDATES) list[found] = NOWHERE;
		}
		put(lists, L.candidates + at * MAX_CANDIDATES * 2, n * MAX_CANDIDATES * 2);
	}
	wait_for_dma();
}

static inline float distance2(vec_float4 d)
{
	const vec_float4 d2 = spu_mul(d, d);
	return spu_extract(d2, 0) + spu_extract(d2, 1);
}

/* Counts how many particles each one touches. */
static FAST void count_touching(void)
{
	const vec_float4 *const state = flat;
	const uint16_t *const lists = (const uint16_t *)(flat + MAX_BODY_PLACES);
	uint8_t *const touching = (uint8_t *)(flat + MAX_BODY_PLACES + NEAR_BLOCK * MAX_CANDIDATES / 8);
	const float range2 = L.spacing * L.spacing;
	uint32_t at, i, k;

	get(flat, L.state, L.places * 16);
	for (at = L.place_from; at < L.place_to; at += NEAR_BLOCK) {
		const uint32_t n = L.place_to - at < NEAR_BLOCK ? L.place_to - at : NEAR_BLOCK;
		get((void *)lists, L.candidates + at * MAX_CANDIDATES * 2, n * MAX_CANDIDATES * 2);
		wait_for_dma();
		for (i = 0; i < n; i++) {
			const uint16_t *const list = lists + i * MAX_CANDIDATES;
			uint32_t count = 0;
			for (k = 0; k < MAX_CANDIDATES && list[k] != NOWHERE; k++) {
				/* Within a body only squashing counts, not the way it was made. */
				const float r2 = distance2(spu_sub(state[at + i], state[list[k] & ~OWN]));
				count += r2 < (list[k] & OWN ? SQUASHED * range2 : range2);
			}
			touching[at + i] = count;
		}
	}
	put(touching + L.place_from, L.touching + L.place_from, L.place_to - L.place_from);
	wait_for_dma();
}

/* The impulse that each particle gets from those of other bodies that it touches. */
static void find_contacts(void)
{
	enum { TOUCHING = 256 /* vectors */ };
	const vec_float4 *const state = flat;
	const body_info_t *const info = (const body_info_t *)(flat + MAX_BODY_PLACES);
	/* Knots do not matter here, so there is room for these. */
	const uint8_t *const touching = (const uint8_t *)(more + 2 * MAX_GROUPS);
	const uint16_t *const lists = (const uint16_t *)(more + 2 * MAX_GROUPS + TOUCHING);
	float *const crowd = (float *)(more + EXTRA_AT);
	body_pair_t *const contact = (body_pair_t *)(more + EXTRA_AT + MAX_GROUPS / 4);
	const float spacing = L.spacing, spacing2 = spacing * spacing;
	uint32_t at, i, k;

	_Static_assert(TOUCHING * 16 >= MAX_BODY_PLACES && TOUCHING + NEAR_BLOCK * MAX_CANDIDATES / 8 <= 2 * MAX_KNOTS, "room");
	_Static_assert(MAX_GROUPS / 4 + NEAR_BLOCK / 2 <= EXTRA_VECTORS, "room");
	get_groups();
	get(poses, L.poses, L.group_count * sizeof(body_pose_t));
	get(flat, L.state, L.places * 16);
	get(flat + MAX_BODY_PLACES, L.info, L.places * 16);
	get((void *)touching, L.touching, L.places);
	wait_for_dma();
	for (k = 0; k < L.group_count; k++) {
		uint32_t sum = 0;
		for (i = groups[k].first; i < (uint32_t)groups[k].first + groups[k].count; i++) sum += touching[i];
		crowd[k] = sum;
	}

	for (at = L.place_from; at < L.place_to; at += NEAR_BLOCK) {
		const uint32_t n = L.place_to - at < NEAR_BLOCK ? L.place_to - at : NEAR_BLOCK;
		get((void *)lists, L.candidates + at * MAX_CANDIDATES * 2, n * MAX_CANDIDATES * 2);
		wait_for_dma(); /* for the previous contacts to leave, too */
		for (i = at; i < at + n; i++) {
			const uint16_t *const list = lists + (i - at) * MAX_CANDIDATES;
			const uint32_t gi = info[i].group & 0xffff;
			const body_group_t *const a = &groups[gi];
			const float weight_i = info[i].group & PINNED ? 0 : a->inverse_mass;
			float hit_x = 0, hit_y = 0;

			for (k = 0; touching[i] && k < MAX_CANDIDATES && list[k] != NOWHERE; k++) {
				const uint32_t j = list[k] & ~OWN, own = list[k] & OWN, gj = info[j].group & 0xffff;
				const body_group_t *const b = &groups[gj];
				const vec_float4 d = spu_sub(state[i], state[j]);
				const float dx = spu_extract(d, 0), dy = spu_extract(d, 1), r2 = dx * dx + dy * dy;
				const float slide_x = dx - spu_extract(d, 2), slide_y = dy - spu_extract(d, 3);
				const float depth_i = info[i].depth, depth_j = info[j].depth;
				float nx, ny, overlap, most, along, hold, friction;
				float push_i, push_j, side_i, side_j; /* how easily each moves that way, and across */

				if (r2 >= (own ? SQUASHED * spacing2 : spacing2)) continue;

				/* Which way out? At the surface straight apart; deeper inside, the shortest way
				 * out of the body that the deeper one belongs to; if both are deep, away from
				 * the middle of the other body, so that all pairs agree. */
				if (own || (depth_i == 0 && depth_j == 0)) {
					const float r = root(r2);
					nx = r > 1e-6f ? dx / r : 0;
					ny = r > 1e-6f ? dy / r : i > j ? 1 : -1;
					overlap = r > 1e-6f ? spacing - r : spacing;
				} else if (depth_i > 0 && depth_j > 0) {
					const float mx = poses[gi].x - poses[gj].x, my = poses[gi].y - poses[gj].y, m = root(mx * mx + my * my);
					nx = m > 1e-6f ? mx / m : 0;
					ny = m > 1e-6f ? my / m : i > j ? 1 : -1;
					overlap = spacing - dx * nx - dy * ny;
				} else {
					const int from_j = depth_j > depth_i;
					const body_info_t *const deep = from_j ? &info[j] : &info[i];
					const body_pose_t *const pose = &poses[from_j ? gj : gi];
					const float sign = from_j ? 1 : -1;
					nx = sign * (pose->cos * deep->out_x - pose->sin * deep->out_y);
					ny = sign * (pose->sin * deep->out_x + pose->cos * deep->out_y);
					overlap = spacing + deep->depth - dx * nx - dy * ny;
				}
				overlap = overlap < 0 ? 0 : overlap > spacing ? spacing : overlap;
				most = gently(slide_x * nx + slide_y * ny);
				if (overlap > most) overlap = most;

				if (a->material == MATERIAL_SOLID) {
					const float rx = spu_extract(state[i], 0) - poses[gi].x, ry = spu_extract(state[i], 1) - poses[gi].y;
					const float turn = rx * ny - ry * nx, across = rx * nx + ry * ny, scale = crowd[gi] * a->inverse_total;
					push_i = scale * (1 + turn * turn / a->reach);
					side_i = scale * (1 + across * across / a->reach);
				} else {
					push_i = side_i = touching[i] * weight_i;
				}
				if (b->material == MATERIAL_SOLID) {
					const float rx = spu_extract(state[j], 0) - poses[gj].x, ry = spu_extract(state[j], 1) - poses[gj].y;
					const float turn = rx * ny - ry * nx, across = rx * nx + ry * ny, scale = crowd[gj] * b->inverse_total;
					push_j = scale * (1 + turn * turn / b->reach);
					side_j = scale * (1 + across * across / b->reach);
				} else {
					push_j = side_j = info[j].group & PINNED ? 0 : touching[j] * b->inverse_mass;
				}
				if (push_i + push_j <= 0) continue; /* both pinned */

				overlap /= push_i + push_j; /* now an impulse, the same for both sides */
				hit_x += nx * overlap;
				hit_y += ny * overlap;
				friction = own ? 0 : a->root_friction * b->root_friction;
				along = slide_y * nx - slide_x * ny;
				hold = limit(along / (side_i + side_j), friction * overlap);
				hit_x += ny * hold;
				hit_y -= nx * hold;
			}
			contact[i - at].x = hit_x;
			contact[i - at].y = hit_y;
		}
		put(contact, L.contact + at * sizeof(body_pair_t), n * sizeof(body_pair_t));
	}
	wait_for_dma();
}

/* ---- Back into shape ----
 *
 * One body at a time, in all of big[]: */

#define SIZE            (MAX_GROUP / 4)         /* vectors for one number per particle */
static vec_float4 *const gx = big[0], *const gy = big[0] + SIZE;
static vec_float4 *const old_x = big[0] + 2 * SIZE, *const old_y = big[0] + 3 * SIZE;
static vec_float4 *const rest_x = big[0] + 4 * SIZE, *const rest_y = big[0] + 5 * SIZE;
static vec_float4 *const hit_x = big[0] + 6 * SIZE, *const hit_y = big[0] + 7 * SIZE;   /* solid only */
static vec_float4 *const strain = big[0] + 6 * SIZE;                                    /* soft only; 4 numbers each */
static uint16_t *const links = (uint16_t *)(big[0] + 10 * SIZE);                        /* soft only */
static vec_float4 *const loose = big[0] + 12 * SIZE;    /* 4 * SIZE: things on their way in or out */
_Static_assert(16 * SIZE == FLAT && MAX_LINKS * MAX_GROUP * 2 <= 6 * SIZE * 16, "too much for big[]");

typedef struct { float x, y, sin, cos, reach; } pose_t;
typedef struct { float xu, xv, yu, yv; } stretch_t;

static void load_shape(const body_group_t *g, int with_contacts)
{
	const uint32_t vectors = (g->count + 3u) / 4;
	uint32_t i;

	get(loose, L.state + g->first * 16, vectors * 64);
	wait_for_dma();
	for (i = 0; i < vectors; i++) {
		vec_float4 p = loose[i * 4], q = loose[i * 4 + 1], r = loose[i * 4 + 2], s = loose[i * 4 + 3];
		turn_over(&p, &q, &r, &s);
		gx[i] = p;
		gy[i] = q;
		old_x[i] = r;
		old_y[i] = s;
	}
	get(loose, L.rest + g->first * 8, vectors * 32);
	if (with_contacts) get(loose + 2 * SIZE, L.contact + g->first * 8, vectors * 32);
	wait_for_dma();
	for (i = 0; i < vectors; i++) split_pairs(loose[i * 2], loose[i * 2 + 1], &rest_x[i], &rest_y[i]);
	for (i = 0; with_contacts && i < vectors; i++)
		split_pairs(loose[2 * SIZE + i * 2], loose[2 * SIZE + i * 2 + 1], &hit_x[i], &hit_y[i]);
}

/* The average of two numbers per particle, relative to the first so that nothing is lost far
 * from the origin. */
static void middle_of(const vec_float4 *px, const vec_float4 *py, uint32_t n, float *mx, float *my)
{
	const float base_x = spu_extract(px[0], 0), base_y = spu_extract(py[0], 0);
	const vec_float4 bx = spu_splats(base_x), by = spu_splats(base_y);
	vec_float4 sum_x = spu_splats(0.0f), sum_y = sum_x;
	uint32_t i;

	for (i = 0; i * 4 < n; i++) {
		const vec_uint4 real = real_ones(i * 4, n);
		sum_x = spu_add(sum_x, keep(spu_sub(px[i], bx), real));
		sum_y = spu_add(sum_y, keep(spu_sub(py[i], by), real));
	}
	*mx = add_nearest1(base_x, add_up(sum_x) / n);
	*my = add_nearest1(base_y, add_up(sum_y) / n);
}

/* The rotation, and for soft bodies the stretch, that best fit where the particles are now. */
static __attribute__((noinline)) pose_t best_fit(const body_group_t *g, stretch_t *stretch)
{
	vec_float4 xu = spu_splats(0.0f), xv = xu, yu = xu, yv = xu, cx, cy;
	pose_t pose;
	float c, s, size;
	uint32_t i;

	middle_of(gx, gy, g->count, &pose.x, &pose.y);
	cx = spu_splats(pose.x);
	cy = spu_splats(pose.y);
	for (i = 0; i * 4 < g->count; i++) {
		const vec_uint4 real = real_ones(i * 4, g->count);
		const vec_float4 px = keep(spu_sub(gx[i], cx), real), py = keep(spu_sub(gy[i], cy), real);
		xu = spu_madd(px, rest_x[i], xu);
		xv = spu_madd(px, rest_y[i], xv);
		yu = spu_madd(py, rest_x[i], yu);
		yv = spu_madd(py, rest_y[i], yv);
	}
	stretch->xu = add_up(xu);
	stretch->xv = add_up(xv);
	stretch->yu = add_up(yu);
	stretch->yv = add_up(yv);
	c = stretch->xu + stretch->yv;
	s = stretch->yu - stretch->xv;
	size = c * c + s * s;
	pose.sin = 0;
	pose.cos = 1;
	pose.reach = g->reach;
	if (size > 1e-24f) {
		size = root(size);
		pose.sin = s / size;
		pose.cos = c / size;
	}
	return pose;
}

static void move_pose(pose_t *pose, float dx, float dy, float angle)
{
	const float a = limit(angle, 1), a2 = a * a;
	const float s = a * (1 - a2 / 6 * (1 - a2 / 20)), c = 1 - a2 / 2 * (1 - a2 / 12 * (1 - a2 / 30));
	const float sin = pose->sin * c + pose->cos * s, cos = pose->cos * c - pose->sin * s;
	const float size = root(sin * sin + cos * cos);

	pose->x = add_nearest1(pose->x, dx);
	pose->y = add_nearest1(pose->y, dy);
	pose->sin = sin / size;
	pose->cos = cos / size;
}

/* What moving the point at (arm_x, arm_y) by (*dx, *dy) does to the whole: replaces the
 * latter by how far that moves, and returns the angle that it turns. */
static float respond(const pose_t *pose, float arm_x, float arm_y, float *dx, float *dy)
{
	const float size2 = *dx * *dx + *dy * *dy, turn = arm_x * *dy - arm_y * *dx;
	float give;

	if (size2 < 1e-18f) {
		*dx = *dy = 0;
		return 0;
	}
	give = 1 / (1 + turn * turn / (size2 * pose->reach));
	*dx *= give;
	*dy *= give;
	return turn * give / pose->reach;
}

/* From a knot's particle to the knot, turned along with the body. */
static inline void knot_offset(const body_knot_t *k, float *u, float *v)
{
	const body_pose_t *const p = &poses[k->shape];
	*u = p->cos * k->u - p->sin * k->v;
	*v = p->sin * k->u + p->cos * k->v;
}

static void hold_solid(const body_group_t *g, uint32_t index)
{
	const vec_float4 zero = spu_splats(0.0f), tiny = spu_splats(1e-18f);
	const uint32_t vectors = (g->count + 3u) / 4;
	stretch_t unused;
	pose_t pose = best_fit(g, &unused);
	vec_float4 sum_x = zero, sum_y = zero, sum_turn = zero, sin = spu_splats(pose.sin), cos = spu_splats(pose.cos);
	uint32_t i, k, sweep;

	/* Contacts with other bodies */
	for (i = 0; i < vectors; i++) {
		const vec_float4 arm_x = spu_nmsub(sin, rest_y[i], spu_mul(cos, rest_x[i]));
		const vec_float4 arm_y = spu_madd(sin, rest_x[i], spu_mul(cos, rest_y[i]));
		sum_x = spu_add(sum_x, hit_x[i]);
		sum_y = spu_add(sum_y, hit_y[i]);
		sum_turn = spu_add(sum_turn, spu_nmsub(arm_y, hit_x[i], spu_mul(arm_x, hit_y[i])));
	}
	move_pose(&pose, add_up(sum_x) * g->inverse_total, add_up(sum_y) * g->inverse_total,
		add_up(sum_turn) * g->inverse_total / g->reach);

	for (k = 0; k < L.knot_count; k++) {
		const body_knot_t *const knot = &knots[k];
		float u, v, dx = knot->pull_x, dy = knot->pull_y, angle;
		if (knot->shape != index) continue;
		u = ((const float *)rest_x)[knot->particle - g->first] + knot->u;
		v = ((const float *)rest_y)[knot->particle - g->first] + knot->v;
		angle = respond(&pose, pose.cos * u - pose.sin * v, pose.sin * u + pose.cos * v, &dx, &dy);
		move_pose(&pose, dx, dy, angle);
	}

	/* Obstacles: every particle asks for its own way out, and the deepest have the most say. */
	for (sweep = 0; sweep < 4 && L.obstacle_count; sweep++) {
		const vec_float4 px = spu_splats(pose.x), py = spu_splats(pose.y), reach = spu_splats(g->reach);
		vec_float4 sum_depth = zero;
		float total;

		sum_x = sum_y = sum_turn = zero;
		sin = spu_splats(pose.sin);
		cos = spu_splats(pose.cos);
		for (i = 0; i < vectors; i++) {
			const vec_float4 arm_x = spu_nmsub(sin, rest_y[i], spu_mul(cos, rest_x[i]));
			const vec_float4 arm_y = spu_madd(sin, rest_x[i], spu_mul(cos, rest_y[i]));
			const vec_float4 at_x = spu_add(px, arm_x), at_y = spu_add(py, arm_y);
			vec_float4 to_x = at_x, to_y = at_y, dx, dy, size2, turn, depth, give;
			vec_uint4 moved;

			keep_out(&to_x, &to_y, old_x[i], old_y[i], g->root_friction);
			dx = spu_sub(to_x, at_x);
			dy = spu_sub(to_y, at_y);
			size2 = spu_madd(dx, dx, spu_mul(dy, dy));
			moved = spu_and(spu_cmpgt(size2, tiny), real_ones(i * 4, g->count));
			if (spu_extract(spu_gather(moved), 0) == 0) continue;
			size2 = at_least(size2, tiny);
			depth = keep(spu_mul(size2, inverse_root(size2)), moved);
			turn = spu_nmsub(arm_y, dx, spu_mul(arm_x, dy));
			/* 1 / (1 + turn^2 / (size2 * reach)) */
			give = spu_mul(size2, reach);
			give = spu_mul(spu_mul(give, inverse_of(spu_madd(turn, turn, give))), depth);
			sum_x = spu_madd(dx, give, sum_x);
			sum_y = spu_madd(dy, give, sum_y);
			sum_turn = spu_madd(turn, give, sum_turn);
			sum_depth = spu_add(sum_depth, depth);
		}
		total = add_up(sum_depth);
		if (total <= 0) break;
		move_pose(&pose, add_up(sum_x) / total, add_up(sum_y) / total, add_up(sum_turn) / (g->reach * total));
	}

	sin = spu_splats(pose.sin);
	cos = spu_splats(pose.cos);
	for (i = 0; i < vectors; i++) {
		gx[i] = add_nearest(spu_splats(pose.x), spu_nmsub(sin, rest_y[i], spu_mul(cos, rest_x[i])));
		gy[i] = add_nearest(spu_splats(pose.y), spu_madd(sin, rest_x[i], spu_mul(cos, rest_y[i])));
	}
}

static FAST void hold_soft(const body_group_t *g, uint32_t index)
{
	const vec_float4 zero = spu_splats(0.0f);
	const uint32_t vectors = (g->count + 3u) / 4;
	stretch_t t;
	pose_t pose = best_fit(g, &t);
	vec_float4 squares_u = zero, products = zero, squares_v = zero;
	float a, b, c, d, fa, fb, fc, fd, uu, uv, vv, det;
	uint32_t i, k, m, round;

	get(links, L.links + g->first * MAX_LINKS * 2, vectors * 4 * MAX_LINKS * 2);
	for (k = 0; k < L.knot_count; k++) {
		const body_knot_t *const knot = &knots[k];
		float u, v, dx = knot->pull_x, dy = knot->pull_y, angle;
		if (knot->shape != index) continue;
		knot_offset(knot, &u, &v);
		u += ((const float *)gx)[knot->particle - g->first] - pose.x;
		v += ((const float *)gy)[knot->particle - g->first] - pose.y;
		angle = respond(&pose, u, v, &dx, &dy);
		for (i = 0; i < vectors; i++) {
			const vec_float4 ax = spu_sub(gx[i], spu_splats(pose.x)), ay = spu_sub(gy[i], spu_splats(pose.y));
			gx[i] = spu_nmsub(spu_splats(angle), ay, spu_add(gx[i], spu_splats(dx)));
			gy[i] = spu_madd(spu_splats(angle), ax, spu_add(gy[i], spu_splats(dy)));
		}
		move_pose(&pose, dx, dy, angle);
	}

	/* Half of the shape to go back to is stretched the way the body is, but with its own area, so
	 * that a jelly that is pressed flat bulges at the sides. */
	a = d = pose.cos;
	b = -pose.sin;
	c = pose.sin;
	fa = a, fb = b, fc = c, fd = d; /* the stretch as it is, for the smoothing below */
	for (i = 0; i < vectors; i++) { /* the rest of the last vector is 0 */
		squares_u = spu_madd(rest_x[i], rest_x[i], squares_u);
		products = spu_madd(rest_x[i], rest_y[i], products);
		squares_v = spu_madd(rest_y[i], rest_y[i], squares_v);
	}
	uu = add_up(squares_u);
	uv = add_up(products);
	vv = add_up(squares_v);
	det = uu * vv - uv * uv;
	if (det > 1e-4f * (uu + vv) * (uu + vv)) {
		const float ta = (t.xu * vv - t.xv * uv) / det, tb = (t.xv * uu - t.xu * uv) / det;
		const float tc = (t.yu * vv - t.yv * uv) / det, td = (t.yv * uu - t.yu * uv) / det;
		const float area = ta * td - tb * tc;
		if (area > 0.1f) {
			const float scale = 0.5f / root(area);
			fa = ta, fb = tb, fc = tc, fd = td;
			a = a / 2 + ta * scale;
			b = b / 2 + tb * scale;
			c = c / 2 + tc * scale;
			d = d / 2 + td * scale;
		}
	}

	/* Neighbours share how far they are from where an even stretch would put them. That spreads
	 * a dent out smoothly, without making it harder to squash the body as a whole. */
	wait_for_dma();
	for (round = 0; round < 3; round++) {
		const vec_float4 px = spu_splats(pose.x), py = spu_splats(pose.y), tenth = spu_splats(0.1f);
		const vec_float4 va = spu_splats(fa), vb = spu_splats(fb), vc = spu_splats(fc), vd = spu_splats(fd);
		for (i = 0; i < vectors; i++) {
			vec_float4 p = spu_nmsub(vb, rest_y[i], spu_nmsub(va, rest_x[i], spu_sub(gx[i], px)));
			vec_float4 q = spu_nmsub(vd, rest_y[i], spu_nmsub(vc, rest_x[i], spu_sub(gy[i], py)));
			vec_float4 r = zero, s = zero;
			turn_over(&p, &q, &r, &s);
			strain[i * 4] = p;
			strain[i * 4 + 1] = q;
			strain[i * 4 + 2] = r;
			strain[i * 4 + 3] = s;
		}
		for (i = 0; i < vectors; i++) {
			vec_float4 sums[4];
			for (k = 0; k < 4; k++) {
				const uint16_t *const link = links + (i * 4 + k) * MAX_LINKS;
				const vec_float4 mine = strain[i * 4 + k];
				sums[k] = zero;
				for (m = 0; m < MAX_LINKS && link[m] != NOWHERE; m++)
					sums[k] = spu_add(sums[k], spu_sub(strain[link[m]], mine));
			}
			turn_over(&sums[0], &sums[1], &sums[2], &sums[3]);
			gx[i] = add_nearest(gx[i], spu_mul(sums[0], tenth));
			gy[i] = add_nearest(gy[i], spu_mul(sums[1], tenth));
		}
	}
	for (i = 0; i < vectors; i++) {
		const vec_float4 part = spu_splats(g->part);
		/* Relative to the middle, which loses nothing */
		const vec_float4 goal_x = spu_madd(spu_splats(a), rest_x[i], spu_mul(spu_splats(b), rest_y[i]));
		const vec_float4 goal_y = spu_madd(spu_splats(c), rest_x[i], spu_mul(spu_splats(d), rest_y[i]));
		gx[i] = add_nearest(gx[i], spu_mul(part, spu_sub(goal_x, spu_sub(gx[i], spu_splats(pose.x)))));
		gy[i] = add_nearest(gy[i], spu_mul(part, spu_sub(goal_y, spu_sub(gy[i], spu_splats(pose.y)))));
		keep_out(&gx[i], &gy[i], old_x[i], old_y[i], g->root_friction);
	}
}

/* Positions, and velocities if this was the last pass. The new velocities go to hit_x and hit_y. */
static void store_shape(const body_group_t *g)
{
	const uint32_t n = g->count, vectors = (n + 3u) / 4;
	const vec_float4 zero = spu_splats(0.0f), per_h = spu_splats(1 / L.h);
	uint32_t i;

	for (i = 0; i < vectors; i++) {
		vec_float4 p = gx[i], q = gy[i], r = old_x[i], s = old_y[i];
		turn_over(&p, &q, &r, &s);
		loose[i * 4] = p;
		loose[i * 4 + 1] = q;
		loose[i * 4 + 2] = r;
		loose[i * 4 + 3] = s;
	}
	put(loose, L.state + g->first * 16, vectors * 64);
	if (!(L.stages & STAGE_LAST)) {
		wait_for_dma();
		return;
	}

	if (g->material == MATERIAL_SOLID) {
		/* Particles on a turning body go round, but their velocities so far are along straight
		 * lines, which would slow the spin. Give it the velocities that turn it as far again. */
		float from_x, from_y, cx, cy, spin;
		vec_float4 across = zero, along = zero;
		middle_of(old_x, old_y, n, &from_x, &from_y);
		middle_of(gx, gy, n, &cx, &cy);
		for (i = 0; i < vectors; i++) {
			const vec_uint4 real = real_ones(i * 4, n);
			const vec_float4 ax = keep(spu_sub(old_x[i], spu_splats(from_x)), real), ay = keep(spu_sub(old_y[i], spu_splats(from_y)), real);
			const vec_float4 bx = spu_sub(gx[i], spu_splats(cx)), by = spu_sub(gy[i], spu_splats(cy));
			across = spu_add(across, spu_nmsub(ay, bx, spu_mul(ax, by)));
			along = spu_add(along, spu_madd(ax, bx, spu_mul(ay, by)));
		}
		spin = add_up(along) > 0 ? add_up(across) / add_up(along) / L.h : 0;
		for (i = 0; i < vectors; i++) {
			hit_x[i] = spu_nmsub(spu_splats(spin), spu_sub(gy[i], spu_splats(cy)), spu_splats((cx - from_x) / L.h));
			hit_y[i] = spu_madd(spu_splats(spin), spu_sub(gx[i], spu_splats(cx)), spu_splats((cy - from_y) / L.h));
		}
	} else {
		for (i = 0; i < vectors; i++) {
			hit_x[i] = spu_mul(spu_sub(gx[i], old_x[i]), per_h);
			hit_y[i] = spu_mul(spu_sub(gy[i], old_y[i]), per_h);
		}
	}
	if (g->material == MATERIAL_SOFT) {
		/* Soft bodies lose some of their wobble, but none of the motion of the whole. */
		const vec_float4 part = spu_splats(3 * L.h < 1 ? 3 * L.h : 1.0f);
		vec_float4 turn = zero, squares = zero;
		float cx, cy, vx, vy, spin;
		middle_of(gx, gy, n, &cx, &cy);
		middle_of(hit_x, hit_y, n, &vx, &vy);
		for (i = 0; i < vectors; i++) {
			const vec_uint4 real = real_ones(i * 4, n);
			const vec_float4 ax = keep(spu_sub(gx[i], spu_splats(cx)), real), ay = keep(spu_sub(gy[i], spu_splats(cy)), real);
			turn = spu_add(turn, spu_nmsub(ay, spu_sub(hit_x[i], spu_splats(vx)), spu_mul(ax, spu_sub(hit_y[i], spu_splats(vy)))));
			squares = spu_add(squares, spu_madd(ax, ax, spu_mul(ay, ay)));
		}
		spin = add_up(turn) / (add_up(squares) + 1e-12f);
		for (i = 0; i < vectors; i++) {
			const vec_float4 to_x = spu_nmsub(spu_splats(spin), spu_sub(gy[i], spu_splats(cy)), spu_splats(vx));
			const vec_float4 to_y = spu_madd(spu_splats(spin), spu_sub(gx[i], spu_splats(cx)), spu_splats(vy));
			hit_x[i] = spu_madd(part, spu_sub(to_x, hit_x[i]), hit_x[i]);
			hit_y[i] = spu_madd(part, spu_sub(to_y, hit_y[i]), hit_y[i]);
		}
	}
	wait_for_dma(); /* the positions have left */
	for (i = 0; i < vectors; i++) {
		vec_float4 p = hit_x[i], q = hit_y[i], r = zero, s = zero;
		turn_over(&p, &q, &r, &s);
		loose[i * 4] = p;
		loose[i * 4 + 1] = q;
		loose[i * 4 + 2] = r;
		loose[i * 4 + 3] = s;
	}
	put(loose, L.motion + g->first * 16, vectors * 64);
	wait_for_dma();
}

/* ---- Ropes ---- */

static void hold_rope(const body_group_t *g, uint32_t index)
{
	vec_float4 *const q = flat, *const weights = flat + MAX_GROUP; /* one of each per particle */
	const vec_float4 only_xy = (vec_float4)(vec_uint4){ 0xffffffffu, 0xffffffffu, 0, 0 };
	const uint32_t n = g->count, vectors = (n + 3u) / 4;
	const float link = g->part;
	uint32_t tied_first = 0, tied_last = 0, sweep, i, k;
	int anchor, id;

#define WEIGHT(i) spu_extract(weights[i], 0)
	get(q, L.state + g->first * 16, vectors * 64);
	get(weights, L.info + g->first * 16, vectors * 64);
	wait_for_dma();
	for (i = 0; i < n; i++) weights[i] = spu_splats(((const body_info_t *)weights)[i].group & PINNED ? 0 : g->inverse_mass);

	/* A tied end goes where its body went, and is as heavy as all of it. */
	for (k = 0; k < L.knot_count; k++) {
		const body_knot_t *const knot = &knots[k];
		vec_float4 *const tied = loose + k; /* its particle */
		const uint32_t end = knot->end - g->first;
		vec_float4 offset;
		float u, v;
		if (knot->rope != index) continue;
		get(tied, L.state + knot->particle * 16, 16);
		wait_for_dma();
		knot_offset(knot, &u, &v);
		offset = (vec_float4){ u, v, 0, 0 };
		*tied = spu_add(*tied, offset);
		q[end] = spu_sel(q[end], *tied, (vec_uint4)only_xy);
		weights[end] = spu_splats(knot->inverse_total);
		if (end == 0) tied_first = 1;
		else tied_last = 1;
	}

	for (sweep = 0; sweep < 6; sweep++) {
		for (i = 0; i + 1 < n; i++) {
			const uint32_t at = sweep & 1 ? n - 2 - i : i;
			const vec_float4 d = spu_and(spu_sub(q[at + 1], q[at]), only_xy);
			const float r2 = distance2(d), both = WEIGHT(at) + WEIGHT(at + 1);
			float r;
			vec_float4 pull;
			if (both == 0 || r2 < 1e-18f) continue;
			r = root(r2);
			pull = spu_mul(d, spu_splats((r - link) / (r * both)));
			q[at] = add_nearest(q[at], spu_mul(weights[at], pull));
			q[at + 1] = add_nearest(q[at + 1], spu_nmsub(weights[at + 1], pull, spu_splats(0.0f)));
		}
	}

	/* Passing the pull along link by link takes many sweeps. A rope that is fixed somewhere cannot
	 * reach further than its length, which holds even the heaviest load at once. */
	for (anchor = 0; anchor < (int)n; anchor++) {
		int way;
		if (WEIGHT(anchor) != 0) continue;
		for (way = -1; way <= 1; way += 2) {
			for (id = anchor + way; id >= 0 && id < (int)n && WEIGHT(id) != 0; id += way) {
				const vec_float4 d = spu_and(spu_sub(q[id], q[anchor]), only_xy);
				const float r2 = distance2(d), most = (id - anchor) * way * link;
				if (r2 > most * most) q[id] = spu_sel(q[id], spu_madd(d, spu_splats(most / root(r2)), q[anchor]), (vec_uint4)only_xy);
			}
		}
	}

	for (i = 0; i < vectors; i++) {
		vec_float4 px = q[i * 4], py = q[i * 4 + 1], from_x = q[i * 4 + 2], from_y = q[i * 4 + 3];
		turn_over(&px, &py, &from_x, &from_y);
		keep_out(&px, &py, from_x, from_y, g->root_friction);
		turn_over(&px, &py, &from_x, &from_y);
		{
			const vec_float4 out[4] = { px, py, from_x, from_y };
			for (k = 0; k < 4; k++) {
				const uint32_t one = i * 4 + k;
				if (one >= n || WEIGHT(one) == 0 || (one == 0 && tied_first) || (one == n - 1 && tied_last)) continue;
				q[one] = out[k];
			}
		}
	}
	put(q, L.state + g->first * 16, vectors * 64);

	/* The other half of a knot is written by nobody else. */
	for (k = 0; k < L.knot_count; k++) {
		body_knot_t *const knot = &knots[k];
		vec_float4 d;
		if (knot->rope != index) continue;
		d = spu_sub(q[knot->end - g->first], loose[k]);
		knot->pull_x = spu_extract(d, 0);
		knot->pull_y = spu_extract(d, 1);
		put(&knot->pull_x, L.knots + k * sizeof(body_knot_t) + 16, 16);
	}
	wait_for_dma();
#undef WEIGHT
}

/* The velocities of a rope are simply how far it went. */
static void rope_velocities(const body_group_t *g)
{
	const uint32_t vectors = (g->count + 3u) / 4;
	const vec_uchar16 ends = { 8, 9, 10, 11, 12, 13, 14, 15, 24, 25, 26, 27, 28, 29, 30, 31 };
	const vec_float4 per_h = spu_splats(1 / L.h);
	uint32_t i;

	get(flat, L.state + g->first * 16, vectors * 64);
	wait_for_dma();
	for (i = 0; i < vectors * 4; i++) flat[i] = spu_mul(spu_sub(flat[i], spu_shuffle(flat[i], flat[i], ends)), per_h);
	put(flat, L.motion + g->first * 16, vectors * 64);
	wait_for_dma();
}

/* ---- Holding everything ---- */

/* Picks up where the liquid pushed the bodies, and adds the contacts of those that are not solid. */
static void apply_shifts(void)
{
	enum { BLOCK = 256 };
	const float *const x = (const float *)big[0], *const y = (const float *)big[1];
	vec_float4 *const state = big[2], *const info = big[2] + BLOCK, *const contact = big[2] + 2 * BLOCK;
	const uint16_t *const where = (const uint16_t *)(big[2] + 3 * BLOCK);
	uint32_t k, i, at, m;

	get(big[0], L.x, L.count * 4);
	get(big[1], L.y, L.count * 4);
	for (k = L.group_from; k < L.group_to; k++) {
		const body_group_t *const g = &groups[k];
		for (at = 0; at < g->count; at += BLOCK) {
			const uint32_t n = g->count - at < BLOCK ? g->count - at : BLOCK, vectors = (n + 3) / 4;
			const uint32_t from = g->first + at;
			get(state, L.state + from * 16, vectors * 64);
			get(info, L.info + from * 16, vectors * 64);
			get(contact, L.contact + from * 8, vectors * 32);
			get((void *)where, L.where + from * 2, (n + 7) / 8 * 16);
			wait_for_dma();
			for (i = 0; i < vectors; i++) {
				vec_float4 p = state[i * 4], q = state[i * 4 + 1], r = state[i * 4 + 2], s = state[i * 4 + 3];
				vec_float4 new_x, new_y, cx, cy;
				vec_uint4 loose_ones = spu_splats(0u);
				turn_over(&p, &q, &r, &s);
				new_x = p;
				new_y = q;
				for (m = 0; m < 4 && i * 4 + m < n; m++) {
					((float *)&new_x)[m] = x[where[i * 4 + m]];
					((float *)&new_y)[m] = y[where[i * 4 + m]];
					if (!(((const body_info_t *)info)[i * 4 + m].group & PINNED)) ((uint32_t *)&loose_ones)[m] = 0xffffffffu;
				}
				if (g->material != MATERIAL_SOLID) { /* solids move as a whole, in hold_solid */
					split_pairs(contact[i * 2], contact[i * 2 + 1], &cx, &cy);
					new_x = add_nearest(new_x, spu_mul(spu_splats(g->inverse_mass), cx));
					new_y = add_nearest(new_y, spu_mul(spu_splats(g->inverse_mass), cy));
					keep_out(&new_x, &new_y, r, s, g->root_friction);
				}
				p = spu_sel(p, new_x, loose_ones);
				q = spu_sel(q, new_y, loose_ones);
				turn_over(&p, &q, &r, &s);
				state[i * 4] = p;
				state[i * 4 + 1] = q;
				state[i * 4 + 2] = r;
				state[i * 4 + 3] = s;
			}
			put(state, L.state + from * 16, vectors * 64);
			wait_for_dma();
		}
	}
}

static void hold_bodies(void)
{
	uint32_t k;

	get_groups();
	get(knots, L.knots, L.knot_count * sizeof(body_knot_t));
	get(poses, L.poses, L.group_count * sizeof(body_pose_t));
	wait_for_dma();
	if (L.stages & STAGE_APPLY) apply_shifts();
	for (k = L.group_from; k < L.group_to; k++) {
		const body_group_t *const g = &groups[k];
		if (g->material == MATERIAL_ROPE) {
			if (L.stages & STAGE_ROPES) hold_rope(g, k);
			if (L.stages & STAGE_LAST) rope_velocities(g);
		} else if (L.stages & STAGE_SHAPES) {
			load_shape(g, g->material == MATERIAL_SOLID);
			if (g->material == MATERIAL_SOLID) hold_solid(g, k);
			else hold_soft(g, k);
			store_shape(g);
		}
	}
}

/* Where the bodies are at the start of a pass. */
static void find_poses(void)
{
	uint32_t k;

	get_groups();
	wait_for_dma();
	for (k = L.group_from; k < L.group_to; k++) {
		stretch_t unused;
		if (groups[k].material == MATERIAL_ROPE) {
			poses[k] = (body_pose_t){ 0, 0, 0, 1 }; /* nobody asks: a rope has no inside */
			continue;
		}
		load_shape(&groups[k], 0);
		{
			const pose_t p = best_fit(&groups[k], &unused);
			poses[k] = (body_pose_t){ p.x, p.y, p.sin, p.cos };
		}
	}
	put(&poses[L.group_from], L.poses + L.group_from * sizeof(body_pose_t), (L.group_to - L.group_from) * sizeof(body_pose_t));
	wait_for_dma();
}

void bodies_command(uint32_t command)
{
	switch (command) {
	case COMMAND_BODIES_PREDICT:
		predict_bodies();
		break;
	case COMMAND_BODIES_LABEL:
		label();
		break;
	case COMMAND_BODIES_NEAR:
		find_candidates();
		break;
	case COMMAND_BODIES_TOUCH:
		count_touching();
		find_poses();
		break;
	case COMMAND_BODIES_CONTACT:
		find_contacts();
		break;
	case COMMAND_BODIES_HOLD:
		hold_bodies();
		break;
	}
}