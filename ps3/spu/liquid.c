/* The liquid. The stand-in's LiquidSolver.cs explains the method.
 *
 * There is no room for a list of each particle's neighbours. Instead, the particles in and
 * around a cell are gathered once and serve all the particles of that cell, four at a time;
 * those out of range are masked out. */

#include "solver.h"

#define OUT_BLOCK       512     /* results are sent in blocks of this many particles */
#define CELL_BLOCK      128     /* cells fetched at once */
#define MAX_NEARBY      256     /* vectors; about 17 is normal. More are left out. */
#define FAR             1e18f   /* where to put what does not exist */

static vec_float4 *const x = big[0];
static vec_float4 *const y = big[1];
static vec_float4 *const a = big[2];          /* pressure, or x velocity */
static vec_float4 *const b = big[3];          /* y velocity */

static vec_float4 *const near_x = more, *const near_y = more + MAX_NEARBY;
static vec_float4 *const near_a = more + 2 * MAX_NEARBY, *const near_b = more + 3 * MAX_NEARBY;
static vec_float4 *const out_x = more + 4 * MAX_NEARBY;
static vec_float4 *const out_y = more + 4 * MAX_NEARBY + OUT_BLOCK / 4;
#define AFTER_OUT       (4 * MAX_NEARBY + 2 * (OUT_BLOCK / 4))
static liquid_obstacle_t *const obstacles = (liquid_obstacle_t *)(more + AFTER_OUT);
static liquid_cell_t *const cells = (liquid_cell_t *)(more + AFTER_OUT + MAX_OBSTACLES * 2); /* 2 vectors each */
_Static_assert(sizeof(liquid_obstacle_t) == 32 && sizeof(liquid_cell_t) == 32, "layout");
_Static_assert(AFTER_OUT + MAX_OBSTACLES * 2 + CELL_BLOCK * 2 <= MORE_VECTORS, "too much for more[]");
static uint32_t cells_from, cells_to; /* which ones are in there */

#define L job.liquid

/* Worked out once per command, for use with every particle */
static vec_float4 near_range2, one_per_range, one_per_range2, cone_slope;

static void prepare_constants(void)
{
	near_range2 = spu_splats(L.range * L.range);
	one_per_range = spu_splats(1 / L.range);
	one_per_range2 = spu_splats(1 / (L.range * L.range));
	cone_slope = spu_splats(L.gradient_scale / L.range);
}

static inline vec_float4 at_least(vec_float4 v, vec_float4 least)
{
	return spu_sel(v, least, spu_cmpgt(least, v));
}

static inline vec_float4 size_of(vec_float4 v)
{
	return spu_andc(v, (vec_float4)spu_splats(0x80000000u));
}

/* Moves particles out of the obstacles they are in. */
static void push_out(vec_float4 *px, vec_float4 *py, uint32_t vectors)
{
	const vec_float4 zero = spu_splats(0.0f), tiny = spu_splats(1e-12f);
	const vec_uint4 sign = spu_splats(0x80000000u);
	const vec_float4 radius = spu_splats(L.spacing / 2);
	uint32_t i, k;

	for (i = 0; i < vectors; i++) {
		vec_float4 vx = px[i], vy = py[i];
		for (k = 0; k < L.obstacle_count; k++) {
			const liquid_obstacle_t *o = &obstacles[k];
			const vec_float4 ox = spu_splats(o->x), oy = spu_splats(o->y), reach = spu_splats(o->reach);
			const vec_float4 dx = spu_sub(vx, ox), dy = spu_sub(vy, oy);
			const vec_float4 d2 = spu_madd(dx, dx, spu_mul(dy, dy));
			vec_uint4 hit = spu_cmpgt(spu_mul(reach, reach), d2);
			vec_float4 to_x, to_y;

			if (spu_extract(spu_gather(hit), 0) == 0) continue;
			if (o->half_height == 0) {
				const vec_float4 scale = spu_mul(inverse_root(at_least(d2, tiny)), reach);
				to_x = spu_madd(dx, scale, ox);
				to_y = spu_madd(dy, scale, oy);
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
				to_x = spu_add(ox, spu_nmsub(sin, new_v, spu_mul(cos, new_u)));
				to_y = spu_add(oy, spu_madd(sin, new_u, spu_mul(cos, new_v)));
			}
			vx = spu_sel(vx, to_x, hit);
			vy = spu_sel(vy, to_y, hit);
		}
		px[i] = vx;
		py[i] = vy;
	}
}

static inline vec_int4 round_down(vec_float4 v)
{
	const vec_int4 i = spu_convts(v, 0);
	return spu_add(i, (vec_int4)spu_cmpgt(spu_convtf(i, 0), v)); /* the mask is -1 */
}

static void predict(void)
{
	const uint32_t size = (L.to - L.from) * 4, offset = L.from * 4, vectors = size / 16;
	const vec_float4 h = spu_splats(L.h), fall = spu_splats(L.h * L.gravity);
	/* Faster ones would jump over each other, and through walls. */
	const vec_float4 fastest = spu_splats(0.9f * L.range / L.h);
	const vec_float4 pointer_x = spu_splats(L.pointer_x), pointer_y = spu_splats(L.pointer_y);
	const vec_float4 pull = spu_splats(10.0f), grip = spu_splats(15 * L.h < 1 ? 15 * L.h : 1.0f);
	const vec_float4 pull_range = spu_splats(100 * L.spacing * L.spacing);
	const vec_uint4 pointing = spu_splats(L.pointer_down ? 0xffffffffu : 0u);
	const vec_float4 per_cell = spu_splats(1 / L.range);
	uint32_t i;

	get(x, L.from_x + offset, size);
	get(y, L.from_y + offset, size);
	get(a, L.vx + offset, size);
	get(b, L.vy + offset, size);
	wait_for_dma();

	for (i = 0; i < vectors; i++) {
		const vec_float4 dx = spu_sub(pointer_x, x[i]), dy = spu_sub(pointer_y, y[i]);
		const vec_uint4 held = spu_and(pointing, spu_cmpgt(pull_range, spu_madd(dx, dx, spu_mul(dy, dy))));
		vec_float4 vx = a[i], vy = spu_add(b[i], fall), speed2, scale;
		vec_uint4 fast;

		vx = spu_sel(vx, spu_madd(spu_sub(spu_mul(dx, pull), vx), grip, vx), held);
		vy = spu_sel(vy, spu_madd(spu_sub(spu_mul(dy, pull), vy), grip, vy), held);
		speed2 = spu_madd(vx, vx, spu_mul(vy, vy));
		fast = spu_cmpgt(speed2, spu_mul(fastest, fastest));
		scale = spu_mul(fastest, inverse_root(at_least(speed2, spu_splats(1e-12f))));
		vx = spu_sel(vx, spu_mul(vx, scale), fast);
		vy = spu_sel(vy, spu_mul(vy, scale), fast);
		x[i] = spu_madd(h, vx, x[i]);
		y[i] = spu_madd(h, vy, y[i]);
	}
	push_out(x, y, vectors);
	for (i = 0; i < vectors; i++) {
		const vec_uint4 column = (vec_uint4)round_down(spu_mul(x[i], per_cell));
		const vec_uint4 row = (vec_uint4)round_down(spu_mul(y[i], per_cell));
		a[i] = (vec_float4)spu_add(
			spu_sl(spu_and(row, spu_splats((uint32_t)GRID_ROWS - 1)), 8), /* times GRID_COLUMNS */
			spu_and(column, spu_splats((uint32_t)GRID_COLUMNS - 1)));
	}

	put(x, L.x + offset, size);
	put(y, L.y + offset, size);
	put(a, L.place + offset, size);
}

/* ---- Sorting ---- */

/* While sorting, ends[c] is where the next particle of cell c goes. Afterwards it is where the
 * cell ends, and so where the next one starts. */
static uint16_t *const ends = (uint16_t *)((char *)big + sizeof(big[0])); /* takes up big[1] and big[2] */

static inline void add_range(liquid_cell_t *cell, uint32_t row, uint32_t first_column, uint32_t last_column)
{
	const uint32_t before = row * GRID_COLUMNS + first_column;
	const uint32_t first = before ? ends[before - 1] : 0;
	const uint32_t end = ends[row * GRID_COLUMNS + last_column];
	if (first == end) return;
	cell->ranges[cell->range_count].first = first;
	cell->ranges[cell->range_count++].end = end;
}

static void describe_cell(liquid_cell_t *cell, uint32_t c, uint32_t first)
{
	const uint32_t column = c % GRID_COLUMNS;
	int side;

	cell->first = first;
	cell->end = ends[c];
	cell->range_count = 0;
	for (side = -1; side <= 1; side++) {
		const uint32_t row = (c / GRID_COLUMNS + side) & (GRID_ROWS - 1);
		if (column == 0) {
			add_range(cell, row, GRID_COLUMNS - 1, GRID_COLUMNS - 1);
			add_range(cell, row, 0, 1);
		} else if (column == GRID_COLUMNS - 1) {
			add_range(cell, row, 0, 0);
			add_range(cell, row, column - 1, column);
		} else {
			add_range(cell, row, column - 1, column + 1);
		}
	}
}

/* Replaces each count by the sum of all the counts before it. */
static void add_up_counts(void)
{
	const vec_uchar16 last = (vec_uchar16)spu_splats(0x0e0f0e0fu);
	vec_ushort8 *const v = (vec_ushort8 *)ends;
	vec_ushort8 sum = spu_splats((unsigned short)0);
	uint32_t i;

	for (i = 0; i < GRID_CELLS / 8; i++) {
		const vec_ushort8 n = v[i];
		vec_ushort8 s = spu_add(n, spu_rlmaskqwbyte(n, -2));
		s = spu_add(s, spu_rlmaskqwbyte(s, -4));
		s = spu_add(s, spu_rlmaskqwbyte(s, -8));
		s = spu_add(s, sum);
		v[i] = spu_sub(s, n);
		sum = spu_shuffle(s, s, last);
	}
}

/* A counting sort by grid cell. One SPU does it alone, for all. */
static void sort(void)
{
	static liquid_split_t split __attribute__((aligned(16)));
	const uint32_t *const place = (const uint32_t *)big[0];
	uint16_t *const order = (uint16_t *)big[3];
	const uint32_t n = L.particles;
	uint32_t i, c, cell_count = 0, worker = 0;

	get(big[0], L.place, L.count * 4);
	for (i = 0; i < GRID_CELLS / 8; i++) ((vec_ushort8 *)ends)[i] = spu_splats((unsigned short)0);
	wait_for_dma();

	/* Neighbours are often in the same cell, so handle them together. */
	for (i = 0; i < n;) {
		const uint32_t first = i;
		c = place[i];
		do i++; while (i < n && place[i] == c);
		ends[c] += i - first;
	}
	add_up_counts();
	for (i = 0; i < n;) {
		uint32_t to;
		c = place[i];
		to = ends[c];
		do order[to++] = i++; while (i < n && place[i] == c);
		ends[c] = to;
	}
	for (; i < L.count; i++) order[i] = i;
	put(order, L.order, L.count * 2);

	for (i = 0; i < n; i = ends[c]) {
		const uint32_t slot = cell_count % CELL_BLOCK;
		c = place[order[i]];
		describe_cell(&cells[slot], c, i);
		/* A cell can lie across several slices. */
		while (worker < L.workers && slice_start(L.count, worker, L.workers) < ends[c])
			split.cell_from[worker++] = cell_count;
		cell_count++;
		if (slot == CELL_BLOCK - 1) {
			put(cells, L.cells + (cell_count - CELL_BLOCK) * sizeof(liquid_cell_t), CELL_BLOCK * sizeof(liquid_cell_t));
			wait_for_dma();
		}
	}
	put(cells, L.cells + cell_count / CELL_BLOCK * CELL_BLOCK * sizeof(liquid_cell_t), cell_count % CELL_BLOCK * sizeof(liquid_cell_t));
	while (worker < L.workers) split.cell_from[worker++] = cell_count;
	split.cell_count = cell_count;
	put(&split, L.split, sizeof(split));
	wait_for_dma();
}

/* Puts a slice of every column in order. */
static void gather_columns(void)
{
	const uint16_t *const order = (const uint16_t *)big[3];
	const uint32_t *const from = (const uint32_t *)big[0];
	const uint32_t n = L.to - L.from;
	uint32_t i, k;

	if (n == 0) return;
	get(big[3], L.order + L.from * 2, n * 2);
	for (k = 0; k < GATHERED; k++) {
		vec_uint4 *const to = (vec_uint4 *)big[1];
		get(big[0], L.unsorted[k], L.count * 4);
		wait_for_dma(); /* for the previous column to leave, too */
		for (i = 0; i < n; i += 4) {
			const vec_uint4 v = { from[order[i]], from[order[i + 1]], from[order[i + 2]], from[order[i + 3]] };
			to[i / 4] = v;
		}
		put(big[1], L.sorted[k] + L.from * 4, n * 4);
	}
	wait_for_dma();
}

/* ---- Neighbours ---- */

static const liquid_cell_t *cell_at(uint32_t i)
{
	if (i < cells_from || i >= cells_to) {
		const uint32_t n = L.cell_to - i < CELL_BLOCK ? L.cell_to - i : CELL_BLOCK;
		get(cells, L.cells + i * sizeof(liquid_cell_t), n * sizeof(liquid_cell_t));
		wait_for_dma();
		cells_from = i;
		cells_to = i + n;
	}
	return &cells[i - cells_from];
}

/* Collects what is in and around a cell, and `extra` more columns with it. Returns the number of
 * vectors, a multiple of 4. */
static inline __attribute__((always_inline)) uint32_t gather(const liquid_cell_t *cell, int extra)
{
	const vec_float4 far_away = spu_splats(FAR);
	const vec_int4 lanes = { 0, 1, 2, 3 };
	uint32_t n = 0, r;

	for (r = 0; r < cell->range_count; r++) {
		const uint32_t first = cell->ranges[r].first, end = cell->ranges[r].end;
		const vec_int4 before = spu_splats((int)first - 1), after = spu_splats((int)end);
		uint32_t i;

		/* The vectors at either end may contain others, perhaps from the next range. */
		for (i = first / 4; i < (end + 3) / 4 && n < MAX_NEARBY; i++, n++) {
			const vec_int4 index = spu_add(spu_splats((int)i * 4), lanes);
			const vec_uint4 mine = spu_and(spu_cmpgt(index, before), spu_cmpgt(after, index));
			near_x[n] = spu_sel(far_away, x[i], mine);
			near_y[n] = spu_sel(far_away, y[i], mine);
			if (extra > 0) near_a[n] = a[i];
			if (extra > 1) near_b[n] = b[i];
		}
	}
	for (; n & 3; n++) near_x[n] = near_y[n] = far_away; /* MAX_NEARBY is a multiple of 4 */
	return n;
}

#define SUM4(s) spu_add(spu_add(s##0, s##1), spu_add(s##2, s##3))

/* How densely particle i is surrounded, turned into how hard it should push. */
static inline float pressure_of(uint32_t i, uint32_t n)
{
	const vec_float4 zero = spu_splats(0.0f), one = spu_splats(1.0f), tiny = spu_splats(1e-12f);
	const vec_float4 px = spu_splats(((const float *)x)[i]), py = spu_splats(((const float *)y)[i]);
	const vec_float4 range2 = near_range2, per_range = one_per_range, per_range2 = one_per_range2, slope = cone_slope;
	vec_float4 density0 = zero, density1 = zero, density2 = zero, density3 = zero;
	vec_float4 sum_x0 = zero, sum_x1 = zero, sum_x2 = zero, sum_x3 = zero;
	vec_float4 sum_y0 = zero, sum_y1 = zero, sum_y2 = zero, sum_y3 = zero;
	vec_float4 squares0 = zero, squares1 = zero, squares2 = zero, squares3 = zero;
	float excess, sx, sy;
	uint32_t j;

#define PRESS(k) do { \
		vec_float4 dx = spu_sub(px, near_x[j + k]); \
		vec_float4 dy = spu_sub(py, near_y[j + k]); \
		vec_float4 r2 = spu_madd(dx, dx, spu_mul(dy, dy)); \
		vec_uint4 close = spu_cmpgt(range2, r2); \
		vec_float4 hill = spu_and(spu_nmsub(r2, per_range2, one), (vec_float4)close); \
		vec_float4 safe = at_least(r2, tiny); \
		vec_float4 inverse = inverse_root(safe); \
		vec_float4 cone = spu_nmsub(spu_mul(safe, inverse), per_range, one); \
		vec_float4 g = spu_and(spu_mul(spu_mul(slope, inverse), spu_mul(cone, cone)), (vec_float4)close); \
		density##k = spu_madd(spu_mul(hill, hill), hill, density##k); \
		sum_x##k = spu_madd(g, dx, sum_x##k); \
		sum_y##k = spu_madd(g, dy, sum_y##k); \
		squares##k = spu_madd(spu_mul(g, g), r2, squares##k); \
	} while (0)
	for (j = 0; j < n; j += 4) {
		PRESS(0); PRESS(1); PRESS(2); PRESS(3);
	}
	/* Only push apart: pulling together makes the surface clump. */
	excess = L.density_scale * add_up(SUM4(density)) - 1;
	if (excess <= 0) return 0;
	sx = add_up(SUM4(sum_x));
	sy = add_up(SUM4(sum_y));
	return excess / (add_up(SUM4(squares)) + sx * sx + sy * sy + L.softness);
}

static inline float within(float v, float most)
{
	return v > most ? most : v < -most ? -most : v;
}

/* Where particle i ends up when it and its neighbours push each other. */
static inline void shift(uint32_t i, uint32_t n, float *to_x, float *to_y)
{
	const vec_float4 zero = spu_splats(0.0f), one = spu_splats(1.0f), tiny = spu_splats(1e-12f);
	const vec_float4 px = spu_splats(((const float *)x)[i]), py = spu_splats(((const float *)y)[i]);
	const vec_float4 pressure = spu_splats(((const float *)a)[i]);
	const vec_float4 range2 = near_range2, per_range = one_per_range, slope = cone_slope;
	const float most = 0.2f * L.spacing;
	vec_float4 sum_x0 = zero, sum_x1 = zero, sum_x2 = zero, sum_x3 = zero;
	vec_float4 sum_y0 = zero, sum_y1 = zero, sum_y2 = zero, sum_y3 = zero;
	uint32_t j;

#define SHIFT(k) do { \
		vec_float4 dx = spu_sub(px, near_x[j + k]); \
		vec_float4 dy = spu_sub(py, near_y[j + k]); \
		vec_float4 r2 = spu_madd(dx, dx, spu_mul(dy, dy)); \
		vec_uint4 close = spu_cmpgt(range2, r2); \
		vec_float4 safe = at_least(r2, tiny); \
		vec_float4 inverse = inverse_root(safe); \
		vec_float4 cone = spu_nmsub(spu_mul(safe, inverse), per_range, one); \
		vec_float4 g = spu_mul(spu_mul(slope, inverse), spu_mul(cone, cone)); \
		vec_float4 push = spu_and(spu_mul(g, spu_add(pressure, near_a[j + k])), (vec_float4)close); \
		sum_x##k = spu_madd(push, dx, sum_x##k); \
		sum_y##k = spu_madd(push, dy, sum_y##k); \
	} while (0)
	for (j = 0; j < n; j += 4) {
		SHIFT(0); SHIFT(1); SHIFT(2); SHIFT(3);
	}
	*to_x = ((const float *)x)[i] + within(add_up(SUM4(sum_x)), most);
	*to_y = ((const float *)y)[i] + within(add_up(SUM4(sum_y)), most);
}

/* Viscosity: particle i drifts towards its neighbours' average velocity. */
static inline void smooth(uint32_t i, uint32_t n, float *to_x, float *to_y)
{
	const vec_float4 zero = spu_splats(0.0f), one = spu_splats(1.0f);
	const vec_float4 px = spu_splats(((const float *)x)[i]), py = spu_splats(((const float *)y)[i]);
	const vec_float4 vx = spu_splats(((const float *)a)[i]), vy = spu_splats(((const float *)b)[i]);
	const vec_float4 range2 = near_range2, per_range2 = one_per_range2;
	const float scale = L.viscosity * L.density_scale;
	vec_float4 sum_x0 = zero, sum_x1 = zero, sum_x2 = zero, sum_x3 = zero;
	vec_float4 sum_y0 = zero, sum_y1 = zero, sum_y2 = zero, sum_y3 = zero;
	uint32_t j;

#define SMOOTH(k) do { \
		vec_float4 dx = spu_sub(px, near_x[j + k]); \
		vec_float4 dy = spu_sub(py, near_y[j + k]); \
		vec_float4 r2 = spu_madd(dx, dx, spu_mul(dy, dy)); \
		vec_float4 hill = spu_and(spu_nmsub(r2, per_range2, one), (vec_float4)spu_cmpgt(range2, r2)); \
		vec_float4 weight = spu_mul(spu_mul(hill, hill), hill); \
		sum_x##k = spu_madd(weight, spu_sub(near_a[j + k], vx), sum_x##k); \
		sum_y##k = spu_madd(weight, spu_sub(near_b[j + k], vy), sum_y##k); \
	} while (0)
	for (j = 0; j < n; j += 4) {
		SMOOTH(0); SMOOTH(1); SMOOTH(2); SMOOTH(3);
	}
	*to_x = ((const float *)a)[i] + scale * add_up(SUM4(sum_x));
	*to_y = ((const float *)b)[i] + scale * add_up(SUM4(sum_y));
}

/* Goes through the slice block by block, and through each block cell by cell. */
static inline __attribute__((always_inline)) void for_slice(uint32_t command, int extra, uint32_t to_x, uint32_t to_y)
{
	float *const ox = (float *)out_x, *const oy = (float *)out_y;
	uint32_t at, c = L.cell_from;

	for (at = L.from; at < L.to; at += OUT_BLOCK) {
		const uint32_t block_end = L.to - at < OUT_BLOCK ? L.to : at + OUT_BLOCK;
		const uint32_t size = (block_end - at) * 4;

		wait_for_dma(); /* the previous block must have left the buffers */
		while (c < L.cell_to) {
			const liquid_cell_t *const cell = cell_at(c);
			const uint32_t first = cell->first > at ? cell->first : at;
			const uint32_t end = cell->end < block_end ? cell->end : block_end;
			uint32_t i, n;

			if (first >= block_end) break;
			n = gather(cell, extra);
			for (i = first; i < end; i++) {
				if (command == COMMAND_LIQUID_PRESSURE) ox[i - at] = pressure_of(i, n);
				else if (command == COMMAND_LIQUID_SHIFT) shift(i, n, &ox[i - at], &oy[i - at]);
				else smooth(i, n, &ox[i - at], &oy[i - at]);
			}
			if (cell->end > block_end) break; /* the next block has the rest of it */
			c++;
		}
		if (command == COMMAND_LIQUID_SHIFT) push_out(out_x, out_y, size / 16);
		put(out_x, to_x + at * 4, size);
		if (command != COMMAND_LIQUID_PRESSURE) put(out_y, to_y + at * 4, size);
	}
}

void liquid_command(uint32_t command)
{
	const uint32_t size = L.count * 4;
	uint32_t i;

	prepare_constants();
	switch (command) {
	case COMMAND_LIQUID_LOAD:
		get(obstacles, L.obstacles, L.obstacle_count * sizeof(liquid_obstacle_t));
		wait_for_dma();
		break;
	case COMMAND_LIQUID_PREDICT:
		predict();
		break;
	case COMMAND_LIQUID_SORT:
		sort();
		break;
	case COMMAND_LIQUID_GATHER:
		cells_from = cells_to = 0; /* the cells have changed */
		gather_columns();
		break;
	case COMMAND_LIQUID_PRESSURE:
		get(x, L.x, size);
		get(y, L.y, size);
		wait_for_dma();
		for_slice(COMMAND_LIQUID_PRESSURE, 0, L.pressure, 0);
		break;
	case COMMAND_LIQUID_SHIFT:
		/* Every SPU still has the positions from before, so they can be replaced right away. */
		get(a, L.pressure, size);
		wait_for_dma();
		for_slice(COMMAND_LIQUID_SHIFT, 1, L.x, L.y);
		break;
	case COMMAND_LIQUID_VELOCITY: {
		const vec_float4 per_h = spu_splats(1 / L.h);
		get(x, L.x, size);
		get(y, L.y, size);
		get(a, L.from_x, size);
		get(b, L.from_y, size);
		wait_for_dma();
		for (i = 0; i < L.count / 4; i++) {
			a[i] = spu_mul(spu_sub(x[i], a[i]), per_h);
			b[i] = spu_mul(spu_sub(y[i], b[i]), per_h);
		}
		for_slice(COMMAND_LIQUID_VELOCITY, 2, L.vx, L.vy);
		break;
	}
	}
}
