/* Rigid bodies. The stand-in's RigidSolver.cs explains the method.
 *
 * Finding contacts is shared out: each SPU compares its slice of the bodies with all later ones.
 * Solving is done by one SPU alone, which has all the bodies in its memory and works on groups
 * of 4 contacts at a time. No two contacts in a group move the same body. */

#include "solver.h"

#define R job.rigid

#define SLOP                0.005f  /* overlap that is left alone */
#define PUSH_SPEED          3.0f    /* overlaps separate no faster than this */
#define BOUNCE_THRESHOLD    1.0f    /* slower impacts do not bounce */
#define MAX_SPEED           200.0f
#define PI                  3.14159265f

/* ---- Vectors ---- */

typedef struct { float x, y; } v2;

static inline v2 vec(float x, float y) { v2 r = { x, y }; return r; }
static inline v2 add(v2 a, v2 b) { return vec(a.x + b.x, a.y + b.y); }
static inline v2 sub(v2 a, v2 b) { return vec(a.x - b.x, a.y - b.y); }
static inline v2 scale(v2 a, float k) { return vec(a.x * k, a.y * k); }
static inline float dot(v2 a, v2 b) { return a.x * b.x + a.y * b.y; }
static inline float cross(v2 a, v2 b) { return a.x * b.y - a.y * b.x; }
static inline float least(float a, float b) { return a < b ? a : b; }
static inline float most(float a, float b) { return a > b ? a : b; }
static inline float size(float a) { return a < 0 ? -a : a; }

static inline float root(float v)
{
	const vec_float4 s = spu_splats(v);
	return v > 0 ? spu_extract(spu_mul(s, inverse_root(s)), 0) : 0;
}

static inline vec_float4 lower(vec_float4 a, vec_float4 b) { return spu_sel(a, b, spu_cmpgt(a, b)); }
static inline vec_float4 higher(vec_float4 a, vec_float4 b) { return spu_sel(b, a, spu_cmpgt(a, b)); }
static inline vec_float4 size4(vec_float4 a) { return spu_andc(a, (vec_float4)spu_splats(0x80000000u)); }

/* Turns 4 rows of 4 on their side. Doing it twice gives the original. */
static inline void transpose(vec_float4 *a, vec_float4 *b, vec_float4 *c, vec_float4 *d)
{
	const vec_uchar16 high = { 0, 1, 2, 3, 16, 17, 18, 19, 4, 5, 6, 7, 20, 21, 22, 23 };
	const vec_uchar16 low = { 8, 9, 10, 11, 24, 25, 26, 27, 12, 13, 14, 15, 28, 29, 30, 31 };
	const vec_float4 t0 = spu_shuffle(*a, *c, high), t1 = spu_shuffle(*a, *c, low);
	const vec_float4 t2 = spu_shuffle(*b, *d, high), t3 = spu_shuffle(*b, *d, low);
	*a = spu_shuffle(t0, t2, high);
	*b = spu_shuffle(t0, t2, low);
	*c = spu_shuffle(t1, t3, high);
	*d = spu_shuffle(t1, t3, low);
}

static inline void sine_cosine(vec_float4 v, vec_float4 *sine, vec_float4 *cosine)
{
	const vec_float4 one = spu_splats(1.0f);
	const vec_uint4 one_bit = spu_splats(1u);
	/* How many quarter turns, rounded, and what is left: at most 1/8 turn either way. */
	const vec_float4 turns = spu_madd(v, spu_splats(2 / PI), spu_splats(0.5f));
	const vec_int4 down = spu_convts(turns, 0);
	const vec_int4 whole = spu_add(down, (vec_int4)spu_cmpgt(spu_convtf(down, 0), turns));
	const vec_uint4 quarter = (vec_uint4)whole;
	const vec_float4 k = spu_convtf(whole, 0);
	const vec_float4 r = spu_nmsub(k, spu_splats(4.8382679e-4f), spu_nmsub(k, spu_splats(1.5703125f), v));
	const vec_float4 r2 = spu_mul(r, r);
	vec_float4 s, c;
	vec_uint4 swap, negative;

	s = spu_madd(r2, spu_splats(-1.9515296e-4f), spu_splats(8.3321609e-3f));
	s = spu_madd(r2, s, spu_splats(-1.6666655e-1f));
	s = spu_madd(spu_mul(r2, r), s, r);
	c = spu_madd(r2, spu_splats(2.4433157e-5f), spu_splats(-1.3887316e-3f));
	c = spu_madd(r2, c, spu_splats(4.1666646e-2f));
	c = spu_madd(spu_mul(r2, r2), c, spu_nmsub(r2, spu_splats(0.5f), one));

	swap = spu_cmpgt(spu_and(quarter, one_bit), spu_splats(0u));
	*sine = spu_sel(s, c, swap);
	*cosine = spu_sel(c, s, swap);
	negative = spu_sl(spu_and(quarter, spu_splats(2u)), 30);
	*sine = (vec_float4)spu_xor((vec_uint4)*sine, negative);
	negative = spu_sl(spu_and(spu_add(quarter, one_bit), spu_splats(2u)), 30);
	*cosine = (vec_float4)spu_xor((vec_uint4)*cosine, negative);
}

/* ---- Finding contacts ---- */

#define CONTACT_BLOCK   16      /* contacts sent, and memories fetched, at once */

typedef struct { float x, y, sin, cos; } place_t;

_Static_assert(sizeof(rigid_contact_t) == 128 && sizeof(rigid_memory_t) == 32, "layout");

static place_t *const places = (place_t *)big;
static rigid_motion_t *const motions = (rigid_motion_t *)((char *)big + sizeof(big[0]));
static rigid_shape_t *const shapes = (rigid_shape_t *)((char *)big + 2 * sizeof(big[0]));
static rigid_surface_t *const surfaces = (rigid_surface_t *)((char *)big + 3 * sizeof(big[0]));

#define BOUND_VECTORS   (2048 / 4)
static vec_float4 *const low_x = more;
static vec_float4 *const high_x = more + BOUND_VECTORS;
static vec_float4 *const low_y = more + 2 * BOUND_VECTORS;
static vec_float4 *const high_y = more + 3 * BOUND_VECTORS;

static rigid_contact_t *const out_contacts = (rigid_contact_t *)(more + 4 * BOUND_VECTORS);     /* 2 blocks */
static rigid_memory_t *const out_memory = (rigid_memory_t *)(more + 4 * BOUND_VECTORS + 256);   /* 2 blocks */
static rigid_memory_t *const in_memory = (rigid_memory_t *)(more + 4 * BOUND_VECTORS + 320);    /* 1 block */
_Static_assert(4 * BOUND_VECTORS + 320 + CONTACT_BLOCK * 2 <= MORE_VECTORS, "too much for more[]");
static uint32_t found, known, known_from; /* known: the next old memory to look at */

static void fetch_places(void)
{
	const uint32_t n = R.count, vectors = (n + 3) / 4;
	const vec_float4 dt = spu_splats(R.dt), margin = spu_splats(4 * SLOP), zero = spu_splats(0.0f);
	uint32_t i;

	get(places, R.poses, n * 16);
	get(motions, R.motions, n * 16);
	get(shapes, R.shapes, n * 16);
	get(surfaces, R.surfaces, n * 16);
	wait_for_dma();

	for (i = 0; i < vectors; i++) {
		vec_float4 *const p = big[0] + i * 4, *const m = big[1] + i * 4, *const s = big[2] + i * 4;
		vec_float4 x = p[0], y = p[1], angle = p[2], p3 = p[3], sine, cosine;
		vec_float4 vx = m[0], vy = m[1], spin = m[2], m3 = m[3];
		vec_float4 half_x = s[0], half_y = s[1], mass = s[2], inertia = s[3];
		vec_float4 reach_x, reach_y;
		vec_uint4 circle;

		transpose(&x, &y, &angle, &p3);
		transpose(&vx, &vy, &spin, &m3);
		transpose(&half_x, &half_y, &mass, &inertia);
		sine_cosine(angle, &sine, &cosine);
		circle = spu_cmpeq(half_y, zero);
		reach_x = spu_madd(size4(cosine), half_x, spu_mul(size4(sine), half_y));
		reach_y = spu_madd(size4(sine), half_x, spu_mul(size4(cosine), half_y));
		reach_x = spu_madd(size4(vx), dt, spu_add(margin, spu_sel(reach_x, half_x, circle)));
		reach_y = spu_madd(size4(vy), dt, spu_add(margin, spu_sel(reach_y, half_x, circle)));
		low_x[i] = spu_sub(x, reach_x);
		high_x[i] = spu_add(x, reach_x);
		low_y[i] = spu_sub(y, reach_y);
		high_y[i] = spu_add(y, reach_y);

		transpose(&x, &y, &sine, &cosine);
		p[0] = x;
		p[1] = y;
		p[2] = sine;
		p[3] = cosine;
	}
	/* What is beyond the last body touches nothing. */
	for (i = n; i % 4; i++) ((float *)low_x)[i] = 1e30f;
}

/* What the last step remembered of this pair. Both lists are in the same order. */
static const rigid_memory_t *recall(uint32_t bodies)
{
	while (known < R.old_count) {
		const rigid_memory_t *m;
		if (known >= known_from + CONTACT_BLOCK || known_from == 0xffffffff) {
			const uint32_t left = R.old_count - known;
			known_from = known;
			get(in_memory, R.old_memory + (R.worker * R.capacity + known) * sizeof(rigid_memory_t),
				(left < CONTACT_BLOCK ? left : CONTACT_BLOCK) * sizeof(rigid_memory_t));
			wait_for_dma();
		}
		m = &in_memory[known - known_from];
		if (m->bodies == bodies) return m;
		if (m->bodies > bodies) return 0;
		known++;
	}
	return 0;
}

static void send_contacts(uint32_t first, uint32_t n)
{
	const uint32_t to = R.worker * R.capacity + first, slot = first % (2 * CONTACT_BLOCK);
	wait_for_dma(); /* the other block must have left before it is filled again */
	put(out_contacts + slot, R.contacts + to * sizeof(rigid_contact_t), n * sizeof(rigid_contact_t));
	put(out_memory + slot, R.new_memory + to * sizeof(rigid_memory_t), n * sizeof(rigid_memory_t));
}

typedef struct {
	v2 at, normal;                  /* normal: from a to b */
	v2 points[2];
	float separations[2];
	uint32_t features[2];           /* never 0 */
	uint32_t count;
} touch_t;

static inline v2 position(uint32_t i) { return vec(places[i].x, places[i].y); }
static inline int is_circle(uint32_t i) { return shapes[i].half_height == 0; }

static inline void add_point(touch_t *t, v2 at, float separation, uint32_t feature)
{
	t->points[t->count] = at;
	t->separations[t->count] = separation;
	t->features[t->count++] = feature;
}

static void circle_circle(touch_t *t, uint32_t a, uint32_t b, float margin)
{
	const v2 d = sub(position(b), position(a));
	const float distance = root(dot(d, d));
	const float separation = distance - shapes[a].half_width - shapes[b].half_width;
	if (separation > margin) return;
	t->normal = distance > 1e-6f ? scale(d, 1 / distance) : vec(0, 1);
	add_point(t, add(position(a), scale(t->normal, shapes[a].half_width + separation / 2)), separation, 1);
}

static void box_circle(touch_t *t, uint32_t box, uint32_t circle, float margin, int flip)
{
	const float s = places[box].sin, c = places[box].cos;
	const v2 d = sub(position(circle), position(box));
	const v2 local = vec(c * d.x + s * d.y, c * d.y - s * d.x);
	const v2 half = vec(shapes[box].half_width, shapes[box].half_height);
	const v2 nearest = vec(most(-half.x, least(half.x, local.x)), most(-half.y, least(half.y, local.y)));
	const v2 gap = sub(local, nearest);
	const float radius = shapes[circle].half_width;
	float distance = root(dot(gap, gap)), separation;
	v2 normal;

	if (distance > 1e-6f) {
		normal = scale(gap, 1 / distance);
	} else { /* the centre is inside: leave by the nearest side */
		const v2 depth = vec(half.x - size(local.x), half.y - size(local.y));
		normal = depth.x < depth.y ? vec(local.x < 0 ? -1 : 1, 0) : vec(0, local.y < 0 ? -1 : 1);
		distance = -least(depth.x, depth.y);
	}
	separation = distance - radius;
	if (separation > margin) return;
	normal = vec(c * normal.x - s * normal.y, s * normal.x + c * normal.y);
	t->normal = flip ? scale(normal, -1) : normal;
	add_point(t, sub(position(circle), scale(normal, radius + separation / 2)), separation, 1);
}

/* Corners counterclockwise, and the outward normal of the edge that starts at each. */
static void outline(uint32_t i, v2 *corners, v2 *normals)
{
	const v2 u = vec(places[i].cos, places[i].sin), v = vec(-u.y, u.x), p = position(i);
	const v2 x = scale(u, shapes[i].half_width), y = scale(v, shapes[i].half_height);
	corners[0] = sub(sub(p, x), y);
	corners[1] = sub(add(p, x), y);
	corners[2] = add(add(p, x), y);
	corners[3] = add(sub(p, x), y);
	normals[0] = scale(v, -1);
	normals[1] = u;
	normals[2] = v;
	normals[3] = scale(u, -1);
}

static uint32_t widest_gap(const v2 *corners, const v2 *normals, const v2 *others, float *widest)
{
	uint32_t best = 0, i, j;
	*widest = -1e30f;
	for (i = 0; i < 4; i++) {
		float gap = 1e30f;
		for (j = 0; j < 4; j++) gap = least(gap, dot(normals[i], sub(others[j], corners[i])));
		if (gap > *widest) {
			*widest = gap;
			best = i;
		}
	}
	return best;
}

static void box_box(touch_t *t, uint32_t a, uint32_t b, float margin)
{
	v2 corners[2][4], normals[2][4], normal, origin, along, q1, q2, p[2];
	float gap_a, gap_b, length, u1, u2;
	uint32_t edge_a, edge_b, edge, facing = 0, i, r;

	outline(a, corners[0], normals[0]);
	outline(b, corners[1], normals[1]);
	edge_a = widest_gap(corners[0], normals[0], corners[1], &gap_a);
	if (gap_a > margin) return;
	edge_b = widest_gap(corners[1], normals[1], corners[0], &gap_b);
	if (gap_b > margin) return;

	/* r: the box with the reference edge. A slight preference for a stops it flickering. */
	r = gap_b > gap_a + 0.1f * SLOP;
	edge = r ? edge_b : edge_a;
	normal = normals[r][edge];

	/* Clip the most opposed edge of the other box to the sides of the reference edge. */
	for (i = 1; i < 4; i++)
		if (dot(normals[!r][i], normal) < dot(normals[!r][facing], normal)) facing = i;
	origin = corners[r][edge];
	along = sub(corners[r][(edge + 1) & 3], origin);
	length = root(dot(along, along));
	along = scale(along, 1 / length);
	q1 = corners[!r][facing];
	q2 = corners[!r][(facing + 1) & 3];
	u1 = dot(sub(q1, origin), along);
	u2 = dot(sub(q2, origin), along);
	if (u2 > length || u1 < 0) return;
	p[0] = u1 > length ? add(q1, scale(sub(q2, q1), (u1 - length) / (u1 - u2))) : q1;
	p[1] = u2 < 0 ? add(q1, scale(sub(q2, q1), u1 / (u1 - u2))) : q2;

	t->normal = r ? scale(normal, -1) : normal;
	for (i = 0; i < 2; i++) {
		const float separation = dot(sub(p[i], origin), normal);
		if (separation <= margin)
			add_point(t, sub(p[i], scale(normal, separation / 2)), separation, 128 | r << 6 | edge << 4 | facing << 2 | i);
	}
}

static inline float thinnest(uint32_t i)
{
	if (shapes[i].inverse_mass == 0) return 1e30f;
	return is_circle(i) ? shapes[i].half_width : least(shapes[i].half_width, shapes[i].half_height);
}

static void collide(uint32_t a, uint32_t b)
{
	const rigid_motion_t *const ma = &motions[a], *const mb = &motions[b];
	const rigid_shape_t *const sa = &shapes[a], *const sb = &shapes[b];
	const v2 relative = vec(mb->vx - ma->vx, mb->vy - ma->vy);
	/* Contacts are found a little before touching, sooner for fast bodies, so that they stop at
	 * the surface instead of inside it or beyond. */
	const float travel = root(dot(relative, relative)) * R.dt;
	const float margin = most(4 * SLOP, least(travel, least(thinnest(a), thinnest(b)) / 2));
	const rigid_memory_t *old;
	rigid_contact_t *c;
	rigid_memory_t *m;
	touch_t t;
	uint32_t i, j;

	t.count = 0;
	if (is_circle(a)) {
		if (is_circle(b)) circle_circle(&t, a, b, margin);
		else box_circle(&t, b, a, margin, 1);
	} else {
		if (is_circle(b)) box_circle(&t, a, b, margin, 0);
		else box_box(&t, a, b, margin);
	}
	if (t.count == 0 || found == R.capacity) return;

	c = &out_contacts[found % (2 * CONTACT_BLOCK)];
	m = &out_memory[found % (2 * CONTACT_BLOCK)];
	c->bodies = (sa->inverse_mass == 0 ? RIGID_NOBODY : a) << 16 | (sb->inverse_mass == 0 ? RIGID_NOBODY : b);
	c->slot = R.worker * R.capacity + found;
	c->nx = t.normal.x;
	c->ny = t.normal.y;
	c->friction = root(surfaces[a].friction * surfaces[b].friction);
	c->bounce = most(surfaces[a].bounce, surfaces[b].bounce);
	c->mass_a = sa->inverse_mass;
	c->inertia_a = sa->inverse_inertia;
	c->mass_b = sb->inverse_mass;
	c->inertia_b = sb->inverse_inertia;
	m->bodies = a << 16 | b;
	m->reserved = 0;
	old = recall(m->bodies);

	for (i = 0; i < 2; i++) {
		static const rigid_point_t nothing;
		rigid_point_t *const p = &c->points[i];
		const v2 n = t.normal, tangent = vec(-n.y, n.x);
		v2 arm_a, arm_b;
		float mass, na, nb, ta, tb;

		*p = nothing;
		m->features[i] = 0;
		m->normal[i] = m->tangent[i] = 0;
		if (i >= t.count) continue;
		m->features[i] = t.features[i];
		arm_a = sub(t.points[i], position(a));
		arm_b = sub(t.points[i], position(b));
		mass = sa->inverse_mass + sb->inverse_mass;
		na = cross(arm_a, n);
		nb = cross(arm_b, n);
		ta = cross(arm_a, tangent);
		tb = cross(arm_b, tangent);
		p->ax = arm_a.x;
		p->ay = arm_a.y;
		p->bx = arm_b.x;
		p->by = arm_b.y;
		p->separation = t.separations[i] - dot(sub(arm_b, arm_a), n);
		p->normal_mass = 1 / (mass + sa->inverse_inertia * na * na + sb->inverse_inertia * nb * nb);
		p->tangent_mass = 1 / (mass + sa->inverse_inertia * ta * ta + sb->inverse_inertia * tb * tb);
		p->approach_speed = dot(add(relative, vec(ma->spin * arm_a.y - mb->spin * arm_b.y,
			mb->spin * arm_b.x - ma->spin * arm_a.x)), n);
		for (j = 0; old && j < 2; j++) {
			if (old->features[j] != t.features[i]) continue;
			p->normal_impulse = old->normal[j];
			p->tangent_impulse = old->tangent[j];
		}
	}
	found++;
	if (found % CONTACT_BLOCK == 0) send_contacts(found - CONTACT_BLOCK, CONTACT_BLOCK);
}

static void find_contacts(void)
{
	static rigid_count_t answer __attribute__((aligned(16)));
	const uint32_t vectors = (R.count + 3) / 4;
	uint32_t a, v;

	fetch_places();
	found = known = 0;
	known_from = 0xffffffff;
	for (a = R.from; a < R.to; a++) {
		const vec_float4 left = spu_splats(((float *)low_x)[a]), right = spu_splats(((float *)high_x)[a]);
		const vec_float4 bottom = spu_splats(((float *)low_y)[a]), top = spu_splats(((float *)high_y)[a]);
		const int fixed = shapes[a].inverse_mass == 0;

		/* Going through all of them is quick, and unlike sorting always takes the same time. */
		for (v = (a + 1) / 4; v < vectors; v++) {
			const vec_uint4 apart = spu_or(
				spu_or(spu_cmpgt(low_x[v], right), spu_cmpgt(left, high_x[v])),
				spu_or(spu_cmpgt(low_y[v], top), spu_cmpgt(bottom, high_y[v])));
			uint32_t near = spu_extract(spu_gather(apart), 0) ^ 15, b;
			if (__builtin_expect(near == 0, 1)) continue;
			for (b = v * 4; near & 15; b++, near <<= 1)
				if ((near & 8) && b > a && !(fixed && shapes[b].inverse_mass == 0)) collide(a, b);
		}
	}
	if (found % CONTACT_BLOCK) send_contacts(found - found % CONTACT_BLOCK, found % CONTACT_BLOCK);
	wait_for_dma();
	answer.contacts = found;
	put(&answer, R.counts + R.worker * sizeof(answer), sizeof(answer));
	wait_for_dma();
}

/* ---- Making groups ---- */

/* 4 contacts on their side; the fields are those of rigid_contact_t. */
typedef struct {
	vec_float4 ax, ay, bx, by, separation, normal_mass, tangent_mass;
	vec_float4 normal_impulse, tangent_impulse, largest_impulse, approach_speed;
} points_t;

typedef struct {
	vec_uint4 bodies, slot;
	vec_float4 nx, ny, friction, bounce;
	vec_float4 mass_a, inertia_a, mass_b, inertia_b;
	points_t points[2];
} group_t;

_Static_assert(sizeof(group_t) == 4 * sizeof(rigid_contact_t), "layout");

#define OPEN_GROUPS     24
#define GROUP_BLOCK     32          /* groups per transfer: 16 KB */
#define READ_BLOCK      32          /* contacts per transfer */

/* While solving: big[0..2] hold the bodies and big[3] two blocks of groups. */
static vec_float4 *const velocity = (vec_float4 *)big;                              /* vx, vy, spin, inverse mass */
static vec_float4 *const moved = (vec_float4 *)((char *)big + sizeof(big[0]));      /* x, y, sine, cosine since the start */
static vec_float4 *const pose = (vec_float4 *)((char *)big + 2 * sizeof(big[0]));   /* x, y, angle at the start, turn since */
static group_t *const blocks = (group_t *)((char *)big + 3 * sizeof(big[0]));

static group_t *const open = (group_t *)more;                                       /* contacts still upright */
static rigid_contact_t *const incoming = (rigid_contact_t *)(more + OPEN_GROUPS * 32);
_Static_assert(OPEN_GROUPS * 32 + READ_BLOCK * 8 <= MORE_VECTORS, "too much for more[]");
static vec_ushort8 taken[OPEN_GROUPS];  /* the bodies in each open group */
static uint32_t filled[OPEN_GROUPS];
static uint32_t group_count;

static void clear_group(uint32_t i)
{
	const vec_uint4 zero = spu_splats(0u);
	vec_uint4 *const v = (vec_uint4 *)&open[i];
	uint32_t k;

	for (k = 0; k < 32; k++) v[k] = zero;
	/* An empty place belongs to nobody, and is remembered nowhere. */
	for (k = 0; k < 4; k++) {
		((rigid_contact_t *)&open[i])[k].bodies = RIGID_NOBODY << 16 | RIGID_NOBODY;
		((rigid_contact_t *)&open[i])[k].slot = 0xffffffff;
	}
	taken[i] = spu_splats((unsigned short)0xffff);
	filled[i] = 0;
}

static void close_group(uint32_t i)
{
	const vec_float4 *const from = (const vec_float4 *)&open[i];
	vec_float4 *const to = (vec_float4 *)&blocks[group_count % (2 * GROUP_BLOCK)];
	uint32_t k;

	if (group_count == RIGID_MAX_GROUPS) {
		clear_group(i);
		return;
	}
	for (k = 0; k < 8; k++) {
		vec_float4 a = from[k], b = from[k + 8], c = from[k + 16], d = from[k + 24];
		transpose(&a, &b, &c, &d);
		to[k * 4] = a;
		to[k * 4 + 1] = b;
		to[k * 4 + 2] = c;
		to[k * 4 + 3] = d;
	}
	group_count++;
	if (group_count % GROUP_BLOCK == 0) {
		wait_for_dma(); /* for the block that is filled next */
		put(&blocks[(group_count - GROUP_BLOCK) % (2 * GROUP_BLOCK)],
			R.groups + (group_count - GROUP_BLOCK) * sizeof(group_t), GROUP_BLOCK * sizeof(group_t));
	}
	clear_group(i);
}

static void add_contact(const rigid_contact_t *c)
{
	const uint32_t a = c->bodies >> 16, b = c->bodies & 0xffff;
	/* Any number of contacts can share a fixed body. */
	const vec_ushort8 is_a = spu_splats((unsigned short)(a == RIGID_NOBODY ? 0xfffe : a));
	const vec_ushort8 is_b = spu_splats((unsigned short)(b == RIGID_NOBODY ? 0xfffe : b));
	uint32_t i, fullest = 0;
	vec_float4 *to;

	for (i = 0; i < OPEN_GROUPS; i++) {
		const vec_uint4 same = (vec_uint4)spu_or(spu_cmpeq(taken[i], is_a), spu_cmpeq(taken[i], is_b));
		if (spu_extract(spu_gather(spu_cmpgt(same, spu_splats(0u))), 0) == 0) break;
		if (filled[i] > filled[fullest]) fullest = i;
	}
	if (i == OPEN_GROUPS) {
		i = fullest;
		close_group(i);
	}
	to = (vec_float4 *)&((rigid_contact_t *)&open[i])[filled[i]];
	to[0] = ((const vec_float4 *)c)[0];
	to[1] = ((const vec_float4 *)c)[1];
	to[2] = ((const vec_float4 *)c)[2];
	to[3] = ((const vec_float4 *)c)[3];
	to[4] = ((const vec_float4 *)c)[4];
	to[5] = ((const vec_float4 *)c)[5];
	to[6] = ((const vec_float4 *)c)[6];
	to[7] = ((const vec_float4 *)c)[7];
	((unsigned short *)&taken[i])[filled[i] * 2] = a;
	((unsigned short *)&taken[i])[filled[i] * 2 + 1] = b;
	if (++filled[i] == 4) close_group(i);
}

static void make_groups(void)
{
	static rigid_count_t counts[MAX_WORKERS + 2] __attribute__((aligned(16)));
	uint32_t w, at, i;

	get(counts, R.counts, R.workers * sizeof(rigid_count_t));
	wait_for_dma();
	group_count = 0;
	for (i = 0; i < OPEN_GROUPS; i++) clear_group(i);
	for (w = 0; w < R.workers; w++) {
		for (at = 0; at < counts[w].contacts; at += READ_BLOCK) {
			const uint32_t left = counts[w].contacts - at, n = left < READ_BLOCK ? left : READ_BLOCK;
			start_get(incoming, R.contacts + (w * R.capacity + at) * sizeof(rigid_contact_t), n * sizeof(rigid_contact_t), TAG + 1);
			wait_for(TAG + 1);
			for (i = 0; i < n; i++) add_contact(&incoming[i]);
		}
	}
	for (i = 0; i < OPEN_GROUPS; i++) if (filled[i] > 0) close_group(i);
	if (group_count % GROUP_BLOCK) {
		const uint32_t n = group_count % GROUP_BLOCK, first = group_count - n;
		put(&blocks[first % (2 * GROUP_BLOCK)], R.groups + first * sizeof(group_t), n * sizeof(group_t));
	}
	wait_for_dma();
}

/* ---- Solving ---- */

typedef struct { vec_float4 bias_rate, mass_scale, impulse_scale; } softness_t;

typedef struct {
	vec_float4 per_h;
	softness_t soft, against_fixed;
} solve_t;

typedef struct { vec_float4 vx, vy, spin, mass; } four_t;

static inline void load_four(const vec_float4 *from, vec_uint4 ids, four_t *f)
{
	f->vx = from[spu_extract(ids, 0)];
	f->vy = from[spu_extract(ids, 1)];
	f->spin = from[spu_extract(ids, 2)];
	f->mass = from[spu_extract(ids, 3)];
	transpose(&f->vx, &f->vy, &f->spin, &f->mass);
}

static inline void store_four(vec_float4 *to, vec_uint4 ids, four_t f)
{
	transpose(&f.vx, &f.vy, &f.spin, &f.mass);
	to[spu_extract(ids, 0)] = f.vx;
	to[spu_extract(ids, 1)] = f.vy;
	to[spu_extract(ids, 2)] = f.spin;
	to[spu_extract(ids, 3)] = f.mass;
}

static inline vec_uint4 first_bodies(const group_t *g) { return spu_and(spu_rlmask(g->bodies, -16), spu_splats(0xffffu)); }
static inline vec_uint4 second_bodies(const group_t *g) { return spu_and(g->bodies, spu_splats(0xffffu)); }

/* Pushes b along (x, y) and a the other way. */
static inline void push_apart(const group_t *g, const points_t *p, four_t *a, four_t *b, vec_float4 x, vec_float4 y)
{
	a->vx = spu_nmsub(g->mass_a, x, a->vx);
	a->vy = spu_nmsub(g->mass_a, y, a->vy);
	a->spin = spu_nmsub(g->inertia_a, spu_nmsub(p->ay, x, spu_mul(p->ax, y)), a->spin);
	b->vx = spu_madd(g->mass_b, x, b->vx);
	b->vy = spu_madd(g->mass_b, y, b->vy);
	b->spin = spu_madd(g->inertia_b, spu_nmsub(p->by, x, spu_mul(p->bx, y)), b->spin);
}

/* How fast b moves away from a at the contact, along (x, y). */
static inline vec_float4 speed_along(const points_t *p, const four_t *a, const four_t *b, vec_float4 x, vec_float4 y)
{
	const vec_float4 dx = spu_sub(spu_nmsub(b->spin, p->by, b->vx), spu_nmsub(a->spin, p->ay, a->vx));
	const vec_float4 dy = spu_sub(spu_madd(b->spin, p->bx, b->vy), spu_madd(a->spin, p->ax, a->vy));
	return spu_madd(dx, x, spu_mul(dy, y));
}

static inline void warm_start(group_t *g)
{
	const vec_uint4 ids_a = first_bodies(g), ids_b = second_bodies(g);
	four_t a, b;
	int j;

	load_four(velocity, ids_a, &a);
	load_four(velocity, ids_b, &b);
	for (j = 0; j < 2; j++) {
		const points_t *const p = &g->points[j];
		push_apart(g, p, &a, &b,
			spu_nmsub(p->tangent_impulse, g->ny, spu_mul(p->normal_impulse, g->nx)),
			spu_madd(p->tangent_impulse, g->nx, spu_mul(p->normal_impulse, g->ny)));
	}
	store_four(velocity, ids_a, a);
	store_four(velocity, ids_b, b);
}

static inline __attribute__((always_inline)) void solve(group_t *g, const solve_t *s, int push)
{
	const vec_float4 zero = spu_splats(0.0f), one = spu_splats(1.0f);
	const vec_uint4 ids_a = first_bodies(g), ids_b = second_bodies(g);
	const vec_uint4 fixed = spu_or(spu_cmpeq(g->mass_a, zero), spu_cmpeq(g->mass_b, zero));
	const vec_float4 nx = g->nx, ny = g->ny, tx = spu_sub(zero, ny), ty = nx;
	four_t a, b, da, db; /* da, db: x, y, sine, cosine of the movement so far */
	int j;

	load_four(velocity, ids_a, &a);
	load_four(velocity, ids_b, &b);
	load_four(moved, ids_a, &da);
	load_four(moved, ids_b, &db);

	for (j = 0; j < 2; j++) {
		points_t *const p = &g->points[j];
		/* The arms turn with their bodies. */
		const vec_float4 ax = spu_nmsub(da.spin, p->ay, spu_mul(da.mass, p->ax));
		const vec_float4 ay = spu_madd(da.spin, p->ax, spu_mul(da.mass, p->ay));
		const vec_float4 bx = spu_nmsub(db.spin, p->by, spu_mul(db.mass, p->bx));
		const vec_float4 by = spu_madd(db.spin, p->bx, spu_mul(db.mass, p->by));
		const vec_float4 dx = spu_add(spu_sub(db.vx, da.vx), spu_sub(bx, ax));
		const vec_float4 dy = spu_add(spu_sub(db.vy, da.vy), spu_sub(by, ay));
		const vec_float4 separation = spu_madd(dx, nx, spu_madd(dy, ny, p->separation));
		const vec_uint4 apart = spu_cmpgt(separation, zero);
		vec_float4 bias = zero, mass_scale = one, impulse_scale = zero, total, impulse;

		if (push) {
			const vec_float4 rate = spu_sel(s->soft.bias_rate, s->against_fixed.bias_rate, fixed);
			bias = higher(spu_mul(rate, lower(zero, spu_add(separation, spu_splats(SLOP)))), spu_splats(-PUSH_SPEED));
			mass_scale = spu_sel(s->soft.mass_scale, s->against_fixed.mass_scale, fixed);
			impulse_scale = spu_sel(s->soft.impulse_scale, s->against_fixed.impulse_scale, fixed);
			mass_scale = spu_sel(mass_scale, one, apart);
			impulse_scale = spu_sel(impulse_scale, zero, apart);
		}
		bias = spu_sel(bias, spu_mul(separation, s->per_h), apart); /* may close the gap, but no more */

		total = spu_madd(spu_mul(p->normal_mass, mass_scale), spu_add(speed_along(p, &a, &b, nx, ny), bias),
			spu_mul(impulse_scale, p->normal_impulse));
		total = higher(zero, spu_sub(p->normal_impulse, total));
		impulse = spu_sub(total, p->normal_impulse);
		p->normal_impulse = total;
		p->largest_impulse = higher(p->largest_impulse, total);
		push_apart(g, p, &a, &b, spu_mul(impulse, nx), spu_mul(impulse, ny));
	}
	for (j = 0; j < 2; j++) {
		points_t *const p = &g->points[j];
		const vec_float4 limit = spu_mul(g->friction, p->normal_impulse);
		const vec_float4 wanted = spu_nmsub(p->tangent_mass, speed_along(p, &a, &b, tx, ty), p->tangent_impulse);
		const vec_float4 total = higher(spu_sub(zero, limit), lower(limit, wanted));
		const vec_float4 impulse = spu_sub(total, p->tangent_impulse);
		p->tangent_impulse = total;
		push_apart(g, p, &a, &b, spu_mul(impulse, tx), spu_mul(impulse, ty));
	}
	store_four(velocity, ids_a, a);
	store_four(velocity, ids_b, b);
}

/* Gives back speed after impacts, and then remembers the impulses for the next step. */
static void bounce_and_remember(group_t *g, vec_float4 *buffer)
{
	const vec_float4 zero = spu_splats(0.0f);
	const vec_uint4 ids_a = first_bodies(g), ids_b = second_bodies(g);
	vec_float4 n0, n1, t0, t1;
	four_t a, b;
	uint32_t j;

	load_four(velocity, ids_a, &a);
	load_four(velocity, ids_b, &b);
	for (j = 0; j < 2; j++) {
		points_t *const p = &g->points[j];
		const vec_uint4 hit = spu_and(spu_and(spu_cmpgt(g->bounce, zero), spu_cmpgt(p->largest_impulse, zero)),
			spu_cmpgt(spu_splats(-BOUNCE_THRESHOLD), p->approach_speed));
		const vec_float4 speed = speed_along(p, &a, &b, g->nx, g->ny);
		vec_float4 total = higher(zero, spu_nmsub(p->normal_mass,
			spu_madd(g->bounce, p->approach_speed, speed), p->normal_impulse)), impulse;
		total = spu_sel(p->normal_impulse, total, hit);
		impulse = spu_sub(total, p->normal_impulse);
		p->normal_impulse = total;
		push_apart(g, p, &a, &b, spu_mul(impulse, g->nx), spu_mul(impulse, g->ny));
	}
	store_four(velocity, ids_a, a);
	store_four(velocity, ids_b, b);

	n0 = g->points[0].normal_impulse;
	n1 = g->points[1].normal_impulse;
	t0 = g->points[0].tangent_impulse;
	t1 = g->points[1].tangent_impulse;
	transpose(&n0, &n1, &t0, &t1);
	buffer[0] = n0;
	buffer[1] = n1;
	buffer[2] = t0;
	buffer[3] = t1;
	for (j = 0; j < 4; j++) {
		const uint32_t slot = ((const uint32_t *)&g->slot)[j];
		if (slot != 0xffffffff) put(&buffer[j], R.new_memory + slot * sizeof(rigid_memory_t) + 16, 16);
	}
}

enum { WARM_START, PUSH, RELAX, FINISH };

static inline __attribute__((always_inline)) void pass_over(group_t *g, uint32_t n, const solve_t *s, int what)
{
	static vec_float4 buffer[GROUP_BLOCK][4];
	uint32_t i;

	for (i = 0; i < n; i++) {
		if (what == WARM_START) warm_start(&g[i]);
		else if (what == PUSH) solve(&g[i], s, 1);
		else if (what == RELAX) solve(&g[i], s, 0);
		else {
			if (i % GROUP_BLOCK == 0) wait_for_dma(); /* the buffer may still be on its way */
			bounce_and_remember(&g[i], buffer[i % GROUP_BLOCK]);
		}
	}
}

/* Goes through all groups in order. While one block is worked on, the next one comes in. */
static inline __attribute__((always_inline)) void pass(const solve_t *s, int what)
{
	const uint32_t block_count = (group_count + GROUP_BLOCK - 1) / GROUP_BLOCK;
	uint32_t i;

	if (block_count <= 2) { /* they are all here, and stay here */
		pass_over(blocks, group_count, s, what);
		return;
	}
#define BLOCK_SIZE(i) (((i) + 1 < block_count ? GROUP_BLOCK : group_count - (i) * GROUP_BLOCK))
#define FETCH(i) start_get(&blocks[(i) % 2 * GROUP_BLOCK], R.groups + (i) * GROUP_BLOCK * sizeof(group_t), \
		BLOCK_SIZE(i) * sizeof(group_t), TAG + 1 + (i) % 2)
	FETCH(0);
	for (i = 0; i < block_count; i++) {
		group_t *const g = &blocks[i % 2 * GROUP_BLOCK];
		/* Waits its turn behind the block that is leaving the same place. */
		if (i + 1 < block_count) FETCH(i + 1);
		wait_for(TAG + 1 + i % 2);
		pass_over(g, BLOCK_SIZE(i), s, what);
		if (what == PUSH || what == RELAX)
			start_put(g, R.groups + i * GROUP_BLOCK * sizeof(group_t), BLOCK_SIZE(i) * sizeof(group_t), TAG + 1 + i % 2);
	}
	wait_for(TAG + 1);
	wait_for(TAG + 2);
}

static softness_t softness(float hertz, float damping, float h)
{
	const float omega = 2 * PI * hertz;
	const float a1 = 2 * damping + h * omega, a2 = h * omega * a1, a3 = 1 / (1 + a2);
	const softness_t s = { spu_splats(omega / a1), spu_splats(a2 * a3), spu_splats(a3) };
	return s;
}

/* The spring between the pointer and the body it holds */
static void solve_pointer(float h, float inertia, v2 *held_impulse)
{
	const softness_t spring = softness(5, 0.7f, h);
	const uint32_t i = R.held;
	const float mass = spu_extract(velocity[i], 3);
	float xx, xy, yy, determinant, longest, length;
	vec_float4 sine, cosine;
	v2 v, arm, wanted, solved, impulse, before = *held_impulse;
	float spin = spu_extract(velocity[i], 2), s, c;

	sine_cosine(spu_splats(spu_extract(pose[i], 2) + spu_extract(pose[i], 3)), &sine, &cosine);
	s = spu_extract(sine, 0);
	c = spu_extract(cosine, 0);
	arm = vec(c * R.held_x - s * R.held_y, s * R.held_x + c * R.held_y);

	/* Start from the last substep's answer. */
	v = add(vec(spu_extract(velocity[i], 0), spu_extract(velocity[i], 1)), scale(before, mass));
	spin += inertia * cross(arm, before);

	wanted = vec(
		v.x - spin * arm.y + spu_extract(spring.bias_rate, 0) * (spu_extract(pose[i], 0) + spu_extract(moved[i], 0) + arm.x - R.pointer_x),
		v.y + spin * arm.x + spu_extract(spring.bias_rate, 0) * (spu_extract(pose[i], 1) + spu_extract(moved[i], 1) + arm.y - R.pointer_y));
	/* Solve the 2x2 system for the impulse that gives the held point the wanted velocity. */
	xx = mass + inertia * arm.y * arm.y;
	xy = -inertia * arm.x * arm.y;
	yy = mass + inertia * arm.x * arm.x;
	determinant = xx * yy - xy * xy;
	solved = vec((yy * wanted.x - xy * wanted.y) / determinant, (xx * wanted.y - xy * wanted.x) / determinant);
	impulse = sub(scale(before, 1 - spu_extract(spring.impulse_scale, 0)), scale(solved, spu_extract(spring.mass_scale, 0)));
	longest = 2000 / mass * h; /* strong enough to throw things, too weak to wreck a pile */
	length = root(dot(impulse, impulse));
	if (length > longest) impulse = scale(impulse, longest / length);
	*held_impulse = impulse;
	impulse = sub(impulse, before);
	v = add(v, scale(impulse, mass));
	spin += inertia * cross(arm, impulse);
	{
		const vec_float4 result = { v.x, v.y, spin, mass };
		velocity[i] = result;
	}
}

static void fall(float h, uint32_t vectors)
{
	const vec_float4 zero = spu_splats(0.0f);
	const vec_float4 pull = { 0, h * R.gravity, 0, 0 };
	uint32_t i;
	for (i = 0; i < vectors * 4; i++) {
		const vec_float4 v = velocity[i];
		const vec_uint4 moves = spu_cmpgt(spu_splats(spu_extract(v, 3)), zero);
		velocity[i] = spu_add(v, spu_and(pull, (vec_float4)moves));
	}
}

static void move(float h, uint32_t vectors)
{
	const vec_float4 step = spu_splats(h);
	const vec_float4 damping = spu_splats(1 / (1 + h * 0.05f)); /* or circles would roll for ever */
	const vec_float4 fastest = spu_splats(MAX_SPEED);
	uint32_t i;

	for (i = 0; i < vectors * 4; i += 4) {
		vec_float4 vx = velocity[i], vy = velocity[i + 1], spin = velocity[i + 2], mass = velocity[i + 3];
		vec_float4 dx = moved[i], dy = moved[i + 1], sine = moved[i + 2], cosine = moved[i + 3];
		vec_float4 x = pose[i], y = pose[i + 1], angle = pose[i + 2], turn = pose[i + 3];
		vec_float4 speed2, slower;
		vec_uint4 fast;

		transpose(&vx, &vy, &spin, &mass);
		transpose(&dx, &dy, &sine, &cosine);
		transpose(&x, &y, &angle, &turn);
		speed2 = spu_madd(vx, vx, spu_mul(vy, vy));
		fast = spu_cmpgt(speed2, spu_mul(fastest, fastest));
		slower = spu_sel(spu_splats(1.0f), spu_mul(fastest, inverse_root(higher(speed2, spu_splats(1.0f)))), fast);
		vx = spu_mul(vx, slower);
		vy = spu_mul(vy, slower);
		spin = spu_mul(spin, damping);
		dx = spu_madd(step, vx, dx);
		dy = spu_madd(step, vy, dy);
		turn = spu_madd(step, spin, turn);
		sine_cosine(turn, &sine, &cosine);

		transpose(&vx, &vy, &spin, &mass);
		transpose(&dx, &dy, &sine, &cosine);
		transpose(&x, &y, &angle, &turn);
		velocity[i] = vx;
		velocity[i + 1] = vy;
		velocity[i + 2] = spin;
		velocity[i + 3] = mass;
		moved[i] = dx;
		moved[i + 1] = dy;
		moved[i + 2] = sine;
		moved[i + 3] = cosine;
		pose[i + 0] = x;
		pose[i + 1] = y;
		pose[i + 2] = angle;
		pose[i + 3] = turn;
	}
}

static void solve_step(void)
{
	static rigid_result_t answer __attribute__((aligned(16)));
	const uint32_t n = R.count, vectors = (n + 3) / 4;
	const float h = R.dt / R.substeps, hertz = least(30, 0.25f / h);
	const vec_float4 unmoved = { 0, 0, 0, 1 }, nothing = spu_splats(0.0f);
	const vec_uint4 last = { 0, 0, 0, 0xffffffff };
	v2 held_impulse = vec(R.held_impulse_x, R.held_impulse_y);
	float held_inertia = 0;
	solve_t s;
	uint32_t i, k;

	s.per_h = spu_splats(1 / h);
	s.soft = softness(hertz, 10, h);
	s.against_fixed = softness(2 * hertz, 10, h); /* the ground should give less than a box */

	make_groups(); /* before the bodies come, though they would not be in its way */
	get(velocity, R.motions, n * 16);
	get(pose, R.poses, n * 16);
	get(moved, R.shapes, n * 16); /* only for the inverse masses */
	wait_for_dma();
	if (R.held != RIGID_NOBODY) held_inertia = spu_extract(moved[R.held], 3);
	for (i = 0; i < n; i++) {
		const vec_float4 mass = spu_splats(spu_extract(moved[i], 2));
		velocity[i] = spu_sel(velocity[i], mass, last);
		pose[i] = spu_sel(pose[i], nothing, last);
		moved[i] = unmoved;
	}
	for (; i < vectors * 4; i++) {
		velocity[i] = pose[i] = nothing;
		moved[i] = unmoved;
	}
	velocity[RIGID_NOBODY] = pose[RIGID_NOBODY] = nothing;
	moved[RIGID_NOBODY] = unmoved;

	for (k = 0; k < R.substeps; k++) {
		fall(h, vectors);
		if (R.held != RIGID_NOBODY) solve_pointer(h, held_inertia, &held_impulse);
		pass(&s, WARM_START);
		pass(&s, PUSH);
		move(h, vectors);
		pass(&s, RELAX);
	}
	pass(&s, FINISH);

	for (i = 0; i < n; i++) {
		const vec_float4 p = pose[i], d = moved[i];
		const vec_float4 end = { spu_extract(p, 0) + spu_extract(d, 0), spu_extract(p, 1) + spu_extract(d, 1),
			spu_extract(p, 2) + spu_extract(p, 3), 0 };
		pose[i] = end;
	}
	put(velocity, R.motions, n * 16);
	put(pose, R.poses, n * 16);
	answer.x = held_impulse.x;
	answer.y = held_impulse.y;
	answer.groups = group_count;
	put(&answer, R.result, sizeof(answer));
	wait_for_dma();
}

void rigid_command(uint32_t command)
{
	if (command == COMMAND_RIGID_COLLIDE) find_contacts();
	else solve_step();
}
