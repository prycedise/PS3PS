/* The PPU side of the bodies among the liquid: works out what stays the same during a run, and
 * tells the SPUs what to do next. The stand-in's LiquidSolver.Bodies.cs is the same in C#. */

#include <math.h>
#include <string.h>

#include "app.h"
#include "bodies.h"

static body_group_t groups[MAX_GROUPS] CACHE_ALIGNED;
static volatile body_knot_t knots[MAX_KNOTS] CACHE_ALIGNED;
static body_pose_t poses[MAX_GROUPS] CACHE_ALIGNED;
static body_share_t shares[256] CACHE_ALIGNED;

/* By place */
static volatile body_state_t state[MAX_BODY_PLACES] CACHE_ALIGNED;
static body_info_t info[MAX_BODY_PLACES] CACHE_ALIGNED;
static body_pair_t rest[MAX_BODY_PLACES] CACHE_ALIGNED;
static body_pair_t contact[MAX_BODY_PLACES] CACHE_ALIGNED;
static body_state_t motion[MAX_BODY_PLACES] CACHE_ALIGNED;
static volatile u16 where[MAX_BODY_PLACES] CACHE_ALIGNED;
static u8 touching[MAX_BODY_PLACES] CACHE_ALIGNED;
static u16 candidates[MAX_BODY_PLACES][MAX_CANDIDATES] CACHE_ALIGNED;
static u16 links[MAX_BODY_PLACES][MAX_LINKS] CACHE_ALIGNED;

static u32 place_of[MAX_BODY_PLACES] CACHE_ALIGNED; /* by index in the scene, from the first body on */
u8 body_tags[MAX_PARTICLES] CACHE_ALIGNED;

static liquid_settings settings;
static u32 group_count, rope_count, knot_count, liquid_count, body_particles;
static float pointer_x, pointer_y;
static int pointer_down, was_down;
static u32 grabbed; /* place, or NOWHERE */

u32 bodies_places(u32 count, const liquid_group *g)
{
	u32 i, places = 0;
	for (i = 0; i < count && places <= MAX_BODY_PLACES; i++) places += (g[i].count + BODY_ALIGN - 1) / BODY_ALIGN * BODY_ALIGN;
	return (places + CHUNK - 1) / CHUNK * CHUNK;
}

static int is_inside(const liquid_body *b, float x, float y)
{
	const float dx = x - b->x, dy = y - b->y, s = sinf(b->angle), c = cosf(b->angle);
	if (b->half_height == 0) return dx * dx + dy * dy < b->half_width * b->half_width;
	return fabsf(c * dx + s * dy) < b->half_width && fabsf(c * dy - s * dx) < b->half_height;
}

/* How far inside the body each particle is that is not on the edge. */
static void measure_depth(const body_group_t *g, u32 edge)
{
	const body_pair_t *const r = &rest[g->first];
	u32 i, k;

	for (i = edge; i < g->count; i++) {
		float nearest = 1e30f;
		for (k = 0; k < edge; k++) {
			/* The nearest point of the line between two particles of the edge */
			const body_pair_t *const a = &r[k], *const b = &r[k + 1 == edge ? 0 : k + 1];
			const float ex = b->x - a->x, ey = b->y - a->y, px = r[i].x - a->x, py = r[i].y - a->y;
			float t = (px * ex + py * ey) / fmaxf(ex * ex + ey * ey, 1e-12f), dx, dy, d;
			t = t < 0 ? 0 : t > 1 ? 1 : t;
			dx = t * ex - px;
			dy = t * ey - py;
			d = sqrtf(dx * dx + dy * dy);
			if (d >= nearest || d < 1e-6f) continue;
			nearest = d;
			info[g->first + i].depth = d;
			info[g->first + i].out_x = dx / d;
			info[g->first + i].out_y = dy / d;
		}
	}
}

static void find_links(const body_group_t *g)
{
	const float most = 1.6f * settings.spacing;
	u32 i, k;

	for (i = 0; i < g->count; i++) {
		u32 n = 0;
		for (k = 0; k < g->count && n < MAX_LINKS; k++) {
			const float dx = rest[g->first + i].x - rest[g->first + k].x, dy = rest[g->first + i].y - rest[g->first + k].y;
			if (k != i && dx * dx + dy * dy < most * most) links[g->first + i][n++] = k;
		}
	}
}

/* Ties the ends of a rope to the bodies that they start in. */
static void tie(u32 rope)
{
	const body_group_t *const g = &groups[rope];
	u32 e, k, i;

	for (e = 0; e < (g->count > 1 ? 2u : 1u); e++) {
		const u32 end = e ? g->first + g->count - 1 : g->first;
		float nearest = 1.01f * settings.spacing * settings.spacing;
		volatile body_knot_t *const knot = &knots[knot_count];
		int found = 0;

		if (info[end].group & PINNED) continue;
		for (k = 0; k < group_count; k++) {
			if (groups[k].material == MATERIAL_ROPE) continue;
			for (i = groups[k].first; i < (u32)groups[k].first + groups[k].count; i++) {
				const float dx = state[end].x - state[i].x, dy = state[end].y - state[i].y;
				if (dx * dx + dy * dy >= nearest) continue;
				nearest = dx * dx + dy * dy;
				found = 1;
				knot->end = end;
				knot->particle = i;
				knot->rope = rope;
				knot->shape = k;
				knot->u = dx;
				knot->v = dy;
				knot->inverse_total = groups[k].inverse_total;
			}
		}
		knot_count += found;
	}
}

void bodies_load(const liquid_settings *s, u32 fixed_count, const liquid_body *fixed,
	u32 count, const liquid_group *source, u32 liquid, const float *particles)
{
	const u32 places = bodies_places(count, source);
	u32 i, k, w, next = 0, group = 0, done = 0;

	settings = *s;
	group_count = count;
	liquid_count = liquid;
	rope_count = knot_count = body_particles = 0;
	pointer_down = was_down = 0;
	grabbed = NOWHERE;
	for (w = 0; w < settings.workers; w++) spu_jobs[w].liquid.places = places;
	if (count == 0) return;

	memset(info, 0, sizeof(info));
	memset(rest, 0, sizeof(rest));
	memset(contact, 0, sizeof(contact));
	memset(motion, 0, sizeof(motion));
	memset(links, 0xff, sizeof(links));
	memset(shares, 0, sizeof(shares));
	memset((void *)knots, 0, sizeof(knots));
	memset((void *)state, 0, sizeof(state));
	memset((void *)where, 0xff, sizeof(where));
	shares[0].volume = shares[0].weight = 1;
	shares[TAG_PINNED].volume = 1;

	for (k = 0; k < count; k++) {
		const liquid_group *const from = &source[k];
		const float *const p = &particles[from->first * 4];
		body_group_t *const g = &groups[k];
		double middle_x = 0, middle_y = 0, squares = 0;

		g->first = next;
		g->count = from->count;
		g->material = from->material;
		g->inverse_mass = 1 / from->mass;
		g->inverse_total = 1 / (from->mass * from->count);
		g->root_friction = sqrtf(from->friction);
		g->reserved = 0;
		shares[k + 1].volume = from->volume;
		shares[k + 1].weight = g->inverse_mass;
		if (from->material == MATERIAL_ROPE) {
			const float *const last = &p[(from->count - 1) * 4];
			const float dx = last[0] - p[0], dy = last[1] - p[1];
			g->part = sqrtf(dx * dx + dy * dy) / (from->count > 1 ? from->count - 1 : 1);
			rope_count++;
		} else {
			g->part = 1 - powf(1 - from->stiffness, 1.0f / LIQUID_PASSES);
		}

		for (i = 0; i < from->count; i++) {
			middle_x += p[i * 4];
			middle_y += p[i * 4 + 1];
		}
		middle_x /= from->count;
		middle_y /= from->count;
		for (i = 0; i < from->count; i++) {
			const u32 place = next + i;
			const float x = p[i * 4], y = p[i * 4 + 1];
			u32 pinned = 0;
			rest[place].x = x - middle_x;
			rest[place].y = y - middle_y;
			squares += rest[place].x * rest[place].x + rest[place].y * rest[place].y;
			state[place].x = state[place].from_x = x;
			state[place].y = state[place].from_y = y;
			for (w = 0; from->material == MATERIAL_ROPE && w < fixed_count; w++) pinned |= is_inside(&fixed[w], x, y);
			info[place].group = k | (pinned ? PINNED : 0);
			where[place] = from->first + i;
			place_of[body_particles++] = place | (pinned ? TAG_PINNED : k + 1) << 16;
		}
		g->reach = squares / from->count + settings.spacing * settings.spacing / 8; /* the particles are not points */
		if (from->material != MATERIAL_ROPE) measure_depth(g, from->edge);
		if (from->material == MATERIAL_SOFT) find_links(g);
		next += (from->count + BODY_ALIGN - 1) / BODY_ALIGN * BODY_ALIGN;
	}
	for (k = 0; k < count; k++) if (groups[k].material == MATERIAL_ROPE) tie(k);

	for (w = 0; w < settings.workers; w++) {
		liquid_job_t *const job = &spu_jobs[w].liquid;
		job->liquid = liquid;
		job->group_count = count;
		job->knot_count = knot_count;
		/* Whole bodies, so that everyone gets about as many particles. */
		job->group_from = group;
		while (group < count && (w == settings.workers - 1 ||
		       (done + source[group].count / 2) * settings.workers < body_particles * (w + 1)))
			done += source[group++].count;
		job->group_to = group;
		job->place_from = slice_start(places, w, settings.workers);
		job->place_to = slice_start(places, w + 1, settings.workers);
		job->groups = ADDRESS(groups);
		job->knots = ADDRESS(knots);
		job->poses = ADDRESS(poses);
		job->shares = ADDRESS(shares);
		job->state = ADDRESS(state);
		job->info = ADDRESS(info);
		job->rest = ADDRESS(rest);
		job->contact = ADDRESS(contact);
		job->motion = ADDRESS(motion);
		job->where = ADDRESS(where);
		job->touching = ADDRESS(touching);
		job->candidates = ADDRESS(candidates);
		job->links = ADDRESS(links);
		job->tags = ADDRESS(body_tags);
		job->place_of = ADDRESS(place_of);
	}
}

/* ---- The mouse ---- */

void bodies_pointer(int down, float x, float y)
{
	pointer_down = down;
	pointer_x = x;
	pointer_y = y;
}

/* Holds on to the body that was under the pointer when the button went down. */
int bodies_grab(float *vx, float *vy)
{
	const float h = settings.dt / settings.substeps, grip = 15 * h < 1 ? 15 * h : 1;
	const body_group_t *g;
	float jx, jy, base_x, base_y, cx = 0, cy = 0, rx, ry, size, arm, give, spin;
	u32 i, k, end;

	if (pointer_down && !was_down) {
		float nearest = 1.5f * settings.spacing * (1.5f * settings.spacing);
		for (k = 0; k < group_count; k++) {
			for (i = groups[k].first; i < (u32)groups[k].first + groups[k].count; i++) {
				const float x = state[i].x - pointer_x, y = state[i].y - pointer_y;
				if ((info[i].group & PINNED) || x * x + y * y >= nearest) continue;
				nearest = x * x + y * y;
				grabbed = i;
			}
		}
	}
	was_down = pointer_down;
	if (!pointer_down) grabbed = NOWHERE;
	if (grabbed == NOWHERE) return 0;

	g = &groups[info[grabbed].group];
	end = g->first + g->count;
	jx = ((pointer_x - state[grabbed].x) * 10 - vx[where[grabbed]]) * grip;
	jy = ((pointer_y - state[grabbed].y) * 10 - vy[where[grabbed]]) * grip;
	if (g->material == MATERIAL_ROPE) {
		const u32 first = grabbed > g->first ? grabbed - 1 : grabbed, last = grabbed + 1 < end ? grabbed + 1 : grabbed;
		for (i = first; i <= last; i++) {
			vx[where[i]] += jx;
			vy[where[i]] += jy;
		}
		return 1;
	}

	/* An impulse at the grabbed point, which turns the body as well. */
	base_x = state[g->first].x;
	base_y = state[g->first].y;
	for (i = g->first; i < end; i++) {
		cx += state[i].x - base_x;
		cy += state[i].y - base_y;
	}
	cx = base_x + cx / g->count;
	cy = base_y + cy / g->count;
	rx = state[grabbed].x - cx;
	ry = state[grabbed].y - cy;
	size = sqrtf(jx * jx + jy * jy);
	if (size < 1e-9f) return 1;
	arm = (rx * jy - ry * jx) / size;
	give = 1 / (1 + arm * arm / g->reach);
	spin = arm * size * give / g->reach;
	for (i = g->first; i < end; i++) {
		vx[where[i]] += jx * give - spin * (state[i].y - cy);
		vy[where[i]] += jy * give + spin * (state[i].x - cx);
	}
	return 1;
}

/* ---- Substeps ---- */

int bodies_predict(void)
{
	return spus_run(COMMAND_BODIES_PREDICT, settings.workers);
}

int bodies_find_near(void)
{
	return spus_run(COMMAND_BODIES_LABEL, 1) && spus_run(COMMAND_BODIES_NEAR, settings.workers);
}

int bodies_touch(void)
{
	return spus_run(COMMAND_BODIES_TOUCH, settings.workers) && spus_run(COMMAND_BODIES_CONTACT, settings.workers);
}

static int hold(u32 stages)
{
	u32 i;
	for (i = 0; i < settings.workers; i++) spu_jobs[i].liquid.stages = stages;
	return spus_run(COMMAND_BODIES_HOLD, settings.workers);
}

int bodies_hold(int last)
{
	const u32 final = STAGE_SHAPES | (last ? STAGE_LAST : 0);
	if (rope_count == 0) return hold(STAGE_APPLY | final);
	/* Ropes and the bodies they are tied to may be on different SPUs. */
	return hold(STAGE_APPLY) && hold(STAGE_ROPES) && hold(final);
}

void bodies_place(u32 liquid, const float *from, s32 held)
{
	u32 i;

	liquid_count = liquid;
	for (i = 0; i < settings.workers; i++) spu_jobs[i].liquid.liquid = liquid;
	for (i = 0; i < body_particles; i++) {
		const u32 place = place_of[i] & 0xffff;
		state[place].x = state[place].from_x = from[i * 4];
		state[place].y = state[place].from_y = from[i * 4 + 1];
		where[place] = liquid + i;
	}
	grabbed = held < 0 ? NOWHERE : place_of[held] & 0xffff;
	was_down = pointer_down;
}

void bodies_positions(float *positions)
{
	u32 i;
	for (i = 0; i < body_particles; i++) {
		const u32 place = place_of[i] & 0xffff;
		positions[(liquid_count + i) * 2] = state[place].x;
		positions[(liquid_count + i) * 2 + 1] = state[place].y;
	}
}