/* The PPU side of the rigid bodies: sets things up and tells the SPUs what to do next. All of
 * them look for contacts; then one of them solves these, as every contact depends on others. */

#include <math.h>
#include <string.h>

#include <ppu-asm.h>

#include "app.h"
#include "rigid.h"

static rigid_pose_t poses[RIGID_MAX_BODIES + 4] CACHE_ALIGNED;
static rigid_motion_t motions[RIGID_MAX_BODIES + 4] CACHE_ALIGNED;
static rigid_shape_t shapes[RIGID_MAX_BODIES + 4] CACHE_ALIGNED;
static rigid_surface_t surfaces[RIGID_MAX_BODIES + 4] CACHE_ALIGNED;

static rigid_contact_t contacts[RIGID_MAX_CONTACTS] CACHE_ALIGNED;
static rigid_contact_t groups[RIGID_MAX_GROUPS][4] CACHE_ALIGNED;
static rigid_memory_t memory[2][RIGID_MAX_CONTACTS] CACHE_ALIGNED;
static volatile rigid_count_t counts[MAX_WORKERS] CACHE_ALIGNED;
static volatile rigid_result_t result CACHE_ALIGNED;

static rigid_settings settings;
static u32 count, step, newest;     /* newest: the memory that the last step wrote */
static int pointer_down;
static u32 held;
static float inverse[RIGID_MAX_BODIES][2];  /* mass and inertia, also of what is held still for a step */

void rigid_replace(u32 i, const rigid_body *b)
{
	memset(&motions[i], 0, sizeof(motions[i]));
	poses[i].x = b->x;
	poses[i].y = b->y;
	poses[i].angle = b->angle;
	shapes[i].half_width = b->half_width;
	shapes[i].half_height = b->half_height;
	surfaces[i].friction = b->friction;
	surfaces[i].bounce = b->bounce;
	inverse[i][0] = inverse[i][1] = 0;
	if (b->density != 0) {
		motions[i].vx = b->vx;
		motions[i].vy = b->vy;
		motions[i].spin = b->spin;
		if (b->half_height == 0) {
			const float mass = b->density * 3.14159265f * b->half_width * b->half_width;
			inverse[i][0] = 1 / mass;
			inverse[i][1] = 2 / (mass * b->half_width * b->half_width);
		} else {
			const float mass = b->density * 4 * b->half_width * b->half_height;
			inverse[i][0] = 1 / mass;
			inverse[i][1] = 3 / (mass * (b->half_width * b->half_width + b->half_height * b->half_height));
		}
	}
	shapes[i].inverse_mass = inverse[i][0];
	shapes[i].inverse_inertia = inverse[i][1];
}

void rigid_load(const rigid_settings *s, u32 n, const rigid_body *bodies)
{
	u32 i, from;
	float work, done;

	settings = *s;
	count = n;
	step = newest = 0;
	pointer_down = 0;
	held = RIGID_NOBODY;
	memset(poses, 0, sizeof(poses));
	memset(motions, 0, sizeof(motions));
	memset(shapes, 0, sizeof(shapes));

	for (i = 0; i < n; i++) rigid_replace(i, &bodies[i]);

	/* Each body is compared with all later ones, so the first take a little longer. Most of the
	 * time goes into the pairs that are close, though, and those are spread evenly. The slices
	 * must not change during a run: each SPU remembers the contacts of its own. */
	work = 4.5f * n * n;
	done = 0;
	for (i = 0, from = 0; i < settings.workers; i++) {
		rigid_job_t *job = &spu_jobs[i].rigid;
		u32 to = from;
		while (to < n && (i == settings.workers - 1 || done < work * (i + 1) / settings.workers)) done += 5.0f * n - to++;

		memset(job, 0, sizeof(*job));
		job->count = n;
		job->worker = i;
		job->workers = settings.workers;
		job->from = from;
		job->to = to;
		job->capacity = RIGID_MAX_CONTACTS / settings.workers;
		job->poses = ADDRESS(poses);
		job->motions = ADDRESS(motions);
		job->shapes = ADDRESS(shapes);
		job->surfaces = ADDRESS(surfaces);
		job->contacts = ADDRESS(contacts);
		job->counts = ADDRESS(counts);
		job->groups = ADDRESS(groups);
		job->result = ADDRESS(&result);
		job->dt = s->dt;
		job->gravity = s->gravity;
		job->substeps = s->substeps;
		job->held = RIGID_NOBODY;
		from = to;
	}
}

void rigid_pointer(int down, float x, float y)
{
	rigid_job_t *job = &spu_jobs[0].rigid; /* the one that solves */
	u32 i;

	if (!down) {
		held = RIGID_NOBODY;
	} else if (!pointer_down) {
		for (i = 0; i < count; i++) {
			const float dx = x - poses[i].x, dy = y - poses[i].y;
			const float c = cosf(poses[i].angle), s = sinf(poses[i].angle);
			const float u = c * dx + s * dy, v = c * dy - s * dx;
			const rigid_shape_t *shape = &shapes[i];
			if (shape->inverse_mass == 0) continue;
			if (shape->half_height == 0 ? dx * dx + dy * dy > shape->half_width * shape->half_width
			    : fabsf(u) > shape->half_width || fabsf(v) > shape->half_height)
				continue;
			held = i;
			job->held_x = u;
			job->held_y = v;
			job->held_impulse_x = job->held_impulse_y = 0;
			break;
		}
	}
	pointer_down = down;
	job->held = held;
	job->pointer_x = x;
	job->pointer_y = y;
}

static int advance(u64 *colliding)
{
	const u64 collide_start = __gettime();
	u32 i;

	for (i = 0; i < settings.workers; i++) {
		spu_jobs[i].rigid.old_memory = ADDRESS(memory[newest]);
		spu_jobs[i].rigid.new_memory = ADDRESS(memory[newest ^ 1]);
	}
	if (!spus_run(COMMAND_RIGID_COLLIDE, settings.workers)) return 0;
	*colliding += __gettime() - collide_start;
	if (!spus_run(COMMAND_RIGID_SOLVE, 1)) return 0;

	for (i = 0; i < settings.workers; i++) spu_jobs[i].rigid.old_count = counts[i].contacts;
	spu_jobs[0].rigid.held_impulse_x = result.x;
	spu_jobs[0].rigid.held_impulse_y = result.y;
	newest ^= 1;
	return 1;
}

int rigid_node_step(u32 n, const float *state, rigid_hold *hold, const void **new_poses, const void **new_motions)
{
	rigid_job_t *const job = &spu_jobs[0].rigid; /* the one that solves */
	u64 colliding = 0;
	u32 i;

	memcpy(poses, state, n * sizeof(poses[0]));
	memcpy(motions, state + n * 4, n * sizeof(motions[0]));
	for (i = 0; i < n; i++) {
		const int still = motions[i].reserved != 0;
		if (still) memset(&motions[i], 0, sizeof(motions[i]));
		shapes[i].inverse_mass = still ? 0 : inverse[i][0];
		shapes[i].inverse_inertia = still ? 0 : inverse[i][1];
	}
	job->held = hold->body;
	job->held_x = hold->x;
	job->held_y = hold->y;
	job->held_impulse_x = hold->impulse_x;
	job->held_impulse_y = hold->impulse_y;
	job->pointer_x = hold->pointer_x;
	job->pointer_y = hold->pointer_y;
	if (!advance(&colliding)) return 0;
	hold->impulse_x = job->held_impulse_x;
	hold->impulse_y = job->held_impulse_y;
	*new_poses = poses;
	*new_motions = motions;
	return 1;
}

int rigid_frame_compute(solver_frame *frame, float *positions)
{
	const u64 start = __gettime();
	u64 colliding = 0;
	u32 i, s;

	spus_reset_times();
	for (s = 0; s < settings.steps_per_frame && !app_quitting; s++)
		if (!advance(&colliding)) return 0;
	spus_report(frame, __gettime() - start, colliding);
	step += settings.steps_per_frame;
	frame->step = step;

	for (i = 0; i < count; i++) {
		positions[i * 4] = poses[i].x;
		positions[i * 4 + 1] = poses[i].y;
		positions[i * 4 + 2] = poses[i].angle;
		positions[i * 4 + 3] = 0;
	}
	return 1;
}
