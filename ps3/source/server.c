/* The network side: docs/PROTOCOL.md, one client at a time. The PS3 is big-endian like the
 * protocol, so messages are read and written as plain structs. */

#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <arpa/inet.h>
#include <net/net.h>
#include <net/poll.h>
#include <netinet/in.h>
#include <ppu-asm.h>
#include <sys/socket.h>
#include <sys/systime.h>
#include <sys/thread.h>

#include "app.h"
#include "bodies.h"
#include "gravity.h"
#include "liquid.h"
#include "rigid.h"
#include "server.h"

#define MAGIC           0x50533350 /* "PS3P" */
#define VERSION         1
#define MAX_PAYLOAD     (sizeof(scene_t) + (MAX_GRAVITY_PARTICLES + CHUNK) * 24) /* a LOAD, the longest, or a little too long */
#define NO_DELAY        1          /* TCP_NODELAY, which PSL1GHT does not define */
#define POLL_MS         100        /* how often a wait looks at app_quitting */

enum { HELLO = 1, WELCOME, LOAD, RUN, PAUSE, FRAME, ERROR, LOAD_WORLD, POINTER,
	NODE_LOAD, ACCELERATE, ACCELERATIONS, NODE_LIMITS, NODE_WORLD, NODE_STEP, NODE_STATE };
/* Bits of welcome_t.kinds; RIGID and LIQUID also world_t.kind */
enum { GRAVITY_NODE = 0, RIGID = 1, LIQUID = 2, GROUPS = 3, WORLD_NODE = 4, MORE_GRAVITY = 5 };

typedef struct {
	u32 magic;
	u16 version, type;
	u32 run, length;
} header_t;

typedef struct {
	u32 max_particles, workers;
	u16 max_node_chunks, kinds; /* the former in units of CHUNK particles */
	u16 max_obstacles, max_bodies; /* fixed ones among liquid; rigid ones */
	char name[32];
} welcome_t;

typedef struct {
	u32 count;
	float gravity, softening, dt;
	u32 steps_per_frame, target_fps, workers, reserved;
} scene_t;

typedef struct {
	u32 kind, body_count, particle_count;
	float gravity, dt;
	u32 steps_per_frame, target_fps, workers, substeps;
	float spacing, viscosity;
	u32 group_count;
	u32 reserved[4];
} world_t;

typedef rigid_body body_t;

typedef struct {
	u32 down;
	float x, y;
	u32 reserved;
} pointer_t;

typedef struct {
	u32 count;
	float gravity, softening;
	u32 reserved;
} node_load_t;

typedef struct {
	u32 from, to, sequence;
	u32 compute_us; /* only in the answer */
} accelerate_t;

typedef struct {
	u32 particles, obstacles, bodies, groups, group_size, group_places, ropes, reserved;
} node_limits_t;

typedef struct {
	u32 sequence, count;
	u32 liquid, liquid_wanted;
	u32 changes;
	s32 held;
	float held_x, held_y, impulse_x, impulse_y;
	u32 pointer_down;
	float pointer_x, pointer_y;
	u32 reserved[3];
} node_step_t;

typedef struct {
	u32 sequence, count, compute_us;
	float impulse_x, impulse_y;
	u32 reserved[3];
} node_state_t;

typedef struct {
	u32 step;
	float time;
	u32 count, workers;
	u32 compute_us, force_us, integrate_us, send_us;
	u32 worker_us[MAX_WORKERS];
	u32 stride, reserved;
} frame_t;

_Static_assert(sizeof(header_t) == 16 && sizeof(welcome_t) == 48, "layout");
_Static_assert(RIGID_MAX_BODIES * 4 <= MAX_GRAVITY_PARTICLES * 2, "out.positions is too small");
_Static_assert(sizeof(scene_t) == 32 && sizeof(frame_t) == 64, "layout");
_Static_assert(sizeof(world_t) == 64 && sizeof(body_t) == 48 && sizeof(pointer_t) == 16, "layout");
_Static_assert(sizeof(liquid_group) == 32, "layout");
_Static_assert(sizeof(node_limits_t) == 32 && sizeof(node_step_t) == 64 && sizeof(node_state_t) == 32, "layout");

static u8 payload[MAX_PAYLOAD] __attribute__((aligned(128)));
static struct {
	header_t header;
	frame_t frame;
	float positions[MAX_GRAVITY_PARTICLES * 2];
} out __attribute__((aligned(128)));

static int listener = -1, client = -1;

/* The current run */
static int loaded, running;
static u32 kind;    /* RIGID or LIQUID, or 0 for gravity */
static u32 node_count; /* particles of the cluster that we are part of, or 0 */
static u32 node_kind;  /* RIGID or LIQUID if we are part of a cluster that shares a world, or 0 */
static u32 node_items; /* bodies that there is room for, or particles of groups */
static int ready;   /* a frame is computed but not sent */
static u32 run_id, frames_left, item_count, worker_count;
static float time_step;
static u64 frame_period, next_frame; /* timebase ticks */

/* ---- Sockets. These return 0 when the connection is over or the app is quitting. ---- */

static int wait_for(int fd, short events)
{
	while (!app_quitting) {
		struct pollfd p = { fd, events, 0 };
		int n = poll(&p, 1, POLL_MS);
		if (n > 0) return 1; /* errors too: the next call on the socket reports them */
		if (n < 0 && errno != EINTR) return 0;
	}
	return 0;
}

static int would_block(void)
{
	return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
}

static int receive_all(int fd, void *buffer, u32 size)
{
	u8 *p = buffer;
	while (size > 0) {
		ssize_t n;
		if (!wait_for(fd, POLLIN)) return 0;
		n = recv(fd, p, size, MSG_DONTWAIT);
		if (n == 0) return 0;
		if (n < 0) {
			if (would_block()) continue;
			return 0;
		}
		p += n;
		size -= n;
	}
	return 1;
}

static int send_all(int fd, const void *buffer, u32 size)
{
	const u8 *p = buffer;
	while (size > 0) {
		ssize_t n = send(fd, p, size, MSG_DONTWAIT);
		if (n > 0) {
			p += n;
			size -= n;
		} else if (n < 0 && would_block()) {
			if (!wait_for(fd, POLLOUT)) return 0;
		} else {
			return 0;
		}
	}
	return 1;
}

static int send_message(int fd, u16 type, const void *data, u32 length)
{
	/* One buffer, so that small messages travel in one packet. */
	static u8 message[sizeof(header_t) + 256] __attribute__((aligned(16)));
	header_t header = { MAGIC, VERSION, type, 0, length };

	memcpy(message, &header, sizeof(header));
	memcpy(message + sizeof(header), data, length);
	return send_all(fd, message, sizeof(header) + length);
}

static int send_error(int fd, const char *format, ...)
{
	char text[200];
	va_list arguments;

	va_start(arguments, format);
	vsnprintf(text, sizeof(text), format, arguments);
	va_end(arguments);
	return send_message(fd, ERROR, text, strlen(text));
}

/* Lets what we sent arrive before the connection goes. */
static void hang_up(int fd)
{
	shutdown(fd, SHUT_WR);
	close(fd);
}

/* ---- Messages ---- */

static const char *scene_problem(const scene_t *s, const float *values)
{
	static char text[100];
	u32 i;

	if (s->count == 0) return "The scene has no particles.";
	if (s->count > MAX_GRAVITY_PARTICLES) {
		snprintf(text, sizeof(text), "The scene has %u particles; this solver accepts at most %u.",
			s->count, MAX_GRAVITY_PARTICLES);
		return text;
	}
	if (!isfinite(s->gravity)) return "Gravity must be a finite number.";
	if (!isfinite(s->softening) || s->softening < 1e-6f) return "Softening is too small.";
	if (!isfinite(s->dt) || s->dt <= 0) return "The time step must be greater than 0.";
	if (s->steps_per_frame < 1 || s->steps_per_frame > 1000) return "Steps per frame must be from 1 to 1000.";
	if (s->target_fps > 1000) return "Frames per second must be from 0 to 1000.";
	if (s->workers > MAX_WORKERS) return "Too many workers.";
	for (i = 0; i < s->count * 6; i++)
		if (!isfinite(values[i])) return "A particle has a value that is not a finite number.";
	return NULL;
}

/* Moving bodies among the liquid. They must cover the last particles, in order. */
static const char *groups_problem(const world_t *w, const liquid_group *groups)
{
	static char text[160];
	u32 i, next, ropes = 0;

	if (w->group_count == 0) return NULL;
	if (w->kind != LIQUID) return "A rigid body world cannot have particles.";
	if (w->group_count > MAX_GROUPS) {
		snprintf(text, sizeof(text), "There are %u moving bodies; this solver accepts at most %u among liquid.", w->group_count, MAX_GROUPS);
		return text;
	}
	next = groups[0].first;
	for (i = 0; i < w->group_count; i++) {
		const liquid_group *g = &groups[i];
		if (g->first != next || next > w->particle_count || g->count < 1 || g->count > w->particle_count - next ||
		    g->edge < 1 || g->edge > g->count)
			return "The groups do not match the particles.";
		next += g->count;
		if (g->material > MATERIAL_ROPE || !(g->mass >= 1e-6f && g->mass <= 1e6f) || !(g->volume >= 0 && g->volume <= 100) ||
		    !(g->stiffness >= 0 && g->stiffness <= 1) || !(g->friction >= 0 && g->friction <= 100))
			return "A group has an impossible value.";
		if (g->count > MAX_GROUP) {
			snprintf(text, sizeof(text), "A moving body is made of %u particles; this solver accepts at most %u. "
				"Make it smaller, or the particle spacing larger.", g->count, MAX_GROUP);
			return text;
		}
		ropes += g->material == MATERIAL_ROPE;
	}
	if (next != w->particle_count) return "The groups do not match the particles.";
	if (ropes > MAX_ROPES) {
		snprintf(text, sizeof(text), "There are %u ropes; this solver accepts at most %u.", ropes, MAX_ROPES);
		return text;
	}
	if (bodies_places(w->group_count, groups) > MAX_BODY_PLACES) {
		snprintf(text, sizeof(text), "The moving bodies are made of too many particles; this solver accepts about %u. "
			"Make them smaller, or the particle spacing larger.", MAX_BODY_PLACES);
		return text;
	}
	return NULL;
}

static const char *world_problem(const world_t *w, const body_t *bodies, const float *particles, int as_node)
{
	static char text[100];
	const u32 most = w->kind == RIGID ? RIGID_MAX_BODIES : MAX_OBSTACLES;
	u32 i;

	if (w->kind != LIQUID && w->kind != RIGID) return "This solver does not know this kind of world.";
	if (w->kind == LIQUID && w->particle_count == 0 && !as_node) return "There is nothing to move: add liquid or a body that is not fixed.";
	if (w->kind == RIGID && w->particle_count > 0) return "A rigid body world cannot have particles.";
	if (w->kind == RIGID && w->body_count == 0) return "There are no bodies.";
	if (w->body_count > most) {
		snprintf(text, sizeof(text), "There are %u bodies; this solver accepts at most %u.", w->body_count, most);
		return text;
	}
	if (w->particle_count > MAX_PARTICLES) {
		snprintf(text, sizeof(text), "There are %u particles; this solver accepts at most %u.",
			w->particle_count, MAX_PARTICLES);
		return text;
	}
	if (!isfinite(w->gravity)) return "Gravity must be a finite number.";
	if (!isfinite(w->dt) || w->dt <= 0) return "The time step must be greater than 0.";
	if (w->steps_per_frame < 1 || w->steps_per_frame > 1000) return "Steps per frame must be from 1 to 1000.";
	if (w->target_fps > 1000) return "Frames per second must be from 0 to 1000.";
	if (w->workers > MAX_WORKERS) return "Too many workers.";
	if (w->substeps < 1 || w->substeps > 50) return "Substeps must be from 1 to 50.";
	if (!(w->spacing >= 0.005f && w->spacing <= 1000)) return "The liquid's spacing is out of range.";
	if (!(w->viscosity >= 0 && w->viscosity <= 1)) return "Viscosity must be from 0 to 1.";
	for (i = 0; i < w->body_count; i++) {
		const body_t *b = &bodies[i];
		if (!isfinite(b->x + b->y + b->angle + b->vx + b->vy + b->spin)) return "A body has a value that is not a finite number.";
		if (!(b->half_width >= 0.005f && b->half_width <= 1e5f) ||
		    !(b->half_height == 0 || (b->half_height >= 0.005f && b->half_height <= 1e5f)))
			return "A body is too small or too large.";
		if (!(b->density >= 0 && b->density <= 1e6f) || !(b->friction >= 0 && b->friction <= 100) ||
		    !(b->bounce >= 0 && b->bounce <= 1))
			return "A body has an impossible density, friction or bounce.";
		if (w->kind == LIQUID && b->density != 0) return "Bodies in a liquid must be fixed in place.";
	}
	for (i = 0; i < w->particle_count * 4; i++)
		if (!isfinite(particles[i])) return "A particle has a value that is not a finite number.";
	return NULL;
}

static void begin_run(const header_t *header, u32 count, u32 workers, float dt, u32 target_fps)
{
	run_id = header->run;
	item_count = count;
	worker_count = workers;
	time_step = dt;
	frame_period = target_fps ? sysGetTimebaseFrequency() / target_fps : 0;
	out.frame.send_us = 0;
	loaded = 1;
	app_status.particles = count;
	app_status.workers = workers;
}

static void unload(void)
{
	running = loaded = ready = 0;
	node_count = node_kind = 0;
}

/* Both of these return 0 if the connection must be closed. */
static int load_scene(const header_t *header)
{
	const scene_t *scene = (const scene_t *)payload;
	const float *body = (const float *)(payload + sizeof(scene_t));
	const char *problem;
	gravity_settings settings;

	unload();
	app_status.state = "Connected";
	if (header->length < sizeof(scene_t) || scene->count > MAX_PAYLOAD / 24 ||
	    header->length != sizeof(scene_t) + scene->count * 24) {
		send_error(client, "Malformed LOAD message.");
		return 0;
	}
	problem = scene_problem(scene, body);
	if (problem) return send_error(client, "%s", problem);

	settings.gravity = scene->gravity;
	settings.softening = scene->softening;
	settings.dt = scene->dt;
	settings.steps_per_frame = scene->steps_per_frame;
	settings.workers = scene->workers ? scene->workers : MAX_WORKERS;
	if (!gravity_load(&settings, scene->count, body, body + scene->count * 4)) {
		send_error(client, "The SPUs stopped answering. Restart the PS3 app.");
		return 0;
	}

	kind = 0;
	begin_run(header, scene->count, settings.workers, scene->dt, scene->target_fps);
	return 1;
}

/* As a node, the world only has what comes with every step: see docs/PROTOCOL.md. */
static int load_world(const header_t *header, int as_node)
{
	static liquid_body fixed[MAX_OBSTACLES];
	const world_t *world = (const world_t *)payload;
	const body_t *bodies = (const body_t *)(payload + sizeof(world_t));
	const float *particles;
	const liquid_group *groups;
	const char *problem;
	liquid_settings settings;
	u32 i;

	unload();
	if (!as_node) app_status.state = "Connected";
	if (header->length < sizeof(world_t) || world->body_count > MAX_PAYLOAD / sizeof(body_t) ||
	    world->particle_count > MAX_PAYLOAD / 16 || world->group_count > MAX_PAYLOAD / sizeof(liquid_group) ||
	    header->length != sizeof(world_t) + world->body_count * sizeof(body_t) + world->particle_count * 16 +
	        world->group_count * sizeof(liquid_group)) {
		send_error(client, "Malformed %s message.", as_node ? "NODE_WORLD" : "LOAD_WORLD");
		return 0;
	}
	particles = (const float *)(bodies + world->body_count);
	groups = (const liquid_group *)(particles + world->particle_count * 4);
	problem = world_problem(world, bodies, particles, as_node);
	if (!problem) problem = groups_problem(world, groups);
	if (!problem && as_node && (world->group_count ? groups[0].first != 0 : world->particle_count != 0))
		problem = "A node gets the liquid with every step.";
	if (problem) return send_error(client, "%s", problem) && !as_node;
	if (as_node) {
		app_status.state = "Part of a cluster";
		node_items = world->kind == RIGID ? world->body_count : world->particle_count;
	}

	if (world->kind == RIGID) {
		const rigid_settings rigid = { world->gravity, world->dt, world->steps_per_frame, world->substeps,
			world->workers ? world->workers : MAX_WORKERS };
		rigid_load(&rigid, world->body_count, bodies);
		if (as_node) {
			node_kind = RIGID;
			return 1;
		}
		kind = RIGID;
		begin_run(header, world->body_count, rigid.workers, world->dt, world->target_fps);
		return 1;
	}

	settings.gravity = world->gravity;
	settings.dt = world->dt;
	settings.steps_per_frame = world->steps_per_frame;
	settings.substeps = world->substeps;
	settings.workers = world->workers ? world->workers : MAX_WORKERS;
	settings.spacing = world->spacing;
	settings.viscosity = world->viscosity;
	for (i = 0; i < world->body_count; i++) {
		fixed[i].x = bodies[i].x;
		fixed[i].y = bodies[i].y;
		fixed[i].angle = bodies[i].angle;
		fixed[i].half_width = bodies[i].half_width;
		fixed[i].half_height = bodies[i].half_height;
		fixed[i].friction = bodies[i].friction;
	}
	if (!liquid_load(&settings, world->body_count, fixed, world->particle_count, particles, world->group_count, groups)) {
		send_error(client, "The SPUs stopped answering. Restart the PS3 app.");
		return 0;
	}
	if (as_node) {
		node_kind = LIQUID;
		return 1;
	}
	kind = LIQUID;
	begin_run(header, world->particle_count, settings.workers, world->dt, world->target_fps);
	return 1;
}

/* These return 0 if the connection must be closed. */
static int load_node(const header_t *header)
{
	const node_load_t *load = (const node_load_t *)payload;

	unload();
	if (header->length < sizeof(node_load_t) || load->count == 0 || load->count > MAX_GRAVITY_PARTICLES ||
	    load->count % CHUNK || header->length != sizeof(node_load_t) + load->count * 4) {
		send_error(client, "Malformed NODE_LOAD message, or too many particles for this node.");
		return 0;
	}
	if (!gravity_node_load(load->gravity, load->softening, load->count, (const float *)(load + 1))) {
		send_error(client, "The SPUs stopped answering. Restart the PS3 app.");
		return 0;
	}
	node_count = load->count;
	app_status.state = "Part of a cluster";
	app_status.particles = node_count;
	app_status.workers = MAX_WORKERS;
	return 1;
}

static int accelerate(const header_t *header)
{
	const accelerate_t *request = (const accelerate_t *)payload;
	const float *x = (const float *)(request + 1), *ax, *ay;
	struct {
		header_t header;
		accelerate_t answer;
	} start __attribute__((aligned(16)));
	const u64 began = __gettime();
	u32 size;

	if (node_count == 0 || header->length != sizeof(accelerate_t) + node_count * 8 || request->from > request->to ||
	    request->to > node_count || request->from % CHUNK || request->to % CHUNK) {
		send_error(client, "Malformed ACCELERATE message.");
		return 0;
	}
	if (!gravity_node_accelerate(request->from, request->to, x, x + node_count, &ax, &ay)) {
		send_error(client, "The SPUs stopped answering. Restart the PS3 app.");
		return 0;
	}
	size = (request->to - request->from) * 4;
	start.header.magic = MAGIC;
	start.header.version = VERSION;
	start.header.type = ACCELERATIONS;
	start.header.run = 0;
	start.header.length = sizeof(accelerate_t) + size * 2;
	start.answer = *request;
	start.answer.compute_us = (__gettime() - began) * 1000000 / sysGetTimebaseFrequency();
	app_status.compute_us = start.answer.compute_us;
	app_status.frames++;
	return send_all(client, &start, sizeof(start)) && send_all(client, ax, size) && send_all(client, ay, size);
}

static int is_finite(const float *values, u32 count)
{
	u32 i;
	for (i = 0; i < count; i++) if (!isfinite(values[i])) return 0;
	return 1;
}

static int node_step(const header_t *header)
{
	static float result[MAX_PARTICLES * 4] CACHE_ALIGNED;
	const node_step_t *const step = (const node_step_t *)payload;
	const rigid_body *const changes = (const rigid_body *)(step + 1);
	const u32 floats = node_kind == RIGID ? 8 : 4;
	const float *state;
	struct {
		header_t header;
		node_state_t answer;
	} start __attribute__((aligned(16)));
	const u64 began = __gettime();
	const void *first = result, *second = result; /* what the answer is made of */
	u32 i, first_size, second_size = 0;
	int ok;

	memset(&start, 0, sizeof(start));
	if (node_kind == 0 || header->length < sizeof(node_step_t) || step->count > MAX_PARTICLES || step->changes > RIGID_MAX_BODIES * 2 ||
	    header->length != sizeof(node_step_t) + step->changes * sizeof(rigid_body) + step->count * floats * 4)
		goto malformed;
	state = (const float *)(changes + step->changes);
	if (!is_finite(state, step->count * floats) || !is_finite(&step->held_x, 4) || !is_finite(&step->pointer_x, 2)) goto malformed;

	if (node_kind == RIGID) {
		rigid_hold hold = { step->held < 0 ? RIGID_NOBODY : (u32)step->held, step->held_x, step->held_y,
			step->impulse_x, step->impulse_y, step->pointer_x, step->pointer_y };
		if (step->count > node_items || step->held >= (s32)step->count) goto malformed;
		for (i = 0; i < step->changes; i++) {
			u32 slot;
			memcpy(&slot, &changes[i].reserved, sizeof(slot));
			if (slot >= node_items || !is_finite(&changes[i].x, 11)) goto malformed;
			rigid_replace(slot, &changes[i]);
		}
		ok = rigid_node_step(step->count, state, &hold, &first, &second);
		start.answer.count = step->count;
		start.answer.impulse_x = hold.impulse_x;
		start.answer.impulse_y = hold.impulse_y;
		first_size = second_size = step->count * 16;
	} else {
		if (step->liquid_wanted > step->liquid || step->liquid > step->count || step->count - step->liquid != node_items ||
		    step->held >= (s32)node_items || step->changes || step->count == 0)
			goto malformed;
		ok = liquid_node_step(step->count, step->liquid, step->liquid_wanted, state, step->held,
			step->pointer_down != 0, step->pointer_x, step->pointer_y, result);
		start.answer.count = step->liquid_wanted + node_items;
		first_size = start.answer.count * 16;
	}
	if (!ok) {
		send_error(client, "The SPUs stopped answering. Restart the PS3 app.");
		return 0;
	}
	start.header.magic = MAGIC;
	start.header.version = VERSION;
	start.header.type = NODE_STATE;
	start.header.length = sizeof(node_state_t) + first_size + second_size;
	start.answer.sequence = step->sequence;
	start.answer.compute_us = (__gettime() - began) * 1000000 / sysGetTimebaseFrequency();
	app_status.compute_us = start.answer.compute_us;
	app_status.particles = step->count;
	app_status.workers = MAX_WORKERS;
	app_status.frames++;
	return send_all(client, &start, sizeof(start)) && send_all(client, first, first_size) && send_all(client, second, second_size);
malformed:
	send_error(client, "Malformed NODE_STEP message.");
	return 0;
}

static int handle_message(void)
{
	header_t header;

	if (!receive_all(client, &header, sizeof(header))) return 0;
	if (header.magic != MAGIC || header.version != VERSION || header.length > MAX_PAYLOAD) {
		send_error(client, "This solver speaks version %d of the PS3PS protocol.", VERSION);
		return 0;
	}
	if (!receive_all(client, payload, header.length)) return 0;

	switch (header.type) {
	case HELLO: {
		welcome_t welcome = { MAX_PARTICLES, MAX_WORKERS,
			MAX_GRAVITY_PARTICLES / CHUNK, 1 << GRAVITY_NODE | 1 << RIGID | 1 << LIQUID | 1 << GROUPS | 1 << WORLD_NODE | 1 << MORE_GRAVITY,
			MAX_OBSTACLES, RIGID_MAX_BODIES, "PS3" };
		return send_message(client, WELCOME, &welcome, sizeof(welcome));
	}
	case LOAD:
		return load_scene(&header);
	case LOAD_WORLD:
		return load_world(&header, 0);
	case NODE_LIMITS: {
		const node_limits_t limits = { MAX_PARTICLES, MAX_OBSTACLES, RIGID_MAX_BODIES, MAX_GROUPS, MAX_GROUP, MAX_BODY_PLACES, MAX_ROPES, 0 };
		return send_message(client, NODE_LIMITS, &limits, sizeof(limits));
	}
	case NODE_WORLD:
		return load_world(&header, 1);
	case NODE_STEP:
		return node_step(&header);
	case NODE_LOAD:
		return load_node(&header);
	case ACCELERATE:
		return accelerate(&header);
	case POINTER: {
		const pointer_t *pointer = (const pointer_t *)payload;
		if (header.length != sizeof(pointer_t) || !isfinite(pointer->x) || !isfinite(pointer->y)) {
			send_error(client, "Malformed POINTER message.");
			return 0;
		}
		if (loaded && kind == LIQUID) liquid_pointer(pointer->down != 0, pointer->x, pointer->y);
		if (loaded && kind == RIGID) rigid_pointer(pointer->down != 0, pointer->x, pointer->y);
		return 1;
	}
	case RUN:
		if (header.length != 16) {
			send_error(client, "Malformed RUN message.");
			return 0;
		}
		if (!loaded) return send_error(client, "RUN without a scene.");
		if (!running) next_frame = __gettime();
		running = 1;
		frames_left = *(const u32 *)payload;
		app_status.state = "Running";
		return 1;
	case PAUSE:
		running = 0;
		app_status.state = "Paused";
		return 1;
	default:
		send_error(client, "Unexpected message type %u.", header.type);
		return 0;
	}
}

static u32 stride(void)
{
	return kind == RIGID ? 4 : 2;
}

static u32 frame_length(void)
{
	return sizeof(frame_t) + item_count * stride() * 4;
}

static int prepare_frame(void)
{
	solver_frame result;
	const int ok = kind == RIGID ? rigid_frame_compute(&result, out.positions)
		: kind == LIQUID ? liquid_frame_compute(&result, out.positions)
		: gravity_frame_compute(&result, out.positions);

	if (!ok) {
		send_error(client, "The SPUs stopped answering. Restart the PS3 app.");
		return 0;
	}
	if (app_quitting) return 0;

	out.header.magic = MAGIC;
	out.header.version = VERSION;
	out.header.type = FRAME;
	out.header.run = run_id;
	out.header.length = frame_length();
	out.frame.step = result.step;
	out.frame.time = result.step * time_step;
	out.frame.count = item_count;
	out.frame.workers = worker_count;
	out.frame.compute_us = result.compute_us;
	out.frame.force_us = result.force_us;
	out.frame.integrate_us = result.integrate_us;
	out.frame.stride = stride();
	memcpy(out.frame.worker_us, result.worker_us, sizeof(result.worker_us));
	app_status.compute_us = result.compute_us;
	ready = 1;
	return 1;
}

/* A frame that is still waiting when a pause comes is kept for the next RUN. */
static int send_frame(void)
{
	u64 start, now, behind;

	start = __gettime();
	if (!send_all(client, &out, sizeof(header_t) + frame_length())) return 0;
	ready = 0;
	now = __gettime();
	out.frame.send_us = (now - start) * 1000000 / sysGetTimebaseFrequency();

	/* Catch up after a late frame, but forget a long stall instead of racing through it. */
	next_frame += frame_period;
	behind = 3 * frame_period;
	if (next_frame + behind < now) next_frame = now - behind;

	app_status.frames++;
	if (frames_left > 0 && --frames_left == 0) {
		running = 0;
		app_status.state = "Paused";
	}
	return 1;
}

/* Someone connected while we have a client. */
static void refuse(void)
{
	int fd = accept(listener, NULL, NULL);
	if (fd < 0) return;
	send_error(fd, "The solver is busy with another client.");
	hang_up(fd);
}

static void serve(void)
{
	const u64 frequency = sysGetTimebaseFrequency();

	unload();
	while (!app_quitting) {
		struct pollfd p[2] = { { client, POLLIN, 0 }, { listener, POLLIN, 0 } };
		int wait_ms = POLL_MS;

		if (running && !ready) {
			wait_ms = 0;
		} else if (running) {
			const u64 now = __gettime();
			/* Rounded down: the last millisecond is spent polling without sleeping. */
			const u64 ms = next_frame > now ? (next_frame - now) * 1000 / frequency : 0;
			wait_ms = ms < POLL_MS ? (int)ms : POLL_MS;
		}
		if (poll(p, 2, wait_ms) < 0 && errno != EINTR) return;
		/* The client first: if it hung up, the other caller may be the same PC reconnecting. */
		if (p[0].revents) {
			if (!handle_message()) return;
		} else if (p[1].revents) {
			refuse();
		} else if (running && !ready) {
			/* Compute early and send on time, so that slow and fast frames arrive equally far apart. */
			if (!prepare_frame()) return;
		} else if (running && (frame_period == 0 || __gettime() >= next_frame)) {
			if (!send_frame()) return;
		}
	}
}

static int open_listener(void)
{
	struct sockaddr_in address;
	int yes = 1;

	listener = socket(AF_INET, SOCK_STREAM, 0);
	if (listener < 0) return 0;
	setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
	memset(&address, 0, sizeof(address));
	address.sin_family = AF_INET;
	address.sin_port = htons(SERVER_PORT);
	address.sin_addr.s_addr = htonl(INADDR_ANY);
	if (bind(listener, (struct sockaddr *)&address, sizeof(address)) == 0 && listen(listener, 2) == 0) return 1;
	close(listener);
	listener = -1;
	return 0;
}

void server_run(void *unused)
{
	(void)unused;

	while (!app_quitting && !open_listener()) {
		app_status.state = "Cannot listen on the network; retrying";
		sysUsleep(1000000);
	}
	while (!app_quitting) {
		struct sockaddr_in from;
		socklen_t size = sizeof(from);
		int yes = 1;
		u32 ip;

		app_status.state = "Waiting for the designer";
		app_status.client[0] = 0;
		if (!wait_for(listener, POLLIN)) {
			if (!app_quitting) sysUsleep(POLL_MS * 1000);
			continue;
		}
		client = accept(listener, (struct sockaddr *)&from, &size);
		if (client < 0) {
			sysUsleep(POLL_MS * 1000);
			continue;
		}
		setsockopt(client, IPPROTO_TCP, NO_DELAY, &yes, sizeof(yes));
		setsockopt(client, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));
		ip = ntohl(from.sin_addr.s_addr);
		snprintf((char *)app_status.client, sizeof(app_status.client), "%u.%u.%u.%u",
			ip >> 24, (ip >> 16) & 255, (ip >> 8) & 255, ip & 255);
		app_status.state = "Connected";

		serve();
		hang_up(client);
		client = -1;
	}
	if (listener >= 0) close(listener);
	sysThreadExit(0);
}
