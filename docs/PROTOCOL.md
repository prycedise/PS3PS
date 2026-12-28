# PS3PS wire protocol, version 1

One TCP connection between the designer (client) and a solver (server: the PS3 or the
stand-in). Default port **38300**. A solver serves one client at a time.

- All integers and floats are **big-endian**, which is the PS3's native order. Floats are IEEE-754 single precision.
- Every struct is a multiple of 16 bytes, and particle arrays start 16-byte aligned if the
  message buffer is, so the PPU can receive into an aligned buffer and the SPUs can DMA from it.
- Reserved fields are sent as 0 and ignored on receipt.
- World axes: x right, y up.

## Message header (16 bytes)

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | magic `0x50533350` ("PS3P") |
| 4 | u16 | version, 1 |
| 6 | u16 | message type |
| 8 | u32 | run id |
| 12 | u32 | payload length in bytes, see below |

A payload is at most 1 MiB, unless WELCOME offers room for scenes that need more. A PS3 takes just over
3 MB, enough for its largest gravity scene. A receiver may refuse anything longer than it has room for.

The client picks a new run id for every LOAD. The solver copies it into every FRAME of that
run, so the client can drop frames of an older run that were still in flight.

## Messages

| Type | Name | Direction | Payload |
|---|---|---|---|
| 1 | HELLO | client → solver | none |
| 2 | WELCOME | solver → client | solver info, 48 bytes |
| 3 | LOAD | client → solver | scene |
| 4 | RUN | client → solver | u32 frame count (0 = until paused), 3 × u32 reserved |
| 5 | PAUSE | client → solver | none |
| 6 | FRAME | solver → client | timings and positions |
| 7 | ERROR | solver → client | UTF-8 text, no terminator |
| 8 | LOAD_WORLD | client → solver | a rigid or liquid world |
| 9 | POINTER | client → solver | the mouse, 16 bytes |
| 10 | NODE_LOAD | cluster → node | masses |
| 11 | ACCELERATE | cluster → node | positions |
| 12 | ACCELERATIONS | node → cluster | the answer to ACCELERATE |
| 13 | NODE_LIMITS | both ways | none; the answer: how much of a world a node can take, 32 bytes |
| 14 | NODE_WORLD | cluster → node | what does not change from step to step, laid out like LOAD_WORLD |
| 15 | NODE_STEP | cluster → node | the things in and around a node's part of a world |
| 16 | NODE_STATE | node → cluster | the answer to NODE_STEP: the same things one step later |

Types from 8 on were added after the first PS3 app. WELCOME says whether a solver knows them.

### WELCOME

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | most particles the solver accepts |
| 4 | u32 | workers available (1–6) |
| 8 | u16 | most particles, padding included, as a node of a cluster, in units of 32; 0 = the same as at offset 0 |
| 10 | u16 | kinds of world accepted by LOAD_WORLD, and more: bit 0 (value 1) = can be a node of a cluster, bit 1 (value 2) = rigid, bit 2 (value 4) = liquid, bit 3 (value 8) = groups in a liquid world, bit 4 (value 16) = can be a node that shares worlds, bit 5 (value 32) = LOAD also accepts as many particles as a node does, see offset 8. 0 = LOAD only |
| 12 | u16 | most bodies in a liquid world, 0 = the same as in a rigid one |
| 14 | u16 | most bodies in a rigid world; here and at offset 12, 65535 = no limit |
| 16 | char[32] | solver name, UTF-8, zero padded |

### LOAD

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | particle count N |
| 4 | f32 | gravitational constant G |
| 8 | f32 | softening length ε, > 0 |
| 12 | f32 | time step dt, > 0 |
| 16 | u32 | steps per frame (1–1000) |
| 20 | u32 | target frames per second, 0 = as fast as possible |
| 24 | u32 | workers to use, 0 = all |
| 28 | u32 | reserved |
| 32 | f32[4] × N | x, y, mass, reserved |
| 32 + 16N | f32[2] × N | vx, vy |

### LOAD_WORLD

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | kind: 1 = rigid, 2 = liquid |
| 4 | u32 | body count B |
| 8 | u32 | particle count N |
| 12 | f32 | gravity, along y; negative is down |
| 16 | f32 | time step dt, > 0 |
| 20 | u32 | steps per frame (1–1000) |
| 24 | u32 | target frames per second, 0 = as fast as possible |
| 28 | u32 | workers to use, 0 = all |
| 32 | u32 | substeps per step (1–50) |
| 36 | f32 | liquid: distance between particles at rest |
| 40 | f32 | liquid: viscosity (0–1) |
| 44 | u32 | group count M; only for solvers that accept groups, else 0 |
| 48 | u32[4] | reserved |
| 64 | body × B | 48 bytes each, see below |
| 64 + 48B | f32[4] × N | x, y, vx, vy |
| 64 + 48B + 16N | group × M | 32 bytes each, see below |

A body is 12 × f32: x, y, angle, half width, half height, vx, vy, spin, density, friction,
bounce, reserved. Angles are in radians, counterclockwise. A half height of 0 makes a circle
whose radius is the half width. A density of 0 makes a body that never moves. All bodies in a
liquid world must be fixed.

A group is a moving body among liquid: a run of particles that hold together. The places of its
particles are its shape at rest. Groups follow each other without gaps after the liquid, up to the last
particle, so FRAME needs nothing new. The client makes the particles (`BodyParticles` in
`src/Ps3ps.Protocol/Groups.cs`); the solver never sees boxes or circles.

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | first particle |
| 4 | u32 | particle count, at least 1 |
| 8 | u32 | material: 0 = solid, 1 = soft, 2 = rope |
| 12 | f32 | mass of each particle; a particle of liquid has 1 |
| 16 | f32 | volume of each particle, as a share of a particle of liquid |
| 20 | f32 | soft: how much of the way back to its shape it goes per substep (0–1) |
| 24 | f32 | friction |
| 28 | u32 | how many of the first particles go around its edge, in order |

### POINTER

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | 1 while the button is down, else 0 |
| 4 | f32[2] | x, y in world units |
| 12 | u32 | reserved |

Takes effect from the next frame. In a rigid world, pressing on a moving body grabs it there by
a spring; in a liquid, it grabs the group there, or else pulls nearby liquid. Send it only to solvers that accept worlds.

### NODE_LOAD, ACCELERATE, ACCELERATIONS

A cluster is itself a client of each of its nodes. It moves the particles; a node only works out
accelerations, for the slice that each ACCELERATE asks for, and answers with ACCELERATIONS. A
node needs no RUN and sends no frames. All arrays are padded with massless particles to a
multiple of 32, and so are `from` and `to`. P is the padded count. It can be larger than the scenes
that the node accepts by itself: WELCOME says how large. The PS3 takes 131072. Above 8192 its SPUs
fetch the particles in parts instead of holding all of them.

A cluster need not use all of its nodes all the time. The stand-in tries now and then whether it is
faster with or without each of them, and leaves out those that only slow it down.

NODE_LOAD:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | P |
| 4 | f32 | gravitational constant G |
| 8 | f32 | softening length ε |
| 12 | u32 | reserved |
| 16 | f32 × P | masses |

ACCELERATE, and ACCELERATIONS with its fields in brackets:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | from |
| 4 | u32 | to |
| 8 | u32 | sequence number, copied into the answer |
| 12 | u32 | reserved [compute time in microseconds] |
| 16 | f32 × P [f32 × (to − from)] | x of all particles [x accelerations of the slice] |
| … | f32 × P [f32 × (to − from)] | y of all particles [y accelerations of the slice] |

### NODE_LIMITS, NODE_WORLD, NODE_STEP, NODE_STATE

These share a rigid or liquid world. The cluster cuts it from left to right into a part for each
machine. For every step, a node gets the things in its part and those in a margin around it, moves all
of them by one step, and sends them back. The cluster keeps only what the node owns; the margin is there
so that those come out right. The margin is 5 typical body sizes. For liquid it is
6 + 6 × substeps particle spacings, but at most 72, because that is how far a disturbance gets in one step.

The answer to NODE_LIMITS is 8 × u32: the most particles, fixed bodies in a liquid, rigid bodies,
groups, particles in one group, particles in all groups (each group rounded up to a multiple of 8),
and particles of ropes, and one reserved.

NODE_WORLD has the layout of LOAD_WORLD:

- Rigid: the bodies are the slots of the node. A slot keeps what the solver remembers about its body, such
  as the impulses of its contacts, until NODE_STEP puts another body there.
- Liquid: the bodies are the fixed ones. The particles are only those of the groups, at the places where
  the scene has them at the start, and the first group starts at 0. The cluster sends this again when other groups or
  fixed bodies come near. Groups are never cut, and neither are things that are tied together.

NODE_STEP:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | sequence number, copied into the answer |
| 4 | u32 | count N: particles, first the liquid and then the groups; or bodies (all slots) |
| 8 | u32 | liquid: how many of the particles are liquid, L |
| 12 | u32 | liquid: how many of those are wanted back, W; they come first |
| 16 | u32 | rigid: how many slots change, C |
| 20 | u32 | what the pointer holds: a slot, or a particle counted from the first group on; 0xffffffff = nothing |
| 24 | f32[2] | rigid: where it is held, in the body's own frame |
| 32 | f32[2] | rigid: the pointer's impulse in the last step |
| 40 | u32 | 1 while the button is down, else 0 |
| 44 | f32[2] | pointer x, y |
| 52 | u32[3] | reserved |
| 64 | body × C | new bodies, as in LOAD_WORLD, but with the slot as u32 in the last field |
| 64 + 48C | f32[4] × N | liquid: x, y, vx, vy. Rigid: x, y, angle, reserved |
| … | f32[4] × N | rigid only: vx, vy, spin, and 1 to hold the body still during this step, else 0 |

NODE_STATE:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | sequence number |
| 4 | u32 | count: N, or W + N − L in a liquid |
| 8 | u32 | compute time in microseconds |
| 12 | f32[2] | rigid: the pointer's impulse |
| 20 | u32[3] | reserved |
| 32 | … | the same arrays as in NODE_STEP; in a liquid, the first W particles and then all groups |

### FRAME
Times are in microseconds and cover all the steps in the frame.

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | step number, counted from the start of the run |
| 4 | f32 | simulated time |
| 8 | u32 | item count N: bodies in a rigid world, otherwise particles |
| 12 | u32 | workers used; in a cluster, machines |
| 16 | u32 | total compute time |
| 20 | u32 | of which: forces (rigid: collision, liquid: finding neighbours), wall time |
| 24 | u32 | of which: integration (rigid and liquid: solving) |
| 28 | u32 | time spent sending the previous frame |
| 32 | u32[6] | busy time of each worker |
| 56 | u32 | floats per item S: 2, or 4 in a rigid world. 0 means 2 |
| 60 | u32 | reserved |
| 64 | f32[S] × N | x, y; and if S is 4: angle, reserved |

Items are in the order in which they were loaded.

## Session

1. The client connects and sends HELLO. The solver answers WELCOME, or ERROR and closes if it
   is busy or the version does not match.
2. LOAD or LOAD_WORLD replaces the scene and leaves the solver paused at step 0. There is no reply on
   success. A bad scene gets ERROR; the connection stays open with no scene loaded.
3. RUN starts streaming frames. With a frame count, the solver pauses itself after that many;
   RUN with 1 is a single step. RUN while already running replaces the remaining count.
4. PAUSE stops after the current frame. Frames already sent may still arrive.
5. A malformed header or payload size gets ERROR and the solver closes the connection.

The solver looks for incoming messages between frames. There are no acknowledgements: if the
client falls behind, TCP blocks the solver's send. The client must therefore always keep
reading, and simply shows the newest frame.

## Physics

### Gravity

Every solver must integrate the same equations, so results can be compared:

    a_i = G · Σ_j m_j · (p_j − p_i) / (|p_j − p_i|² + ε²)^(3/2)

The term j = i is zero, so it needs no special case. Integration is kick-drift-kick leapfrog:

    v += a·dt/2;  p += v·dt;  a = accel(p);  v += a·dt/2

The first `a` is computed when the scene is loaded and is not included in any frame's timings.
Rounding differs between solvers and N-body systems are chaotic, so expect close agreement
over short runs and only statistical agreement (energy, momentum) over long ones.

### Rigid and liquid worlds

Here only the behaviour has to agree, not the numbers: the result depends on the order in which
contacts are solved. The stand-in is the reference.

- **Rigid** (`RigidSolver.cs`): contacts are found once per step. Each substep applies gravity,
  the pointer's spring and the impulses of the substep before; solves the contacts with a soft
  push out of overlap; moves; and solves again without the push. Bounce comes last. The friction
  of a contact is √(f₁·f₂) and its bounce is the larger of the two. On the PS3
  (`ps3/source/rigid.c`, `ps3/spu/rigid.c`) all SPUs look for contacts, and then one of them
  solves these four at a time. Scenes with a contact or two match the stand-in to within
  rounding; piles only behave alike.
- **Liquid** (`LiquidSolver.cs`): position based fluid. Each substep moves the particles, finds
  the neighbours within 2.5 spacings, makes 3 density corrections, takes the velocities from the
  change in position, and blends them with the neighbours' by the viscosity. The PS3 does the
  same (`ps3/source/liquid.c`, `ps3/spu/liquid.c`), and stays within rounding of the stand-in
  for the first frames. They differ a little where liquid starts out squashed, such as
  inside a body: the stand-in lists neighbours once per substep, while the PS3 looks again at
  every correction.
- **Groups in a liquid** (`LiquidSolver.Bodies.cs`; on the PS3 `ps3/source/bodies.c` and
  `ps3/spu/bodies.c`): solid and soft bodies and ropes. In each correction the liquid also presses on the particles of groups, by their
  volume and mass; particles of different groups push each other apart, with friction; and then every
  group goes back to its shape: a solid exactly, a soft body part of the way, a rope to the length of
  its links. A particle of a rope that starts inside a fixed body stays there, and an end that
  starts within one spacing of a particle of another group is tied to that body, at the point where it
  starts. A few bodies match the stand-in closely for the first second; crowds only behave alike, and so does a box that lands on its corner, which can tip over either way.
