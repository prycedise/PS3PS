# PS3PS

Design 2D physics scenes on a PC, run them on the Cell processor of a PlayStation 3, and watch the
result live. The PC does the drawing; up to six SPUs do the physics.

- **Gravity**: every particle pulls on every other one.
- **Rigid bodies**: boxes and circles with friction, bounce and stacking. Grab them with the mouse.
- **Liquid**: position based fluid that flows around obstacles. Stir it with the mouse.
- **Soft bodies**: jellies, ropes and solid things that float, sink and splash in the liquid.
- **Cluster**: any of these shared between the PC and one or more other machines, such as a PS3.
- **Pre-render**: compute a slow scene first, then watch it at full speed.
- **No limits**: tick it to see how far you can push things.

No PS3? The designer has its own solver, so everything also runs on the PC alone.

Ready-made downloads for Windows and the PS3 are under
[Releases](https://github.com/prycedise/PS3PS/releases). To build it yourself, read on.

## Screenshots

![A heavy ball smashing through a pyramid of boxes](docs/images/rigid-bodies.png)

![A wave of liquid washing around a circle and a ramp](docs/images/liquid.png)

![Two spiral galaxies pulling each other apart](docs/images/gravity.png)

These scenes are running on the PC's own solver, so the timings in them are not the PS3's. They are in
the [`scenes`](scenes) folder, which also comes with the app: press Open, pick one, and press Run.

## Jellies, ropes and floating things

![A ball on a rope swinging into a tower of jellies above a pool](docs/images/soft-bodies.png)

In the Liquid and soft tab, choose Box or Circle and pick a material: fixed, solid or soft. Density 1 is as
heavy as the liquid, so less floats and more sinks. Softness goes from 0, firm, to 1, very wobbly.

The Rope tool (O) makes a rope along the line that you drag. An end that is inside something is tied to
it, so a rope from a fixed block to a ball makes a wrecking ball.

To see it all at once, open `scenes/Jelly splash.ps3ps`.

This runs on the PC and on the PS3. A PS3 needs the package from release 1.2.0 or newer.

## No limits

A scene normally holds at most 32768 particles or 4096 bodies, and one machine runs at most 8192 particles. Tick **No limits**, to the right of the
tabs, and it takes as many as fit in the PC's memory. Nothing keeps it fast: gravity takes four times as
long for twice the particles, while liquid and rigid bodies take roughly twice as long.

A PS3 on its own still has the limits of its memory: 131072 particles with gravity, 8192 with liquid, or
2000 rigid bodies. In a cluster, it only needs room for its own part of a liquid or a heap, so the
whole can be larger.

## Pre-render slow scenes

Some scenes are too much to run live. Press **Pre-render** (F6) instead of Run: the solver computes the
number of seconds set beside "Pre-render (s)" as fast as it can, and then they play at the target speed, 60 frames
per second unless you change it. Drag the timeline to any moment, step through it, or let it loop. **Play now**
stops computing and plays what is ready.

It works with every solver. The mouse cannot grab or stir things in a pre-rendered run. The frames are kept in
memory, at most half of what is free: 10 seconds of 100000 particles take about 480 MB. They are gone when
you press Stop.

## Launch things

In the Rigid bodies tab, or with things that move in the Liquid and soft tab, choose Launch (or press L)
and drag from a box or circle. The arrow shows where it will go and how fast when you press Run; a longer
arrow is faster. Click a body to stop it again. To launch several together, select them first with Select.

![A ball with an arrow that points at a pyramid of boxes](docs/images/launch.png)

## Speed

Measured on a real console with six SPUs. A steady 60 frames per second leaves 16.7 ms per step.

| Scene | Time per step |
|---|---|
| Gravity, 8192 particles | 14.0 ms |
| Liquid, 8192 particles | 14.1 ms |
| Pyramid of 1830 boxes | 4.7 ms |
| Heap of 2000 boxes and circles | 4.5 ms |
| Jelly splash: 1740 liquid particles, 10 moving things made of 1080 more | 15.0 ms |
| A crowd of 30 solids and jellies in liquid, 3121 particles in all | 20.5 ms |

Jelly splash runs at a steady 60 frames per second, though a few steps during the crash take up to 21 ms.
The crowd takes too long for that: its 20.5 ms allow just under 50.

On its own the PS3 takes up to 8192 particles of liquid, 2000 bodies, or 131072 particles with gravity,
though that many take seconds per step. Things that move among liquid are made of
particles too: at most 2048 each, and about 4000 for all of them together.

### Cluster

These are times per step for gravity, with a Core i5-11400F using six threads, alone and together with one PS3 over gigabit Ethernet:

| Particles | PC alone | PC and PS3 | Steps per second |
|---|---|---|---|
| 1024 | 0.13 ms | 0.1 ms, PS3 left out | |
| 8192 | 6.7–7.3 ms | 6.3 ms | about 143 → 159 |
| 16384 | 27.7 ms | 20.8 ms | 36 → 48 |
| 32768 | 108 ms | 76 ms | 9 → 13 |

Rigid bodies and liquid, measured the same way, with the PS3 made to take part. For liquid these are the middle of four
runs, which differ by up to a quarter:

| Scene | PC alone | PC and PS3 |
|---|---|---|
| Liquid, 8160 particles | 8.5 ms | 8.8 ms |
| Liquid, 16360 particles | 21.3 ms | 17.3 ms |
| Liquid, 32760 particles | 42.2 ms | 35.6 ms |
| Liquid with solids and jellies, 5735 particles | 8.7 ms | 9.4 ms |
| Heap of 1000 bodies | 1.0 ms | 2.5 ms |
| Heap of 6000 bodies | 5.8 ms | 7.2 ms |

So one PS3 speeds up large scenes of liquid by about a fifth, and does not help with rigid bodies: a heap of 20000 ran at
44 frames per second with or without it.

Sending the positions around takes time too, so in small scenes the PS3 would only slow things
down. The cluster keeps checking whether each machine helps, and leaves out those that do not.

## Run it on the PC

You need Windows and the .NET 11 SDK.

    dotnet run -c Release --project src/Ps3ps.Designer

## Run it on a PS3

You need a console with custom firmware that can install packages, on the same network as the PC.

1. In WSL or Linux, install `make` and unpack a [ps3dev](https://github.com/ps3dev/ps3dev)
   toolchain with PSL1GHT in `~/ps3dev`, or set `PS3DEV` to where it is.
2. Build: `bash ps3/build.sh`
3. Copy `ps3/build/ps3ps.pkg` to the console, install it from Package Manager, and start it. It
   shows its address.
4. In the designer, choose PS3 as the solver and enter that address. To share the work between
   several machines, see below.

The connection has no password or encryption, so only use it on a network you trust.

## Use several PS3s

1. Install the package on each PS3. `ps3ps-1.3.0.pkg` from the
   [Releases](https://github.com/prycedise/PS3PS/releases) will do. All of them need custom firmware
   and must be on the same network as the PC.
2. Start it on each one and note the address it shows.
3. In the designer, choose Cluster as the solver, and enter all the addresses,
   separated by commas: `192.168.0.10, 192.168.0.11`
4. Press Run. The status line lists the PC and every PS3.

Faster machines get more of the work, and any that slow things down are left out.

- All machines must be running when you press Run. If one drops out later, the rest carry on.
- With gravity, every machine works on some of the particles. Rigid bodies and liquid are cut into
  upright strips instead, one for each machine, so wide scenes share better than tall ones.
- Sharing rigid bodies and liquid needs the PS3 package from release 1.3.0 or newer.
- It pays off in big scenes, with gravity from about 16000 particles, and with network cables rather
  than Wi-Fi.
- A router can give a PS3 a new address after a restart. Reserve one for each console if you can.

Another PC can join too: run `Ps3ps.StandIn.exe --lan` from the solver download on it, let it through
the firewall if Windows asks, and add its address to the list. With `--no-limits` it also takes
scenes that are larger than usual.

### On an Umbrel or another server

The solver also runs on a home server. On an [Umbrel](https://umbrel.com):

1. In the App Store, open the menu at the top right, choose Community App Stores, and add
   `https://github.com/prycedise/PS3PS`
2. Install PS3PS Solver from it, and open it. It shows its address, usually `umbrel.local`.
3. In the designer, choose Cluster and enter that address, along with those of any PS3s.

On anything else with Docker, on x64 or ARM:

    docker run -d --restart unless-stopped -p 38300:38300 -p 38301:38301 ghcr.io/prycedise/ps3ps-solver

Port 38301 has a small page that shows whether it is in use. The solver has no password, so do not open
its ports to the internet. A small server may be too slow to help; the cluster then leaves it out.

So far clusters have been tested with one real PS3, and with several solvers on one PC, but not yet with
several real PS3s.

## Check it

    dotnet test PS3PS.slnx
    dotnet run -c Release --project src/Ps3ps.StandIn -- --compare ADDRESS

The second command runs the same scenes on the PS3 and on the PC, compares the results and prints timings.

## What is where

| Folder | Contents |
|---|---|
| `src/Ps3ps.Designer` | the Windows app |
| `src/Ps3ps.StandIn` | the solvers in C#, the cluster, and the comparison |
| `src/Ps3ps.Protocol` | scenes and the network protocol |
| `ps3/source`, `ps3/spu` | the PS3 app: PPU side and SPU side |
| `scenes` | example scenes |
| `docs/PROTOCOL.md` | the protocol and the physics that solvers must agree on |
| `tests` | tests for the PC side |
