# PS3PS

Design 2D physics scenes on a PC, run them on the Cell processor of a PlayStation 3, and watch the
result live. The PC does the drawing; up to six SPUs do the physics.

- **Gravity**: every particle pulls on every other one.
- **Rigid bodies**: boxes and circles with friction, bounce and stacking. Grab them with the mouse.
- **Liquid**: position based fluid that flows around obstacles. Stir it with the mouse.
- **Cluster**: gravity shared between the PC and one or more other machines, such as a PS3.

No PS3? The designer has its own solver, so everything also runs on the PC alone.

Ready-made downloads for Windows and the PS3 are under
[Releases](https://github.com/prycedise/PS3PS/releases). To build it yourself, read on.

## Speed

Measured on a real console with six SPUs. A steady 60 frames per second leaves 16.7 ms per step.

| Scene | Time per step |
|---|---|
| Gravity, 8192 particles | 14.4 ms |
| Liquid, 8192 particles | 14.0 ms |
| Pyramid of 1830 boxes | 4.0 ms |
| Heap of 2000 boxes and circles | 4.6 ms |

On its own the PS3 takes up to 8192 particles or 2000 bodies.

### Cluster

In a cluster, the PS3 can work on gravity between up to 32768 particles. These are times per step
with a Core i5-11400F using six threads, alone and together with one PS3 over gigabit Ethernet:

| Particles | PC alone | PC and PS3 | Steps per second |
|---|---|---|---|
| 1024 | 0.13 ms | 0.1 ms, PS3 left out | |
| 8192 | 6.7–7.3 ms | 6.3 ms | about 143 → 159 |
| 16384 | 27.7 ms | 20.8 ms | 36 → 48 |
| 32768 | 108 ms | 76 ms | 9 → 13 |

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
4. In the designer, choose PS3 as the solver and enter that address. For a cluster, choose Cluster
   and enter one or more addresses, separated by commas.

The connection has no password or encryption, so only use it on a network you trust.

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
| `docs/PROTOCOL.md` | the protocol and the physics that solvers must agree on |
| `tests` | tests for the PC side |
