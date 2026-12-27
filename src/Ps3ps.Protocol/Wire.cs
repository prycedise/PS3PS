using System.Buffers.Binary;
using System.Runtime.InteropServices;
using System.Text;

namespace Ps3ps.Protocol;

public enum MessageType : ushort
{
    Hello = 1,
    Welcome = 2,
    Load = 3,
    Run = 4,
    Pause = 5,
    Frame = 6,
    Error = 7,
    LoadWorld = 8,
    Pointer = 9,
    NodeLoad = 10,
    Accelerate = 11,
    Accelerations = 12,
    NodeLimits = 13,
    NodeWorld = 14,
    NodeStep = 15,
    NodeState = 16,
}

public readonly record struct MessageHeader(MessageType Type, uint RunId, int Length);

/// <param name="Kinds">
/// Bit n is set if the solver can run the <see cref="WorldKind"/> with value n; bit 0 if it can be
/// a node of a cluster that shares gravity, bit 3 if bodies among liquid can move, bit 4 if it can be a
/// node of a cluster that shares worlds, and bit 5 if it also takes MaxNodeParticles with gravity on its own.
/// </param>
/// <param name="MaxObstacles">The most bodies among liquid. 0 means the same as MaxBodies.</param>
/// <param name="MaxNodeParticles">The most particles as a node of a cluster. 0 means the same as MaxParticles.</param>
public sealed record SolverInfo(
    string Name, int MaxParticles, int Workers, int MaxBodies = 0, uint Kinds = 0, int MaxObstacles = 0,
    int MaxNodeParticles = 0)
{
    public int ParticlesAsNode => MaxNodeParticles > 0 ? MaxNodeParticles : MaxParticles;

    /// <summary>The most particles in a gravity scene.</summary>
    public int GravityParticles => (Kinds & 32) != 0 ? ParticlesAsNode : MaxParticles;

    public int BodiesIn(WorldKind kind) => kind == WorldKind.Liquid && MaxObstacles > 0 ? MaxObstacles : MaxBodies;
    public bool Supports(WorldKind kind) => (Kinds >> (int)kind & 1) != 0;
    public bool MovesBodiesInLiquid => (Kinds & 8) != 0;
    public bool IsNode => (Kinds & 1) != 0;
    public bool IsRegionNode => (Kinds & 16) != 0;
}

/// <summary>Where the mouse is in a running world, and whether it is holding on to something.</summary>
public readonly record struct PointerState(bool Down, float X, float Y);

/// <summary>One FRAME message. Instances are reused, so copy what you need to keep.</summary>
public sealed class Frame
{
    public uint RunId;
    public uint Step;
    public float Time;
    public int Count;
    public int Workers;
    public uint ComputeUs;
    public uint ForceUs;
    public uint IntegrateUs;
    public uint SendUs;
    public readonly uint[] WorkerUs = new uint[Wire.MaxWorkers];

    /// <summary>Floats per particle or body: 2 for x, y; 4 for x, y, angle, reserved.</summary>
    public int Stride = 2;

    /// <summary>May be longer than Count * Stride.</summary>
    public float[] Positions = [];
}

public sealed class ProtocolException(string message) : Exception(message);

/// <summary>Message layouts. docs/PROTOCOL.md is the specification.</summary>
public static partial class Wire
{
    public const uint Magic = 0x50533350; // "PS3P"
    public const ushort Version = 1;
    public const int DefaultPort = 38300;
    public const int MaxWorkers = 6;
    public const int MaxPayload = 1 << 20;

    /// <summary>The most particles that fit in a LOAD message, rounded down to a power of two.</summary>
    public const int ParticleLimit = 32768;

    /// <summary>The most bodies in a world.</summary>
    public const int BodyLimit = 4096;

    /// <summary>
    /// What takes the place of the limits above between two sides that have agreed to go without. Far
    /// more than any PC can keep up with, but small enough for sizes in bytes to stay in range.
    /// </summary>
    public const int MostParticles = 1 << 24, MostBodies = 1 << 22, MostPayload = 1 << 30;

    /// <summary>Particles are shared out among the nodes of a cluster in units of this many.</summary>
    public const int NodeChunk = 32;

    private const int NodeHeaderSize = 16;
    public const int WorldHeaderSize = 64;
    public const int BodySize = 48;
    public const int GroupSize = 32;
    public const int PointerSize = 16;
    public const int HeaderSize = 16;
    public const int WelcomeSize = 48;
    public const int RunSize = 16;
    public const int SceneHeaderSize = 32;
    public const int FrameHeaderSize = 64;
    private const int NameSize = 32;

    public static int FrameSize(int count, int stride = 2) => FrameHeaderSize + count * stride * 4;
    public static int SceneSize(int count) => SceneHeaderSize + count * 24;

    public static void WriteHeader(Span<byte> d, MessageHeader h)
    {
        PutU32(d, 0, Magic);
        BinaryPrimitives.WriteUInt16BigEndian(d[4..], Version);
        BinaryPrimitives.WriteUInt16BigEndian(d[6..], (ushort)h.Type);
        PutU32(d, 8, h.RunId);
        PutU32(d, 12, (uint)h.Length);
    }

    public static MessageHeader ReadHeader(ReadOnlySpan<byte> s, int maxPayload = MaxPayload)
    {
        if (U32(s, 0) != Magic) throw new ProtocolException("The other side is not speaking the PS3PS protocol.");
        var version = BinaryPrimitives.ReadUInt16BigEndian(s[4..]);
        if (version != Version)
            throw new ProtocolException($"Protocol version mismatch: expected {Version}, got {version}.");
        var length = U32(s, 12);
        if (length > maxPayload) throw new ProtocolException($"Message too long: {length} bytes.");
        return new((MessageType)BinaryPrimitives.ReadUInt16BigEndian(s[6..]), U32(s, 8), (int)length);
    }

    public static byte[] EncodeWelcome(SolverInfo info)
    {
        var d = new byte[WelcomeSize];
        PutU32(d, 0, (uint)info.MaxParticles);
        PutU32(d, 4, (uint)info.Workers);
        PutU32(d, 8, info.Kinds & 0xffff | (uint)Math.Min(info.MaxNodeParticles / NodeChunk, 0xffff) << 16);
        PutU32(d, 12, (uint)Math.Min(info.MaxBodies, 0xffff) | (uint)Math.Min(info.MaxObstacles, 0xffff) << 16);
        Encoding.UTF8.GetEncoder().Convert(info.Name, d.AsSpan(16, NameSize), true, out _, out _, out _);
        return d;
    }

    public static SolverInfo DecodeWelcome(ReadOnlySpan<byte> s)
    {
        Expect(s.Length == WelcomeSize, "WELCOME");
        var name = s.Slice(16, NameSize);
        var end = name.IndexOf((byte)0);
        if (end >= 0) name = name[..end];
        return new(Encoding.UTF8.GetString(name),
            (int)Math.Min(U32(s, 0), MostParticles), (int)Math.Min(U32(s, 4), MaxWorkers),
            Bodies(U32(s, 12) & 0xffff), U32(s, 8) & 0xffff, Bodies(U32(s, 12) >> 16),
            (int)Math.Min((U32(s, 8) >> 16) * NodeChunk, MostParticles));

        static int Bodies(uint n) => n == 0xffff ? MostBodies : (int)n; // as many as fit in 16 bits: no limit
    }

    public static byte[] EncodeRun(uint frames)
    {
        var d = new byte[RunSize];
        PutU32(d, 0, frames);
        return d;
    }

    public static uint DecodeRun(ReadOnlySpan<byte> s)
    {
        Expect(s.Length == RunSize, "RUN");
        return U32(s, 0);
    }

    public static byte[] EncodeScene(Scene scene)
    {
        var n = scene.Particles.Length;
        var d = new byte[SceneSize(n)];
        var s = scene.Settings;
        PutU32(d, 0, (uint)n);
        PutF32(d, 4, s.Gravity);
        PutF32(d, 8, s.Softening);
        PutF32(d, 12, s.TimeStep);
        PutU32(d, 16, (uint)s.StepsPerFrame);
        PutU32(d, 20, (uint)s.TargetFps);
        PutU32(d, 24, (uint)s.Workers);

        var velocities = SceneHeaderSize + n * 16;
        for (var i = 0; i < n; i++)
        {
            var p = scene.Particles[i];
            PutF32(d, SceneHeaderSize + i * 16, p.X);
            PutF32(d, SceneHeaderSize + i * 16 + 4, p.Y);
            PutF32(d, SceneHeaderSize + i * 16 + 8, p.Mass);
            PutF32(d, velocities + i * 8, p.Vx);
            PutF32(d, velocities + i * 8 + 4, p.Vy);
        }
        return d;
    }

    public static Scene DecodeScene(ReadOnlySpan<byte> s)
    {
        Expect(s.Length >= SceneHeaderSize, "LOAD");
        var count = U32(s, 0);
        Expect(count <= MostParticles && s.Length == SceneSize((int)count), "LOAD");

        var n = (int)count;
        var settings = new SimulationSettings
        {
            Gravity = F32(s, 4),
            Softening = F32(s, 8),
            TimeStep = F32(s, 12),
            // Out-of-range values turn negative or stay large; Scene.Validate rejects both.
            StepsPerFrame = unchecked((int)U32(s, 16)),
            TargetFps = unchecked((int)U32(s, 20)),
            Workers = unchecked((int)U32(s, 24)),
        };
        var velocities = SceneHeaderSize + n * 16;
        var particles = new Particle[n];
        for (var i = 0; i < n; i++)
        {
            var p = SceneHeaderSize + i * 16;
            var v = velocities + i * 8;
            particles[i] = new(F32(s, p), F32(s, p + 4), F32(s, v), F32(s, v + 4), F32(s, p + 8));
        }
        return new(settings, particles);
    }

    /// <summary>Writes the FRAME payload and returns its length.</summary>
    public static int EncodeFrame(Frame f, Span<byte> d)
    {
        var size = FrameSize(f.Count, f.Stride);
        d = d[..size];
        d[..FrameHeaderSize].Clear();
        PutU32(d, 0, f.Step);
        PutF32(d, 4, f.Time);
        PutU32(d, 8, (uint)f.Count);
        PutU32(d, 12, (uint)f.Workers);
        PutU32(d, 16, f.ComputeUs);
        PutU32(d, 20, f.ForceUs);
        PutU32(d, 24, f.IntegrateUs);
        PutU32(d, 28, f.SendUs);
        for (var i = 0; i < MaxWorkers; i++) PutU32(d, 32 + i * 4, f.WorkerUs[i]);
        PutU32(d, 56, (uint)f.Stride);
        SwapFloats(MemoryMarshal.AsBytes(f.Positions.AsSpan(0, f.Count * f.Stride)), d[FrameHeaderSize..]);
        return size;
    }

    public static void DecodeFrame(ReadOnlySpan<byte> s, uint runId, Frame f)
    {
        Expect(s.Length >= FrameHeaderSize, "FRAME");
        var count = U32(s, 8);
        var stride = U32(s, 56) == 0 ? 2 : U32(s, 56); // solvers that only do gravity send 0
        Expect(count <= MostParticles && stride is 2 or 4 && s.Length == FrameSize((int)count, (int)stride), "FRAME");

        f.RunId = runId;
        f.Step = U32(s, 0);
        f.Time = F32(s, 4);
        f.Count = (int)count;
        f.Stride = (int)stride;
        f.Workers = (int)Math.Min(U32(s, 12), MaxWorkers);
        f.ComputeUs = U32(s, 16);
        f.ForceUs = U32(s, 20);
        f.IntegrateUs = U32(s, 24);
        f.SendUs = U32(s, 28);
        for (var i = 0; i < MaxWorkers; i++) f.WorkerUs[i] = U32(s, 32 + i * 4);
        var floats = f.Count * f.Stride;
        if (f.Positions.Length < floats) f.Positions = new float[floats];
        SwapFloats(s[FrameHeaderSize..], MemoryMarshal.AsBytes(f.Positions.AsSpan(0, floats)));
    }

    public static byte[] EncodePointer(PointerState p)
    {
        var d = new byte[PointerSize];
        PutU32(d, 0, p.Down ? 1u : 0);
        PutF32(d, 4, p.X);
        PutF32(d, 8, p.Y);
        return d;
    }

    public static PointerState DecodePointer(ReadOnlySpan<byte> s)
    {
        Expect(s.Length == PointerSize, "POINTER");
        var p = new PointerState(U32(s, 0) != 0, F32(s, 4), F32(s, 8));
        return float.IsFinite(p.X) && float.IsFinite(p.Y) ? p : default;
    }

    public static byte[] EncodeWorld(World world)
    {
        var (bodies, particles, s) = (world.Bodies, world.Particles, world.Settings);
        var d = new byte[WorldHeaderSize + bodies.Length * BodySize + particles.Length * 16 + world.Groups.Length * GroupSize];
        PutU32(d, 0, (uint)world.Kind);
        PutU32(d, 4, (uint)bodies.Length);
        PutU32(d, 8, (uint)particles.Length);
        PutF32(d, 12, s.Gravity);
        PutF32(d, 16, s.TimeStep);
        PutU32(d, 20, (uint)s.StepsPerFrame);
        PutU32(d, 24, (uint)s.TargetFps);
        PutU32(d, 28, (uint)s.Workers);
        PutU32(d, 32, (uint)s.Substeps);
        PutF32(d, 36, s.Spacing);
        PutF32(d, 40, s.Viscosity);
        PutU32(d, 44, (uint)world.Groups.Length);

        var at = WorldHeaderSize;
        foreach (var b in bodies)
        {
            PutBody(d.AsSpan(at), b);
            at += BodySize;
        }
        foreach (var p in particles)
        {
            PutF32(d, at, p.X);
            PutF32(d, at + 4, p.Y);
            PutF32(d, at + 8, p.Vx);
            PutF32(d, at + 12, p.Vy);
            at += 16;
        }
        foreach (var g in world.Groups)
        {
            PutU32(d, at, (uint)g.First);
            PutU32(d, at + 4, (uint)g.Count);
            PutU32(d, at + 8, (uint)g.Material);
            PutF32(d, at + 12, g.Mass);
            PutF32(d, at + 16, g.Volume);
            PutF32(d, at + 20, g.Stiffness);
            PutF32(d, at + 24, g.Friction);
            PutU32(d, at + 28, (uint)g.Edge);
            at += GroupSize;
        }
        return d;
    }

    public static World DecodeWorld(ReadOnlySpan<byte> s)
    {
        Expect(s.Length >= WorldHeaderSize, "LOAD_WORLD");
        uint bodyCount = U32(s, 4), particleCount = U32(s, 8), groupCount = U32(s, 44);
        Expect(bodyCount <= MostBodies && groupCount <= MostParticles && particleCount <= MostParticles &&
            s.Length == WorldHeaderSize + (long)bodyCount * BodySize + (long)particleCount * 16 + (long)groupCount * GroupSize, "LOAD_WORLD");

        var settings = new WorldSettings
        {
            Gravity = F32(s, 12),
            TimeStep = F32(s, 16),
            StepsPerFrame = unchecked((int)U32(s, 20)),
            TargetFps = unchecked((int)U32(s, 24)),
            Workers = unchecked((int)U32(s, 28)),
            Substeps = unchecked((int)U32(s, 32)),
            Spacing = F32(s, 36),
            Viscosity = F32(s, 40),
        };
        var at = WorldHeaderSize;
        var bodies = new Body[bodyCount];
        for (var i = 0; i < bodies.Length; i++, at += BodySize) bodies[i] = TakeBody(s[at..]);
        var particles = new Particle[particleCount];
        for (var i = 0; i < particles.Length; i++, at += 16)
            particles[i] = new(F32(s, at), F32(s, at + 4), F32(s, at + 8), F32(s, at + 12), 1);
        var groups = new Group[groupCount];
        for (var i = 0; i < groups.Length; i++, at += GroupSize)
        {
            // Too large ones turn negative, which World.Validate rejects.
            groups[i] = new(unchecked((int)U32(s, at)), unchecked((int)U32(s, at + 4)), unchecked((int)U32(s, at + 28)), (Material)U32(s, at + 8),
                F32(s, at + 12), F32(s, at + 16), F32(s, at + 20), F32(s, at + 24));
        }
        return new((WorldKind)U32(s, 0), settings, bodies, particles) { Groups = groups };
    }

    private static void PutBody(Span<byte> d, in Body b)
    {
        ReadOnlySpan<float> fields =
            [b.X, b.Y, b.Angle, b.HalfWidth, b.HalfHeight, b.Vx, b.Vy, b.Spin, b.Density, b.Friction, b.Bounce];
        for (var i = 0; i < fields.Length; i++) PutF32(d, i * 4, fields[i]);
    }

    private static Body TakeBody(ReadOnlySpan<byte> s) => new(F32(s, 0), F32(s, 4), F32(s, 8), F32(s, 12), F32(s, 16),
        F32(s, 20), F32(s, 24), F32(s, 28), F32(s, 32), F32(s, 36), F32(s, 40));

    // ---- Clusters that share gravity. All arrays are padded to a multiple of NodeChunk. ----

    public static int EncodeNodeLoad(float gravity, float softening, ReadOnlySpan<float> mass, ref byte[] buffer)
    {
        var size = NodeHeaderSize + mass.Length * 4;
        if (buffer.Length < size) buffer = new byte[size];
        PutU32(buffer, 0, (uint)mass.Length);
        PutF32(buffer, 4, gravity);
        PutF32(buffer, 8, softening);
        PutU32(buffer, 12, 0);
        PutFloats(buffer, NodeHeaderSize, mass);
        return size;
    }

    public static (float Gravity, float Softening, float[] Mass) DecodeNodeLoad(ReadOnlySpan<byte> s)
    {
        Expect(s.Length >= NodeHeaderSize, "NODE_LOAD");
        var count = U32(s, 0);
        Expect(count is > 0 and <= MostParticles && count % NodeChunk == 0 && s.Length == NodeHeaderSize + count * 4, "NODE_LOAD");
        var mass = new float[count];
        TakeFloats(s, NodeHeaderSize, mass);
        return (F32(s, 4), F32(s, 8), mass);
    }

    public static int EncodeAccelerate(
        int from, int to, uint sequence, ReadOnlySpan<float> x, ReadOnlySpan<float> y, ref byte[] buffer)
    {
        var size = NodeHeaderSize + x.Length * 8;
        if (buffer.Length < size) buffer = new byte[size];
        PutU32(buffer, 0, (uint)from);
        PutU32(buffer, 4, (uint)to);
        PutU32(buffer, 8, sequence);
        PutU32(buffer, 12, 0);
        PutFloats(buffer, NodeHeaderSize, x);
        PutFloats(buffer, NodeHeaderSize + x.Length * 4, y);
        return size;
    }

    public static (int From, int To, uint Sequence) DecodeAccelerate(ReadOnlySpan<byte> s, Span<float> x, Span<float> y)
    {
        Expect(s.Length == NodeHeaderSize + x.Length * 8, "ACCELERATE");
        uint from = U32(s, 0), to = U32(s, 4);
        Expect(from <= to && to <= x.Length && from % NodeChunk == 0 && to % NodeChunk == 0, "ACCELERATE");
        TakeFloats(s, NodeHeaderSize, x);
        TakeFloats(s, NodeHeaderSize + x.Length * 4, y);
        return ((int)from, (int)to, U32(s, 8));
    }

    public static int EncodeAccelerations(
        int from, int to, uint sequence, uint computeUs, ReadOnlySpan<float> ax, ReadOnlySpan<float> ay, ref byte[] buffer)
    {
        var size = NodeHeaderSize + ax.Length * 8;
        if (buffer.Length < size) buffer = new byte[size];
        PutU32(buffer, 0, (uint)from);
        PutU32(buffer, 4, (uint)to);
        PutU32(buffer, 8, sequence);
        PutU32(buffer, 12, computeUs);
        PutFloats(buffer, NodeHeaderSize, ax);
        PutFloats(buffer, NodeHeaderSize + ax.Length * 4, ay);
        return size;
    }

    /// <summary>Checks that this is the answer that was asked for. Returns the time it took to compute.</summary>
    public static uint DecodeAccelerations(
        ReadOnlySpan<byte> s, int from, int to, uint sequence, Span<float> ax, Span<float> ay)
    {
        Expect(s.Length == NodeHeaderSize + (to - from) * 8 && U32(s, 0) == from && U32(s, 4) == to && U32(s, 8) == sequence,
            "ACCELERATIONS");
        TakeFloats(s, NodeHeaderSize, ax);
        TakeFloats(s, NodeHeaderSize + ax.Length * 4, ay);
        return U32(s, 12);
    }

    private static void PutFloats(Span<byte> d, int at, ReadOnlySpan<float> v) =>
        SwapFloats(MemoryMarshal.AsBytes(v), d.Slice(at, v.Length * 4));

    private static void TakeFloats(ReadOnlySpan<byte> s, int at, Span<float> v) =>
        SwapFloats(s.Slice(at, v.Length * 4), MemoryMarshal.AsBytes(v));

    private static void SwapFloats(ReadOnlySpan<byte> from, Span<byte> to)
    {
        if (BitConverter.IsLittleEndian)
            BinaryPrimitives.ReverseEndianness(MemoryMarshal.Cast<byte, uint>(from), MemoryMarshal.Cast<byte, uint>(to));
        else
            from.CopyTo(to);
    }

    private static void Expect(bool ok, string message)
    {
        if (!ok) throw new ProtocolException($"Malformed {message} message.");
    }

    private static uint U32(ReadOnlySpan<byte> s, int at) => BinaryPrimitives.ReadUInt32BigEndian(s[at..]);
    private static float F32(ReadOnlySpan<byte> s, int at) => BinaryPrimitives.ReadSingleBigEndian(s[at..]);
    private static void PutU32(Span<byte> d, int at, uint v) => BinaryPrimitives.WriteUInt32BigEndian(d[at..], v);
    private static void PutF32(Span<byte> d, int at, float v) => BinaryPrimitives.WriteSingleBigEndian(d[at..], v);
}
