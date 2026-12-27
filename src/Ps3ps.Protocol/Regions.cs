using System.Runtime.InteropServices;

namespace Ps3ps.Protocol;

/// <summary>The most that a node of a cluster can take of a world, its part and what is around it.</summary>
/// <param name="GroupSize">Particles in one group.</param>
/// <param name="GroupPlaces">Particles in all groups, with each group rounded up to <see cref="PlaceUnit"/>.</param>
public sealed record RegionLimits(
    int Particles, int Obstacles, int Bodies, int Groups, int GroupSize, int GroupPlaces, int Ropes)
{
    public const int PlaceUnit = 8;

    public static readonly RegionLimits None = new(
        int.MaxValue, int.MaxValue, int.MaxValue, int.MaxValue, int.MaxValue, int.MaxValue, int.MaxValue);
}

/// <summary>
/// One step of a part of a world: what a machine of a cluster gets, and in the same place, its answer.
/// Instances are reused, so arrays may be longer than what counts.
/// </summary>
public sealed class RegionStep
{
    /// <summary>
    /// Floats per item. A particle is x, y, vx, vy. For bodies, x, y, angle, 0 of all of them come
    /// first, and then vx, vy, spin, and 1 if the body is to be held still for this step, or 0.
    /// </summary>
    public const int ParticleFloats = 4, BodyFloats = 8;

    /// <summary>Particles, first the liquid and then the groups; or bodies.</summary>
    public int Count;

    /// <summary>Of the liquid, only this many are wanted back. Groups and bodies come back whole.</summary>
    public int Liquid, LiquidWanted;

    public float[] State = [];

    /// <summary>Bodies that take the place of others from this step on.</summary>
    public readonly List<(int Slot, Body Body)> Changes = [];

    /// <summary>What the mouse holds: a body, or a particle counted from the first group on; -1 if nothing.</summary>
    public int Held = -1;

    /// <summary>For a body: where it is held, in its own frame, and the impulse of the last step.</summary>
    public float HeldX, HeldY, ImpulseX, ImpulseY;

    public PointerState Pointer;

    /// <summary>In the answer: how long it took to compute.</summary>
    public uint ComputeUs;

    public Span<float> Need(int floats)
    {
        if (State.Length < floats) State = new float[floats + floats / 4];
        return State.AsSpan(0, floats);
    }
}

public static partial class Wire
{
    public const int LimitsSize = 32, StepHeaderSize = 64, StateHeaderSize = 32;

    public static byte[] EncodeLimits(RegionLimits l)
    {
        var d = new byte[LimitsSize];
        int[] fields = [l.Particles, l.Obstacles, l.Bodies, l.Groups, l.GroupSize, l.GroupPlaces, l.Ropes];
        for (var i = 0; i < fields.Length; i++) PutU32(d, i * 4, (uint)fields[i]);
        return d;
    }

    public static RegionLimits DecodeLimits(ReadOnlySpan<byte> s)
    {
        Expect(s.Length == LimitsSize, "NODE_LIMITS");
        var f = new int[7];
        for (var i = 0; i < f.Length; i++) f[i] = (int)Math.Min(U32(s, i * 4), int.MaxValue);
        return new(f[0], f[1], f[2], f[3], f[4], f[5], f[6]);
    }

    public static int EncodeStep(RegionStep step, WorldKind kind, uint sequence, ref byte[] buffer)
    {
        var floats = step.Count * (kind == WorldKind.Rigid ? RegionStep.BodyFloats : RegionStep.ParticleFloats);
        var size = StepHeaderSize + step.Changes.Count * BodySize + floats * 4;
        if (buffer.Length < size) buffer = new byte[size + size / 4];
        var d = buffer.AsSpan(0, size);
        d[..StepHeaderSize].Clear();
        PutU32(d, 0, sequence);
        PutU32(d, 4, (uint)step.Count);
        PutU32(d, 8, (uint)step.Liquid);
        PutU32(d, 12, (uint)step.LiquidWanted);
        PutU32(d, 16, (uint)step.Changes.Count);
        PutU32(d, 20, unchecked((uint)step.Held));
        PutF32(d, 24, step.HeldX);
        PutF32(d, 28, step.HeldY);
        PutF32(d, 32, step.ImpulseX);
        PutF32(d, 36, step.ImpulseY);
        PutU32(d, 40, step.Pointer.Down ? 1u : 0);
        PutF32(d, 44, step.Pointer.X);
        PutF32(d, 48, step.Pointer.Y);
        var at = StepHeaderSize;
        foreach (var (slot, body) in step.Changes)
        {
            PutBody(d[at..], body);
            PutU32(d, at + 44, (uint)slot);
            at += BodySize;
        }
        PutFloats(d, at, step.State.AsSpan(0, floats));
        return size;
    }

    /// <summary>Returns the sequence number.</summary>
    public static uint DecodeStep(ReadOnlySpan<byte> s, WorldKind kind, RegionStep step)
    {
        Expect(s.Length >= StepHeaderSize, "NODE_STEP");
        uint count = U32(s, 4), liquid = U32(s, 8), wanted = U32(s, 12), changes = U32(s, 16);
        var each = kind == WorldKind.Rigid ? RegionStep.BodyFloats : RegionStep.ParticleFloats;
        Expect(count <= MostParticles && changes <= MostBodies && liquid <= count && wanted <= liquid &&
            s.Length == StepHeaderSize + (long)changes * BodySize + (long)count * each * 4, "NODE_STEP");
        (step.Count, step.Liquid, step.LiquidWanted) = ((int)count, (int)liquid, (int)wanted);
        step.Held = unchecked((int)U32(s, 20));
        (step.HeldX, step.HeldY, step.ImpulseX, step.ImpulseY) = (F32(s, 24), F32(s, 28), F32(s, 32), F32(s, 36));
        step.Pointer = new(U32(s, 40) != 0, F32(s, 44), F32(s, 48));
        step.Changes.Clear();
        var at = StepHeaderSize;
        for (var i = 0; i < changes; i++, at += BodySize)
            step.Changes.Add((unchecked((int)U32(s, at + 44)), TakeBody(s[at..])));
        TakeFloats(s, at, step.Need((int)count * each));
        return U32(s, 0);
    }

    public static int EncodeState(RegionStep step, WorldKind kind, uint sequence, ref byte[] buffer)
    {
        var skipped = step.Liquid - step.LiquidWanted;
        var count = step.Count - skipped;
        var size = StateHeaderSize + count * 4 * (kind == WorldKind.Rigid ? RegionStep.BodyFloats : RegionStep.ParticleFloats);
        if (buffer.Length < size) buffer = new byte[size + size / 4];
        var d = buffer.AsSpan(0, size);
        d[..StateHeaderSize].Clear();
        PutU32(d, 0, sequence);
        PutU32(d, 4, (uint)count);
        PutU32(d, 8, step.ComputeUs);
        PutF32(d, 12, step.ImpulseX);
        PutF32(d, 16, step.ImpulseY);
        if (kind == WorldKind.Rigid)
        {
            PutFloats(d, StateHeaderSize, step.State.AsSpan(0, count * RegionStep.BodyFloats));
            return size;
        }
        PutFloats(d, StateHeaderSize, step.State.AsSpan(0, step.LiquidWanted * 4));
        PutFloats(d, StateHeaderSize + step.LiquidWanted * 16, step.State.AsSpan(step.Liquid * 4, (step.Count - step.Liquid) * 4));
        return size;
    }

    /// <summary>Checks that this is the answer to the step, and puts it in its place.</summary>
    public static void DecodeState(ReadOnlySpan<byte> s, WorldKind kind, uint sequence, RegionStep step)
    {
        var count = step.Count - step.Liquid + step.LiquidWanted;
        var each = kind == WorldKind.Rigid ? RegionStep.BodyFloats : RegionStep.ParticleFloats;
        Expect(s.Length == StateHeaderSize + (long)count * each * 4 && U32(s, 0) == sequence && U32(s, 4) == count, "NODE_STATE");
        step.ComputeUs = U32(s, 8);
        (step.ImpulseX, step.ImpulseY) = (F32(s, 12), F32(s, 16));
        if (kind == WorldKind.Rigid)
        {
            TakeFloats(s, StateHeaderSize, step.State.AsSpan(0, count * each));
            return;
        }
        TakeFloats(s, StateHeaderSize, step.State.AsSpan(0, step.LiquidWanted * 4));
        TakeFloats(s, StateHeaderSize + step.LiquidWanted * 16, step.State.AsSpan(step.Liquid * 4, (step.Count - step.Liquid) * 4));
    }
}
