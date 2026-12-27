using System.Diagnostics;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>One machine of a cluster that shares a world, or this PC as a node of one.</summary>
internal interface IRegion : IDisposable
{
    /// <summary>See <see cref="NodeClient.Load(World)"/>.</summary>
    void Load(World world);

    /// <summary>Goes one step on from the state it is given, and puts the new state in its place.</summary>
    void Step(RegionStep step);
}

internal sealed class RemoteRegion(NodeClient node, WorldKind kind) : IRegion
{
    public void Load(World world) => node.Load(world);
    public void Step(RegionStep step) => node.Step(kind, step);
    public void Dispose() { }
}

/// <param name="room">Particles or bodies to have room for from the start.</param>
internal sealed class LocalRegion(WorldKind kind, int workers, int room = 0) : IRegion
{
    private RigidSolver? rigid;
    private LiquidSolver? liquid;
    private World? world;

    public void Load(World next)
    {
        var settings = next.Settings with { StepsPerFrame = 1 };
        next = next with { Settings = settings };
        if (kind == WorldKind.Rigid)
        {
            rigid?.Dispose();
            rigid = new(next, workers);
        }
        else if (liquid is null || world!.Settings != settings || liquid.Capacity < next.Particles.Length)
        {
            Renew(next, Math.Max(room, next.Particles.Length));
        }
        else
        {
            liquid.Load(next);
        }
        world = next;
    }

    private void Renew(World next, int capacity)
    {
        liquid?.Dispose();
        liquid = new(next.Settings, capacity, workers);
        liquid.Load(next);
    }

    /// <summary>What is wrong with a step, or null. Those of other machines have to be checked.</summary>
    public string? Problem(RegionStep step)
    {
        if (world is null) return "NODE_STEP without a world.";
        var (count, holdable) = kind == WorldKind.Rigid ? (world.Bodies.Length, step.Count) : (step.Liquid + world.Particles.Length, world.Particles.Length);
        if (kind == WorldKind.Rigid ? step.Count > count : step.Count != count || step.Changes.Count > 0) return "The step does not match the world.";
        if (step.Held >= holdable || step.Changes.Exists(c => c.Slot < 0 || c.Slot >= world.Bodies.Length)) return "The step does not match the world.";
        return null;
    }

    public void Step(RegionStep step)
    {
        var start = Stopwatch.GetTimestamp();
        if (rigid is not null) rigid.Advance(step);
        else
        {
            if (step.Count > liquid!.Capacity) Renew(world!, step.Count * 5 / 4);
            liquid.Advance(step);
        }
        step.ComputeUs = (uint)((Stopwatch.GetTimestamp() - start) * 1_000_000 / Stopwatch.Frequency);
    }

    public void Dispose()
    {
        rigid?.Dispose();
        liquid?.Dispose();
    }
}