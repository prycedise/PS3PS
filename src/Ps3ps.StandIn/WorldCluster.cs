using System.Diagnostics;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>
/// A world shared between this PC and other solvers. It is cut into regions from left to right, this
/// PC's first. Every machine simulates its region and a margin around it for one whole step; then
/// each thing's new state is taken from the machine whose region it was in. What happens at the outer edge of
/// a margin is wrong, but too far away to matter within a step.
/// The cuts follow the speeds of the machines, and what each has room for. As with gravity,
/// nodes that only slow the rest down are left out, and this PC takes over from a node that fails.
/// </summary>
public abstract class WorldCluster : ISimulation
{
    private protected sealed class Member(int index, NodeClient? node, IRegion region, RegionLimits limits)
    {
        public int Index = index;                   // 0 is this PC
        public readonly NodeClient? Node = node;
        public readonly IRegion Region = region;
        public readonly RegionLimits Limits = limits;
        public readonly RegionStep Step = new();
        public World? Load;                         // to send before the next step
        public double Share = 1;
        public int Owned;                           // how many moving things are in its region
        public bool IsFull;                         // it cannot take its whole share
        public long Ticks;
        public Exception? Failure;
        public readonly SemaphoreSlim Go = new(0);
        public Thread? Thread;
    }

    private const int StepsBetweenCuts = 8;         // at least
    private const double WorthCutting = 0.02;       // a difference in share
    private const double Spare = 0.95;              // how full to make a node: things move before the next cut

    private readonly WorldSettings settings;
    private readonly List<Member> members = [];     // this PC first
    private readonly NodeTrials? trials;            // about members[1..]
    private readonly CountdownEvent waiting = new(1);
    private readonly long[] frameTicks = new long[Wire.MaxWorkers];
    private readonly Action<string> log;
    private readonly bool evenly;
    private volatile bool stopping;
    private uint step;
    private int sinceCut = StepsBetweenCuts, settling;
    private float[] cuts = [], next = [];           // region i is from cuts[i] to cuts[i + 1]; next is what comes after settling
    private PointerState pointer;

    /// <summary>By item, <see cref="Stride"/> floats for each; the first is x. After is what the current step writes.</summary>
    private protected float[] State, After;

    private protected readonly World World;

    private protected int Stride { get; }
    private protected int Items { get; }
    private protected PointerState Pointer => pointer;

    /// <summary>
    /// How many steps a machine simulates things before they become its own, so that it has
    /// found out how they press on each other.
    /// </summary>
    private protected virtual int SettlingSteps => 0;

    private protected WorldCluster(World world, int items, int stride, int workers, IEnumerable<NodeClient> nodes, Action<string>? log, bool useAll, bool evenly)
    {
        World = world;
        settings = world.Settings;
        this.log = log ?? (_ => { });
        this.evenly = evenly;
        (Items, Stride) = (items, stride);
        (State, After) = (new float[items * stride], new float[items * stride]);
        members.Add(new(0, null, new LocalRegion(world.Kind, workers, items), RegionLimits.None));
        foreach (var node in nodes)
        {
            RegionLimits limits;
            try
            {
                if (!node.Info.IsRegionNode) throw new ProtocolException("It can only share gravity. Update it to share this too.");
                limits = node.GetLimits();
            }
            catch (Exception e) when (IsLoss(e))
            {
                Lost(node, e);
                continue;
            }
            var member = new Member(members.Count, node, new RemoteRegion(node, world.Kind), limits);
            member.Thread = new Thread(() => Serve(member)) { IsBackground = true, Name = $"Cluster node {node.Address}" };
            members.Add(member);
            member.Thread.Start();
        }
        if (!useAll && !evenly) trials = new(members.Count - 1);
        UncutWorld();
    }

    /// <summary>Shares a world with nodes, which stay the caller's, who should dispose of them after this.</summary>
    /// <param name="useAll">Always use every node, even if it only slows things down.</param>
    /// <param name="evenly">Give all machines the same, for checking what they do with it.</param>
    public static WorldCluster Create(World world, int workers, IEnumerable<NodeClient> nodes, Action<string>? log = null, bool useAll = false, bool evenly = false) =>
        world.Kind == WorldKind.Rigid ? new RigidCluster(world, workers, nodes, log, useAll, evenly) : new LiquidCluster(world, workers, nodes, log, useAll, evenly);

    public override string ToString() => $"{Items} {(World.Kind == WorldKind.Rigid ? "bodies" : "particles")}, {members.Count} machines";

    /// <summary>How many machines there are, this one included. Some may be left out for now.</summary>
    public int Machines => members.Count;

    /// <summary>What part of the moving things each machine had in the last step; this PC comes first.</summary>
    public double[] Shares => [.. members.Select(m => (double)m.Owned / Math.Max(1, members.Sum(o => o.Owned)))];

    /// <summary>For checking results: x, y, vx, vy and spin.</summary>
    public (float X, float Y, float Vx, float Vy, float Spin) Motion(int item)
    {
        var at = item * Stride;
        return Stride == 4 ? (State[at], State[at + 1], State[at + 2], State[at + 3], 0)
            : (State[at], State[at + 1], State[at + 4], State[at + 5], State[at + 6]);
    }

    private static bool IsLoss(Exception e) => e is IOException or ProtocolException or ObjectDisposedException;

    private void Lost(NodeClient node, Exception e)
    {
        node.Dispose();
        log($"Lost {node.Info.Name} at {node.Address}: {e.Message}");
    }

    public void SetPointer(PointerState to)
    {
        if (!to.Down) Release();
        else if (!pointer.Down) Grab(to.X, to.Y);
        pointer = to;
    }

    // ---- What differs between liquid and rigid bodies ----

    private protected abstract void Grab(float x, float y);
    private protected abstract void Release();

    /// <summary>The x of moving things, in any order, for finding where to cut. It may skip some.</summary>
    private protected abstract void Sample(List<float> x);

    /// <summary>
    /// Decides what a machine simulates if its region is from..to, and soon will be soonFrom..soonTo.
    /// Returns false if that is more than this part of its limits.
    /// </summary>
    private protected abstract bool Select(Member m, float from, float to, float soonFrom, float soonTo, double limit);

    /// <summary>Makes the last selection the next step: everything but the state. Counts what the machine owns.</summary>
    private protected abstract void Commit(Member m);

    /// <summary>Copies the state in, and what the machine owns of the answer out to <see cref="After"/>.</summary>
    private protected abstract void Pack(Member m);
    private protected abstract void Unpack(Member m);

    /// <summary>All machines are done, and this one had what the mouse holds.</summary>
    private protected virtual void Finish(IEnumerable<Member> worked) { }

    /// <summary>Whether something with its middle at x belongs to the machine in this step.</summary>
    private protected bool IsMine(Member m, float x) => IsIn(x, cuts[m.Index], cuts[m.Index + 1], m);

    private protected static bool IsIn(float x, float from, float to, Member m) =>
        (x >= from && x < to) || (m.Index == 0 && !float.IsFinite(x));

    // ---- Steps ----

    private void Serve(Member m)
    {
        while (true)
        {
            m.Go.Wait();
            if (stopping) return;
            Work(m);
            waiting.Signal();
        }
    }

    private void Work(Member m)
    {
        var start = Stopwatch.GetTimestamp();
        try
        {
            Pack(m);
            if (m.Load is not null) m.Region.Load(m.Load);
            m.Load = null;
            m.Region.Step(m.Step);
            Unpack(m);
        }
        catch (Exception e) when (m.Node is not null && IsLoss(e)) { m.Failure = e; }
        m.Ticks = Stopwatch.GetTimestamp() - start;
    }

    private void Step()
    {
        var began = Stopwatch.GetTimestamp();
        if (settling > 0 && --settling == 0) cuts = next;
        var full = !SelectAll(1);
        if (full || (settling == 0 && ++sinceCut >= StepsBetweenCuts && WantsCutting()))
        {
            Cut(atOnce: full || step == 0);
            if (!SelectAll(1))
            {
                settling = 0;
                cuts = next;
                if (!SelectAll(1)) // cannot happen, as a cut leaves room; but this PC can always take everything
                {
                    UncutWorld();
                    SelectAll(1);
                }
            }
        }

        foreach (var m in members) (m.Ticks, m.Step.ComputeUs) = (0, 0);
        foreach (var m in members) Commit(m);
        var working = members.Where(m => m.Step.Count > 0).ToArray();
        var nodes = working.Where(m => m.Node is not null).ToArray();
        waiting.Reset(nodes.Length + 1);
        foreach (var m in nodes) m.Go.Release();
        if (members[0].Step.Count > 0) Work(members[0]);
        waiting.Signal();
        waiting.Wait();

        for (var i = 0; i < members.Count && i < frameTicks.Length; i++) frameTicks[i] += members[i].Ticks;
        var failed = nodes.Where(m => m.Failure is not null).ToArray();
        if (failed.Length > 0)
        {
            foreach (var m in failed)
            {
                Lost(m.Node!, m.Failure!);
                trials?.Remove(m.Index - 1);
                members.Remove(m);
                for (var i = 0; i < members.Count; i++) members[i].Index = i;
            }
            // Do this step again without nodes, and then start over with the ones that are left.
            UncutWorld();
            SelectAll(1);
            foreach (var m in members) Commit(m);
            Work(members[0]);
            working = [members[0]];
        }
        Finish(working);
        (State, After) = (After, State);
        step++;
        if (failed.Length > 0 || settling > 0) return;

        if (!evenly) Rebalance();
        var changed = trials?.Record(Stopwatch.GetTimestamp() - began) ?? -1;
        if (changed < 0) return;
        var node = members[changed + 1].Node!;
        log($"{node.Info.Name} at {node.Address} {(trials!.TakesPart(changed) ? "speeds this scene up: using it" : "slows this scene down: leaving it out")}");
    }

    private bool TakesPart(Member m) => m.Index == 0 || trials is null || trials.TakesPart(m.Index - 1);

    private bool SelectAll(double limit)
    {
        var after = settling > 0 ? next : cuts;
        return members.TrueForAll(m => Select(m, cuts[m.Index], cuts[m.Index + 1], after[m.Index], after[m.Index + 1], limit));
    }

    /// <summary>Everything to this PC.</summary>
    private void UncutWorld()
    {
        cuts = new float[members.Count + 1];
        Array.Fill(cuts, float.PositiveInfinity);
        cuts[0] = float.NegativeInfinity;
        settling = 0;
        sinceCut = StepsBetweenCuts;
    }

    private bool WantsCutting()
    {
        double owned = Math.Max(1, members.Sum(m => m.Owned)), shares = members.Where(TakesPart).Sum(m => m.Share);
        // While a node is full, the others cannot have their shares either. See now and then if it has room again.
        if (members.Exists(m => m.IsFull) && sinceCut < 8 * StepsBetweenCuts) return members.Exists(m => !TakesPart(m) && m.Owned > 0);
        return members.Exists(m => TakesPart(m) ? Math.Abs(m.Owned / owned - m.Share / shares) > WorthCutting : m.Owned > 0);
    }

    /// <summary>Finds new places to cut, so that each machine gets its share, or as much of it as it has room for.</summary>
    private void Cut(bool atOnce)
    {
        var x = new List<float>();
        Sample(x);
        x.RemoveAll(v => !float.IsFinite(v));
        x.Sort();
        float At(double part) => x.Count == 0 || part >= 1 ? float.PositiveInfinity
            : part <= 0 ? float.NegativeInfinity : x[Math.Min(x.Count - 1, (int)(part * x.Count))];

        next = new float[members.Count + 1];
        next[0] = float.NegativeInfinity;
        next[^1] = float.PositiveInfinity;
        var total = members.Where(TakesPart).Sum(m => m.Share);
        double end = 1;
        for (var i = members.Count - 1; i > 0; i--)
        {
            var m = members[i];
            m.IsFull = false;
            var share = TakesPart(m) ? m.Share / total : 0;
            next[i] = next[i + 1];
            for (var tries = 0; tries < 40 && share * x.Count >= 1; tries++, share *= 0.9)
            {
                var from = At(end - share);
                if (!Select(m, from, next[i + 1], from, next[i + 1], Spare))
                {
                    m.IsFull = true;
                    continue;
                }
                next[i] = from;
                end -= share;
                break;
            }
        }
        sinceCut = 0;
        settling = atOnce ? 0 : SettlingSteps;
        if (settling == 0) cuts = next;
    }

    /// <summary>Moves the shares towards the point where all machines finish together.</summary>
    private void Rebalance()
    {
        // Those that did nothing keep their share for when they are back.
        var active = members.Where(m => TakesPart(m) && m.Ticks > 0 && m.Owned > 0).ToArray();
        var total = active.Sum(m => m.Share);
        var speeds = active.Sum(m => (double)m.Owned / m.Ticks);
        foreach (var m in active)
            m.Share = Math.Max(total / 200, m.Share + 0.2 * (m.Owned / (double)m.Ticks / speeds * total - m.Share));
    }

    /// <summary>In a cluster, a frame's workers are the machines.</summary>
    public void ComputeFrame(Frame frame)
    {
        Array.Clear(frameTicks);
        var start = Stopwatch.GetTimestamp();
        long solving = 0;
        for (var i = 0; i < settings.StepsPerFrame; i++)
        {
            Step();
            solving += members.Max(m => (long)m.Step.ComputeUs);
        }
        frame.ComputeUs = Microseconds(Stopwatch.GetTimestamp() - start);
        frame.IntegrateUs = (uint)Math.Min(solving, frame.ComputeUs);
        frame.ForceUs = frame.ComputeUs - frame.IntegrateUs; // dividing the work and sending it around
        frame.Workers = Math.Min(members.Count, Wire.MaxWorkers);
        for (var i = 0; i < Wire.MaxWorkers; i++) frame.WorkerUs[i] = i < frame.Workers ? Microseconds(frameTicks[i]) : 0;

        frame.Step = step;
        frame.Time = step * settings.TimeStep;
        frame.Count = Items;
        frame.Stride = Stride == 4 ? 2 : 4;
        if (frame.Positions.Length < Items * frame.Stride) frame.Positions = new float[Items * frame.Stride];
        for (var i = 0; i < Items; i++) State.AsSpan(i * Stride, frame.Stride).CopyTo(frame.Positions.AsSpan(i * frame.Stride));
    }

    private static uint Microseconds(long ticks) => (uint)(ticks * 1_000_000 / Stopwatch.Frequency);

    public void Dispose()
    {
        stopping = true;
        foreach (var m in members)
        {
            m.Go.Release();
            m.Thread?.Join();
            m.Region.Dispose();
        }
    }
}