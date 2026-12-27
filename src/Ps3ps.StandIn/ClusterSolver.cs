using System.Diagnostics;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>
/// Gravity shared between this PC and other solvers. This PC moves the particles; every machine,
/// this one included, works out the accelerations of its share of them. Shares follow the speed
/// of each machine. When a node fails, this PC takes over its share and carries on without it.
/// </summary>
public sealed class ClusterSolver : GravitySolver
{
    /// <summary>One machine and its share, in chunks of <see cref="Wire.NodeChunk"/> particles.</summary>
    private sealed class Member(NodeClient? node)
    {
        public readonly NodeClient? Node = node; // null for this PC
        public double Share;
        public int From, To;
        public long Ticks;
        public Exception? Failure;
        public readonly SemaphoreSlim Go = new(0);
        public Thread? Thread;
    }

    private readonly List<Member> members = [];
    private readonly CountdownEvent waiting = new(1);
    private readonly int chunks;
    private readonly long[] frameTicks = new long[Wire.MaxWorkers];
    private readonly Action<string> log;
    private volatile bool stopping;

    /// <summary>The nodes stay the caller's, who should dispose of them after this.</summary>
    public ClusterSolver(Scene scene, int workers, IEnumerable<NodeClient> nodes, Action<string>? log = null)
        : base(scene, workers, Wire.NodeChunk)
    {
        this.log = log ?? (_ => { });
        chunks = Padded / Wire.NodeChunk;
        members.Add(new(null));
        foreach (var node in nodes)
        {
            try { node.Load(scene.Settings.Gravity, scene.Settings.Softening, Mass); }
            catch (Exception e) when (IsLoss(e))
            {
                Lost(node, e);
                continue;
            }
            var member = new Member(node);
            member.Thread = new Thread(() => Serve(member)) { IsBackground = true, Name = $"Cluster node {node.Address}" };
            members.Add(member);
            member.Thread.Start();
        }
        foreach (var m in members) m.Share = 1;
    }

    public override string ToString() => $"{base.ToString()}, {members.Count} machines";

    /// <summary>How many machines are taking part, this one included.</summary>
    public int Machines => members.Count;

    /// <summary>What part of the particles each machine has; this PC comes first.</summary>
    public double[] Shares => [.. members.Select(m => (double)(m.To - m.From) / Padded)];

    private static bool IsLoss(Exception e) => e is IOException or ProtocolException or ObjectDisposedException;

    private void Lost(NodeClient node, Exception e)
    {
        node.Dispose();
        log($"Lost {node.Info.Name} at {node.Address}: {e.Message}");
    }

    private void Serve(Member m)
    {
        while (true)
        {
            m.Go.Wait();
            if (stopping) return;
            var start = Stopwatch.GetTimestamp();
            try
            {
                m.Node!.Accelerate(m.From, m.To, X, Y, Ax.AsSpan(m.From, m.To - m.From), Ay.AsSpan(m.From, m.To - m.From));
            }
            catch (Exception e) when (IsLoss(e)) { m.Failure = e; }
            m.Ticks = Stopwatch.GetTimestamp() - start;
            waiting.Signal();
        }
    }

    protected override void ComputeForces()
    {
        Divide();
        var nodes = members.Where(m => m.Node is not null && m.To > m.From).ToArray();
        waiting.Reset(nodes.Length + 1);
        foreach (var m in nodes) m.Go.Release();

        var own = members[0];
        var start = Stopwatch.GetTimestamp();
        if (own.To > own.From) Accelerate(own.From, own.To);
        own.Ticks = Stopwatch.GetTimestamp() - start;
        waiting.Signal();
        waiting.Wait();

        for (var i = 0; i < members.Count && i < frameTicks.Length; i++) frameTicks[i] += members[i].Ticks;
        foreach (var m in nodes.Where(m => m.Failure is not null))
        {
            Lost(m.Node!, m.Failure!);
            members.Remove(m);
            Accelerate(m.From, m.To);
        }
        Rebalance();
    }

    private void Divide()
    {
        var total = members.Sum(m => m.Share);
        double sum = 0;
        var from = 0;
        foreach (var m in members)
        {
            sum += m.Share;
            var to = m == members[^1] ? chunks : (int)Math.Round(sum / total * chunks);
            (m.From, m.To) = (from * Wire.NodeChunk, to * Wire.NodeChunk);
            from = to;
        }
    }

    /// <summary>Moves the shares towards the point where all machines finish together.</summary>
    private void Rebalance()
    {
        var total = members.Sum(m => m.Share);
        foreach (var m in members)
        {
            m.Share /= total;
            if (m.To > m.From && m.Ticks > 0)
            {
                var speed = (double)(m.To - m.From) / Padded / m.Ticks;
                var fair = speed / members.Where(o => o.To > o.From && o.Ticks > 0).Sum(o => (double)(o.To - o.From) / Padded / o.Ticks);
                m.Share += 0.2 * (fair - m.Share);
            }
            // Always enough for one chunk, or we would never hear of a machine getting faster.
            m.Share = Math.Max(m.Share, 1.0 / chunks);
        }
    }

    /// <summary>In a cluster, a frame's workers are the machines.</summary>
    public override void ComputeFrame(Frame frame)
    {
        Array.Clear(frameTicks);
        base.ComputeFrame(frame);
        frame.Workers = Math.Min(members.Count, Wire.MaxWorkers);
        for (var i = 0; i < Wire.MaxWorkers; i++)
            frame.WorkerUs[i] = i < frame.Workers ? (uint)(frameTicks[i] * 1_000_000 / Stopwatch.Frequency) : 0;
    }

    public override void Dispose()
    {
        stopping = true;
        foreach (var m in members)
        {
            m.Go.Release();
            m.Thread?.Join();
        }
        base.Dispose();
    }
}
