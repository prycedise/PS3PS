namespace Ps3ps.StandIn;

/// <summary>
/// Decides which nodes of a cluster take part. Sending the positions around takes time too, so in a
/// small scene a node can cost more than it brings. Now and then this has the cluster do a few steps
/// with one node more or less, and keeps the change if that was clearly faster.
/// </summary>
public sealed class NodeTrials(int nodes)
{
    /// <summary>Steps of a trial that are not counted, while the shares settle.</summary>
    private const int Warmup = 8;
    private const int Measured = 8;
    /// <summary>Steps between trials; doubled whenever a trial shows that all is well.</summary>
    private const int ShortestWait = 40, LongestWait = 2560;
    /// <summary>Times vary, so a change has to be worth this much.</summary>
    private const double Needed = 0.95;

    private readonly List<bool> takesPart = [.. Enumerable.Repeat(true, nodes)];
    private readonly long[] recent = new long[Measured];
    private long before;
    private int trying = -1, next, steps, wait = ShortestWait;

    public bool TakesPart(int node) => takesPart[node];

    /// <summary>
    /// Takes how long a step took with the nodes that <see cref="TakesPart"/> named, and may change
    /// them for the next step. Returns the node about which it has changed its mind, or -1.
    /// </summary>
    public int Record(long ticks)
    {
        if (takesPart.Count == 0) return -1;
        recent[steps++ % Measured] = ticks;
        if (trying < 0)
        {
            if (steps < wait) return -1;
            before = Median();
            trying = next % takesPart.Count;
            next = trying + 1;
            takesPart[trying] = !takesPart[trying];
            steps = 0;
            return -1;
        }

        if (steps < Warmup + Measured) return -1;
        var node = trying;
        var better = Median() < before * Needed;
        if (!better) takesPart[node] = !takesPart[node];
        wait = better ? ShortestWait : Math.Min(wait * 2, LongestWait);
        trying = -1;
        steps = 0;
        return better ? node : -1;
    }

    /// <summary>Forgets a node that was lost. The ones after it move up.</summary>
    public void Remove(int node)
    {
        if (trying >= 0 && trying != node) takesPart[trying] = !takesPart[trying]; // that trial is void
        takesPart.RemoveAt(node);
        trying = -1;
        next = steps = 0;
        wait = ShortestWait;
    }

    private long Median()
    {
        var sorted = recent.Order().ToArray();
        return (sorted[Measured / 2 - 1] + sorted[Measured / 2]) / 2;
    }
}
