using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>
/// Liquid and the bodies in it shared between machines. Nothing but positions and velocities matters
/// from step to step, so a machine gets a fresh selection each time. Bodies are never cut: each belongs
/// to one machine as a whole, along with everything that a rope ties it to.
/// </summary>
internal sealed class LiquidCluster : WorldCluster
{
    /// <summary>
    /// How far a machine looks beyond its region, in particle spacings. Liquid flows out at the edge of what it
    /// is given, and every substep carries the loss of pressure about 6 spacings further in. After many
    /// short substeps it fades before it gets as far.
    /// </summary>
    internal static float Margin(int substeps) => MathF.Min(72, 6 + 6 * substeps);

    /// <summary>How long before they matter a machine is told about bodies, in particle spacings.</summary>
    private const float Early = 12;

    /// <summary>Bodies that are tied together.</summary>
    private sealed class Unit
    {
        public readonly List<int> Groups = [];
        public readonly HashSet<int> Pins = [];     // the fixed bodies that hold its ropes
        public float From, To, Middle;
    }

    private sealed class Part
    {
        public int[] Rows = [];                     // the item of each particle of the step
        public int Liquid, LiquidWanted, Bodies;    // counts of particles; Bodies is those of the wanted units
        public float From, To;                      // what the machine looks at
        public bool IsWorking;
        public bool[] Wanted = [], Loaded = [];     // units
        public float LoadedFrom = float.PositiveInfinity, LoadedTo = float.NegativeInfinity; // where it knows the fixed bodies
        public readonly List<int> LoadedGroups = [];
    }

    private readonly Group[] groups;
    private readonly int liquid;                    // how many of the particles
    private readonly Unit[] units;
    private readonly float margin, early;
    private readonly (float From, float To)[] obstacles;
    private readonly bool[] pinned = [];
    private readonly Dictionary<Member, Part> partOf = [];
    private int held = -1;                          // a particle

    public LiquidCluster(World world, int workers, IEnumerable<NodeClient> nodes, Action<string>? log, bool useAll, bool evenly)
        : base(world, world.Particles.Length, RegionStep.ParticleFloats, workers, nodes, log, useAll, evenly)
    {
        groups = world.Groups;
        liquid = groups.Length > 0 ? groups[0].First : Items;
        margin = Margin(world.Settings.Substeps) * world.Settings.Spacing;
        early = Early * world.Settings.Spacing;
        obstacles = [.. world.Bodies.Select(b =>
        {
            var r = b.IsCircle ? b.HalfWidth : MathF.Sqrt(b.HalfWidth * b.HalfWidth + b.HalfHeight * b.HalfHeight);
            return (b.X - r, b.X + r);
        })];
        for (var i = 0; i < Items; i++)
        {
            var p = world.Particles[i];
            float[] state = [p.X, p.Y, p.Vx, p.Vy];
            state.CopyTo(State, i * Stride);
        }
        if (groups.Length == 0)
        {
            units = [];
            return;
        }
        using var solver = new LiquidSolver(PartOf(Enumerable.Range(0, groups.Length), world.Bodies), 1);
        var (tiedTo, isPinned) = solver.Ties;
        pinned = isPinned;
        units = FindUnits(tiedTo);
        Measure();
    }

    /// <summary>These groups with their particles where they were at first, and nothing else that moves.</summary>
    private World PartOf(IEnumerable<int> which, Body[] fixedBodies)
    {
        var particles = new List<Particle>();
        var moved = new List<Group>();
        foreach (var g in which.Select(i => groups[i]))
        {
            moved.Add(g with { First = particles.Count });
            particles.AddRange(World.Particles.AsSpan(g.First, g.Count));
        }
        return World with
        {
            Settings = World.Settings with { StepsPerFrame = 1 }, Bodies = fixedBodies, Particles = [.. particles], Groups = [.. moved],
        };
    }

    private Unit[] FindUnits(int[][] tiedTo)
    {
        var leader = Enumerable.Range(0, groups.Length).ToArray();
        int Find(int g) => leader[g] == g ? g : leader[g] = Find(leader[g]);
        for (var g = 0; g < groups.Length; g++) foreach (var other in tiedTo[g]) leader[Find(g)] = Find(other);
        var found = new Dictionary<int, Unit>();
        for (var g = 0; g < groups.Length; g++)
        {
            if (!found.TryGetValue(Find(g), out var unit)) found[Find(g)] = unit = new();
            unit.Groups.Add(g);
            for (var i = groups[g].First; i < groups[g].First + groups[g].Count; i++)
            {
                if (!pinned[i - liquid]) continue;
                for (var b = 0; b < World.Bodies.Length; b++)
                    if (World.Bodies[b].Distance(World.Particles[i].X, World.Particles[i].Y) < 0) unit.Pins.Add(b);
            }
        }
        return [.. found.Values];
    }

    private void Measure()
    {
        foreach (var unit in units)
        {
            (unit.From, unit.To) = (float.PositiveInfinity, float.NegativeInfinity);
            foreach (var g in unit.Groups)
            {
                for (var i = groups[g].First; i < groups[g].First + groups[g].Count; i++)
                    (unit.From, unit.To) = (MathF.Min(unit.From, State[i * Stride]), MathF.Max(unit.To, State[i * Stride]));
            }
            unit.Middle = (unit.From + unit.To) / 2;
        }
    }

    private protected override void Grab(float x, float y)
    {
        var nearest = 2.25f * World.Settings.Spacing * World.Settings.Spacing;
        for (var i = liquid; i < Items; i++)
        {
            float dx = State[i * Stride] - x, dy = State[i * Stride + 1] - y;
            if (!pinned[i - liquid] && dx * dx + dy * dy < nearest) (held, nearest) = (i, dx * dx + dy * dy);
        }
    }

    private protected override void Release() => held = -1;

    private protected override void Sample(List<float> x)
    {
        for (var i = 0; i < Items; i += 1 + Items / 20000) x.Add(State[i * Stride]);
    }

    private Part PartOf(Member m)
    {
        if (!partOf.TryGetValue(m, out var p))
            partOf[m] = p = new() { Wanted = new bool[units.Length], Loaded = new bool[units.Length] };
        return p;
    }

    private protected override bool Select(Member m, float from, float to, float soonFrom, float soonTo, double limit)
    {
        var p = PartOf(m);
        (p.From, p.To, p.IsWorking) = (from, to, from < to);
        foreach (var unit in units)
        {
            if (!IsIn(unit.Middle, from, to, m)) continue;
            p.IsWorking = true;
            (p.From, p.To) = (MathF.Min(p.From, unit.From), MathF.Max(p.To, unit.To));
        }
        p.Liquid = p.LiquidWanted = 0;
        if (!p.IsWorking) return true;
        (p.From, p.To) = (p.From - margin, p.To + margin);
        for (var u = 0; u < units.Length; u++) p.Wanted[u] = units[u].To >= p.From && units[u].From <= p.To;

        // The machine has to be told about bodies that come near. Tell it early, and about several at once.
        var missing = false;
        for (var u = 0; u < units.Length; u++)
        {
            missing |= p.Wanted[u] && !p.Loaded[u];
            missing |= p.Loaded[u] && (units[u].To < p.From - 2 * early || units[u].From > p.To + 2 * early);
        }
        if (missing) for (var u = 0; u < units.Length; u++) p.Wanted[u] = units[u].To >= p.From - early && units[u].From <= p.To + early;
        else p.Loaded.CopyTo(p.Wanted, 0);
        if (!Fits(m, p, limit))
        {
            for (var u = 0; u < units.Length; u++) p.Wanted[u] = units[u].To >= p.From && units[u].From <= p.To;
            if (!Fits(m, p, limit)) return false;
        }
        for (var i = 0; i < liquid; i++)
        {
            var x = State[i * Stride];
            if (IsIn(x, from, to, m)) p.LiquidWanted++;
            else if (x < p.From || x > p.To) continue;
            p.Liquid++;
        }
        return p.Liquid + p.Bodies <= m.Limits.Particles * limit;
    }

    /// <summary>Whether the bodies are within the limits.</summary>
    private bool Fits(Member m, Part p, double limit)
    {
        long count = 0, places = 0, ropes = 0;
        p.Bodies = 0;
        for (var u = 0; u < units.Length; u++)
        {
            if (!p.Wanted[u]) continue;
            foreach (var g in units[u].Groups)
            {
                count++;
                p.Bodies += groups[g].Count;
                places += (groups[g].Count + RegionLimits.PlaceUnit - 1) / RegionLimits.PlaceUnit * RegionLimits.PlaceUnit;
                if (groups[g].Material == Material.Rope) ropes++;
                if (groups[g].Count > m.Limits.GroupSize) return false;
            }
        }
        return count <= m.Limits.Groups * limit && places <= m.Limits.GroupPlaces * limit && ropes <= m.Limits.Ropes * limit &&
            (obstacles.Length <= m.Limits.Obstacles || Obstacles(p, p.From, p.To).Count <= m.Limits.Obstacles * limit);
    }

    private HashSet<int> Obstacles(Part p, float from, float to)
    {
        var found = new HashSet<int>();
        for (var i = 0; i < obstacles.Length; i++) if (obstacles[i].To >= from && obstacles[i].From <= to) found.Add(i);
        for (var u = 0; u < units.Length; u++) if (p.Wanted[u]) found.UnionWith(units[u].Pins);
        return found;
    }

    private protected override void Commit(Member m)
    {
        var p = PartOf(m);
        m.Step.Count = m.Owned = 0;
        if (!p.IsWorking) return;

        if (p.From < p.LoadedFrom || p.To > p.LoadedTo || !p.Wanted.AsSpan().SequenceEqual(p.Loaded))
        {
            (p.LoadedFrom, p.LoadedTo) = (float.NegativeInfinity, float.PositiveInfinity);
            var known = World.Bodies;
            if (known.Length > m.Limits.Obstacles)
            {
                (p.LoadedFrom, p.LoadedTo) = (p.From - 2 * early, p.To + 2 * early);
                var near = Obstacles(p, p.LoadedFrom, p.LoadedTo);
                if (near.Count > m.Limits.Obstacles)
                {
                    (p.LoadedFrom, p.LoadedTo) = (p.From, p.To);
                    near = Obstacles(p, p.From, p.To);
                }
                known = [.. near.Order().Select(i => World.Bodies[i])];
            }
            p.Wanted.CopyTo(p.Loaded, 0);
            p.LoadedGroups.Clear();
            for (var u = 0; u < units.Length; u++) if (p.Loaded[u]) p.LoadedGroups.AddRange(units[u].Groups);
            m.Load = PartOf(p.LoadedGroups, known);
        }

        (m.Step.Liquid, m.Step.LiquidWanted, m.Step.Count) = (p.Liquid, p.LiquidWanted, p.Liquid + p.Bodies);
        if (p.Rows.Length < m.Step.Count) p.Rows = new int[m.Step.Count * 5 / 4];
        int mine = 0, others = p.LiquidWanted;
        for (var i = 0; i < liquid; i++)
        {
            var x = State[i * Stride];
            if (IsMine(m, x)) p.Rows[mine++] = i;
            else if (x >= p.From && x <= p.To) p.Rows[others++] = i;
        }
        m.Owned = mine;
        m.Step.Held = -1;
        foreach (var g in p.LoadedGroups)
        {
            if (held >= groups[g].First && held < groups[g].First + groups[g].Count) m.Step.Held = others - p.Liquid + held - groups[g].First;
            for (var i = 0; i < groups[g].Count; i++) p.Rows[others++] = groups[g].First + i;
        }
        foreach (var unit in units) if (IsMine(m, unit.Middle)) m.Owned += unit.Groups.Sum(g => groups[g].Count);
        // Without a body to hold, the mouse stirs the liquid.
        m.Step.Pointer = Pointer with { Down = Pointer.Down && (held < 0 || m.Step.Held >= 0) };
    }

    private protected override void Pack(Member m)
    {
        var rows = PartOf(m).Rows;
        var state = m.Step.Need(m.Step.Count * Stride);
        for (var i = 0; i < m.Step.Count; i++) State.AsSpan(rows[i] * Stride, Stride).CopyTo(state.Slice(i * Stride));
    }

    private protected override void Unpack(Member m)
    {
        var p = PartOf(m);
        for (var i = 0; i < p.LiquidWanted; i++) m.Step.State.AsSpan(i * Stride, Stride).CopyTo(After.AsSpan(p.Rows[i] * Stride));
        var at = p.Liquid;
        for (var u = 0; u < units.Length; u++)
        {
            if (!p.Loaded[u]) continue;
            var mine = IsMine(m, units[u].Middle);
            foreach (var g in units[u].Groups)
            {
                if (mine) m.Step.State.AsSpan(at * Stride, groups[g].Count * Stride).CopyTo(After.AsSpan(groups[g].First * Stride));
                at += groups[g].Count;
            }
        }
    }

    private protected override void Finish(IEnumerable<Member> worked)
    {
        (State, After) = (After, State);
        Measure();
        (State, After) = (After, State);
    }
}