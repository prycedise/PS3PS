using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>
/// Rigid bodies shared between machines. Each keeps a body in the same slot for as long as it
/// has it, so that contacts can be matched from step to step.
/// </summary>
internal sealed class RigidCluster : WorldCluster
{
    /// <summary>How far a machine looks beyond its region, in sizes of a typical body.</summary>
    internal static float Margin = 5;

    private const int X = 0, Y = 1, Angle = 2, Vx = 4, Vy = 5, Spin = 6;

    /// <summary>What is behind the bodies of a machine: which slot each has, and the other way around.</summary>
    private sealed class Slots(int bodies, int most)
    {
        public readonly int Most = most;            // slots that there may be
        public readonly int[] Of = Filled(bodies);  // -1 if the machine does not have it
        public readonly List<int> Body = [];        // -1 if empty
        public readonly PriorityQueue<int, int> Free = new();   // lowest first, as only those up to the last count
        public readonly List<int> Left = [];        // empty since this step; used again only later, or contacts would be mixed up
        public readonly bool[] Wanted = new bool[bodies];
        public int Count;                           // of what is wanted
        public float From, To;                      // what the machine looks at

        private static int[] Filled(int n)
        {
            var a = new int[n];
            Array.Fill(a, -1);
            return a;
        }
    }

    private readonly Body[] bodies;
    private readonly float[] reach;                 // the radius around the middle that holds the body
    private readonly float margin, dt;
    private readonly Dictionary<Member, Slots> slotsOf = [];
    private int held = -1;
    private float heldX, heldY, impulseX, impulseY;

    private protected override int SettlingSteps => 8;

    public RigidCluster(World world, int workers, IEnumerable<NodeClient> nodes, Action<string>? log, bool useAll, bool evenly)
        : base(world, world.Bodies.Length, RegionStep.BodyFloats, workers, nodes, log, useAll, evenly)
    {
        bodies = world.Bodies;
        dt = world.Settings.TimeStep;
        reach = [.. bodies.Select(b => b.IsCircle ? b.HalfWidth : MathF.Sqrt(b.HalfWidth * b.HalfWidth + b.HalfHeight * b.HalfHeight))];
        var sizes = bodies.Select((b, i) => (b.IsFixed, Size: 2 * reach[i])).Where(b => !b.IsFixed).Select(b => b.Size).Order().ToArray();
        margin = Margin * (sizes.Length == 0 ? 1 : sizes[sizes.Length / 2]);
        for (var i = 0; i < bodies.Length; i++)
        {
            var b = bodies[i];
            float[] state = b.IsFixed ? [b.X, b.Y, b.Angle, 0, 0, 0, 0, 0] : [b.X, b.Y, b.Angle, 0, b.Vx, b.Vy, b.Spin, 0];
            state.CopyTo(State, i * Stride);
            state.CopyTo(After, i * Stride);
        }
    }

    private protected override void Grab(float x, float y)
    {
        for (var i = 0; i < bodies.Length; i++)
        {
            var at = i * Stride;
            var b = bodies[i] with { X = State[at + X], Y = State[at + Y], Angle = State[at + Angle] };
            if (b.IsFixed || b.Distance(x, y) > 0) continue;
            var (sin, cos) = MathF.SinCos(b.Angle);
            (held, heldX, heldY) = (i, cos * (x - b.X) + sin * (y - b.Y), cos * (y - b.Y) - sin * (x - b.X));
            (impulseX, impulseY) = (0, 0);
            return;
        }
    }

    private protected override void Release() => held = -1;

    private protected override void Sample(List<float> x)
    {
        for (var i = 0; i < bodies.Length; i++) if (!bodies[i].IsFixed) x.Add(State[i * Stride + X]);
    }

    private Slots SlotsOf(Member m)
    {
        if (!slotsOf.TryGetValue(m, out var s))
            slotsOf[m] = s = new(bodies.Length, Math.Min(m.Limits.Bodies, bodies.Length + 64));
        return s;
    }

    private static Body Empty(int slot) => new(1e6f + 10 * slot, 1e6f, 0, World.SmallestSize, 0, 0, 0, 0, 0, 0, 0);

    /// <summary>The body's surroundings, as far as it may get in this step.</summary>
    private (float From, float To) Span(int body)
    {
        var x = State[body * Stride + X];
        var r = reach[body] + MathF.Abs(State[body * Stride + Vx]) * dt;
        return (x - r, x + r);
    }

    private protected override bool Select(Member m, float from, float to, float soonFrom, float soonTo, double limit)
    {
        var s = SlotsOf(m);
        (s.From, s.To, s.Count) = (float.PositiveInfinity, float.NegativeInfinity, 0);
        Array.Clear(s.Wanted);
        for (var i = 0; i < bodies.Length; i++)
        {
            var x = State[i * Stride + X];
            if (bodies[i].IsFixed || !(IsIn(x, from, to, m) || IsIn(x, soonFrom, soonTo, m))) continue;
            var (left, right) = Span(i);
            (s.From, s.To) = (MathF.Min(s.From, left - margin), MathF.Max(s.To, right + margin));
        }
        if (s.From > s.To) return true; // nothing
        for (var i = 0; i < bodies.Length; i++)
        {
            var (left, right) = Span(i);
            if (left > s.To || right < s.From) continue;
            s.Wanted[i] = true;
            s.Count++;
        }
        return s.Count <= s.Most * limit;
    }

    private protected override void Commit(Member m)
    {
        var s = SlotsOf(m);
        m.Step.Changes.Clear();
        m.Step.Count = m.Owned = 0;
        if (s.Count == 0) return;

        var isNew = m.Load is null && s.Body.Count == 0;
        foreach (var slot in s.Left) s.Free.Enqueue(slot, slot);
        s.Left.Clear();
        for (var slot = 0; slot < s.Body.Count; slot++)
        {
            var body = s.Body[slot];
            if (body < 0 || s.Wanted[body]) continue;
            (s.Of[body], s.Body[slot]) = (-1, -1);
            s.Left.Add(slot);
            m.Step.Changes.Add((slot, Empty(slot)));
        }
        for (var i = 0; i < bodies.Length; i++)
        {
            if (!s.Wanted[i] || s.Of[i] >= 0) continue;
            int slot;
            if (s.Free.Count > 0) slot = s.Free.Dequeue();
            else if (s.Body.Count < s.Most) (slot, _) = (s.Body.Count, Append(s.Body));
            else (slot, _) = (s.Left[^1], Drop(s.Left)); // a contact may start off wrong, but that passes
            (s.Of[i], s.Body[slot]) = (slot, i);
            var at = i * Stride;
            m.Step.Changes.Add((slot, bodies[i] with
            {
                X = State[at + X], Y = State[at + Y], Angle = State[at + Angle], Vx = State[at + Vx], Vy = State[at + Vy], Spin = State[at + Spin],
            }));
        }
        m.Step.Count = s.Body.Count;
        if (isNew)
            m.Load = World with { Settings = World.Settings with { StepsPerFrame = 1 }, Bodies = [.. Enumerable.Range(0, s.Most).Select(Empty)] };
        m.Step.Held = held < 0 ? -1 : s.Of[held];
        (m.Step.HeldX, m.Step.HeldY, m.Step.ImpulseX, m.Step.ImpulseY) = (heldX, heldY, impulseX, impulseY);
        m.Step.Pointer = Pointer;
        for (var i = 0; i < bodies.Length; i++) if (Owns(m, i)) m.Owned++;

        static bool Append(List<int> list) { list.Add(-1); return true; }
        static bool Drop(List<int> list) { list.RemoveAt(list.Count - 1); return true; }
    }

    private bool Owns(Member m, int body) => !bodies[body].IsFixed && IsMine(m, State[body * Stride + X]);

    private protected override void Pack(Member m)
    {
        var s = SlotsOf(m);
        var count = m.Step.Count;
        var state = m.Step.Need(count * Stride);
        for (var slot = 0; slot < count; slot++)
        {
            Span<float> pose = state.Slice(slot * 4, 4), motion = state.Slice((count + slot) * 4, 4);
            var body = s.Body[slot];
            motion.Clear();
            if (body < 0)
            {
                var empty = Empty(slot);
                (pose[0], pose[1], pose[2], pose[3]) = (empty.X, empty.Y, 0, 0);
                continue;
            }
            State.AsSpan(body * Stride, 4).CopyTo(pose);
            if (bodies[body].IsFixed) continue;
            State.AsSpan(body * Stride + 4, 3).CopyTo(motion);
            // What holds up the outermost bodies is not here. If they are at rest, keep them where they are, so
            // that they in turn hold up the ones further in.
            var (left, right) = Span(body);
            if (left >= s.From && right <= s.To || Owns(m, body) || body == held) continue;
            var r = reach[body];
            if (motion[0] * motion[0] + motion[1] * motion[1] + motion[2] * motion[2] * r * r < 0.1f) motion[3] = 1;
        }
    }

    private protected override void Unpack(Member m)
    {
        var s = SlotsOf(m);
        var count = m.Step.Count;
        for (var slot = 0; slot < count; slot++)
        {
            var body = s.Body[slot];
            if (body < 0 || !Owns(m, body)) continue;
            m.Step.State.AsSpan(slot * 4, 3).CopyTo(After.AsSpan(body * Stride));
            m.Step.State.AsSpan((count + slot) * 4, 3).CopyTo(After.AsSpan(body * Stride + 4));
        }
    }

    private protected override void Finish(IEnumerable<Member> worked)
    {
        if (held >= 0 && worked.FirstOrDefault(m => Owns(m, held)) is { } m) (impulseX, impulseY) = (m.Step.ImpulseX, m.Step.ImpulseY);
    }
}