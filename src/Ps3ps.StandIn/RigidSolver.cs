using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>
/// Rigid boxes and circles, after Box2D 3's "soft step" solver: find contacts once per step, then
/// take several small substeps, each pushing overlaps apart with a stiff damped spring and then
/// solving once more without the spring, so that the push adds no energy. Impulses carry over from
/// step to step, which is what makes stacks stand still.
/// </summary>
public sealed class RigidSolver : ISimulation
{
    private const float Slop = 0.005f;              // overlap that is left alone
    private const float PushSpeed = 3;              // overlaps separate no faster than this
    private const float BounceThreshold = 1;        // slower impacts do not bounce
    private const float MaxSpeed = 200;

    private struct State
    {
        public Vector2 Position, Velocity, Half;    // Half.Y is 0 for a circle
        public float Angle, Spin, Sin, Cos;
        public float InverseMass, InverseInertia, Mass, Inertia; // the latter two are 0 if fixed
        public float Friction, Bounce;
        public Vector2 Start;                       // position and rotation when contacts were found
        public float StartSin, StartCos;
        public float TurnSin, TurnCos;              // rotation since then
        public Vector2 Low, High;                   // bounds, including this step's movement

        public readonly bool IsCircle => Half.Y == 0;
        public readonly Vector2 Turn(Vector2 v) => new(TurnCos * v.X - TurnSin * v.Y, TurnSin * v.X + TurnCos * v.Y);
        public readonly Vector2 VelocityAt(Vector2 arm) => Velocity + new Vector2(-Spin * arm.Y, Spin * arm.X);

        public void Push(Vector2 impulse, Vector2 arm)
        {
            Velocity += InverseMass * impulse;
            Spin += InverseInertia * Cross(arm, impulse);
        }
    }

    private struct ContactPoint
    {
        public Vector2 ArmA, ArmB;                  // from each centre to the contact
        public float Separation;                    // minus the arms' share, so it can be updated cheaply
        public float NormalMass, TangentMass;
        public float NormalImpulse, TangentImpulse, LargestImpulse;
        public float ApproachSpeed;                 // before solving; negative if approaching
        public int Feature;                         // which corners and edges met, to match points between steps
    }

    [InlineArray(2)]
    private struct ContactPoints { private ContactPoint first; }

    private struct Contact
    {
        public int A, B, Count;
        public Vector2 Normal;                      // from A to B
        public float Friction, Bounce;
        public ContactPoints Points;
    }

    private readonly struct Softness
    {
        public readonly float BiasRate, MassScale, ImpulseScale;

        public Softness(float hertz, float damping, float h)
        {
            var omega = 2 * MathF.PI * hertz;
            var a1 = 2 * damping + h * omega;
            var a2 = h * omega * a1;
            var a3 = 1 / (1 + a2);
            (BiasRate, MassScale, ImpulseScale) = (omega / a1, a2 * a3, a3);
        }
    }

    private readonly WorldSettings settings;
    private readonly State[] bodies;
    private readonly WorkerPool pool;
    private readonly Action<int> collideSlice;

    private readonly int[] byLeftEdge;
    private readonly List<(int A, int B)> pairs = [];
    private Contact[] found = [];                   // one per pair; Count is 0 if they do not touch
    private Contact[] contacts = [];
    private int contactCount;
    private readonly Dictionary<long, int> previousIndex = [];
    private Contact[] previous = [];
    private uint step;

    // The mouse holding a body by a spring
    private PointerState pointer;
    private int held = -1;
    private Vector2 heldAt, heldImpulse;            // heldAt is in the body's own frame

    public RigidSolver(World world, int workers)
    {
        settings = world.Settings;
        bodies = new State[world.Bodies.Length];
        byLeftEdge = new int[bodies.Length];
        for (var i = 0; i < bodies.Length; i++)
        {
            byLeftEdge[i] = i;
            bodies[i] = MakeState(world.Bodies[i]);
        }
        pool = new WorkerPool(workers);
        collideSlice = CollideSlice;
    }

    private static State MakeState(in Body b)
    {
        var s = new State
        {
            Position = new(b.X, b.Y), Half = new(b.HalfWidth, b.HalfHeight), Angle = b.Angle, Friction = b.Friction, Bounce = b.Bounce,
        };
        (s.Sin, s.Cos) = MathF.SinCos(b.Angle);
        if (b.IsFixed) return s;

        s.Velocity = new(b.Vx, b.Vy);
        s.Spin = b.Spin;
        s.Mass = b.Density * (b.IsCircle ? MathF.PI * b.HalfWidth * b.HalfWidth : 4 * b.HalfWidth * b.HalfHeight);
        s.Inertia = s.Mass * (b.IsCircle ? b.HalfWidth * b.HalfWidth / 2 : s.Half.LengthSquared() / 3);
        (s.InverseMass, s.InverseInertia) = (1 / s.Mass, 1 / s.Inertia);
        return s;
    }

    public override string ToString() => $"{bodies.Length} bodies";

    public void ComputeFrame(Frame frame)
    {
        pool.ResetTimes();
        long collideTicks = 0;
        var start = Stopwatch.GetTimestamp();
        for (var i = 0; i < settings.StepsPerFrame; i++)
        {
            var collideStart = Stopwatch.GetTimestamp();
            FindContacts();
            collideTicks += Stopwatch.GetTimestamp() - collideStart;
            Solve();
        }
        pool.Report(frame, collideTicks, Stopwatch.GetTimestamp() - start);

        step += (uint)settings.StepsPerFrame;
        frame.Step = step;
        frame.Time = step * settings.TimeStep;
        frame.Count = bodies.Length;
        frame.Stride = 4;
        if (frame.Positions.Length < bodies.Length * 4) frame.Positions = new float[bodies.Length * 4];
        for (var i = 0; i < bodies.Length; i++)
        {
            ref var b = ref bodies[i];
            frame.Positions[i * 4] = b.Position.X;
            frame.Positions[i * 4 + 1] = b.Position.Y;
            frame.Positions[i * 4 + 2] = b.Angle;
            frame.Positions[i * 4 + 3] = 0;
        }
    }

    // ---- As a part of a cluster ----

    /// <summary>Puts another body in this place.</summary>
    public void Replace(int slot, in Body body)
    {
        bodies[slot] = MakeState(body);
        if (held == slot) held = -1;
    }

    /// <summary>Goes one step on from the given state, and puts the new state in its place.</summary>
    public void Advance(RegionStep step)
    {
        foreach (var (slot, body) in step.Changes) Replace(slot, body);
        Span<float> poses = step.State.AsSpan(0, step.Count * 4), motions = step.State.AsSpan(step.Count * 4, step.Count * 4);
        for (var i = 0; i < step.Count; i++)
        {
            ref var b = ref bodies[i];
            if (b.Mass == 0) continue;
            b.Position = new(poses[i * 4], poses[i * 4 + 1]);
            b.Angle = poses[i * 4 + 2];
            (b.Sin, b.Cos) = MathF.SinCos(b.Angle);
            b.Velocity = new(motions[i * 4], motions[i * 4 + 1]);
            b.Spin = motions[i * 4 + 2];
            var still = motions[i * 4 + 3] != 0;
            if (still) (b.Velocity, b.Spin) = (default, 0);
            (b.InverseMass, b.InverseInertia) = still ? (0, 0) : (1 / b.Mass, 1 / b.Inertia);
        }
        (held, heldAt, heldImpulse, pointer) = (step.Held, new(step.HeldX, step.HeldY), new(step.ImpulseX, step.ImpulseY), step.Pointer);
        FindContacts();
        Solve();
        (step.ImpulseX, step.ImpulseY) = (heldImpulse.X, heldImpulse.Y);
        for (var i = 0; i < step.Count; i++)
        {
            ref var b = ref bodies[i];
            if (b.InverseMass == 0) continue; // where it was
            (poses[i * 4], poses[i * 4 + 1], poses[i * 4 + 2]) = (b.Position.X, b.Position.Y, b.Angle);
            (motions[i * 4], motions[i * 4 + 1], motions[i * 4 + 2]) = (b.Velocity.X, b.Velocity.Y, b.Spin);
        }
    }

    /// <summary>A body's velocity and spin, for checking results.</summary>
    public (Vector2 Velocity, float Spin) Motion(int body) => (bodies[body].Velocity, bodies[body].Spin);

    // ---- Mouse ----

    public void SetPointer(PointerState next)
    {
        if (!next.Down) held = -1;
        else if (!pointer.Down) Grab(new(next.X, next.Y));
        pointer = next;
    }

    private void Grab(Vector2 at)
    {
        for (var i = 0; i < bodies.Length; i++)
        {
            ref var b = ref bodies[i];
            if (b.InverseMass == 0) continue;
            var d = at - b.Position;
            var local = new Vector2(b.Cos * d.X + b.Sin * d.Y, b.Cos * d.Y - b.Sin * d.X);
            var inside = b.IsCircle ? d.LengthSquared() <= b.Half.X * b.Half.X
                : MathF.Abs(local.X) <= b.Half.X && MathF.Abs(local.Y) <= b.Half.Y;
            if (!inside) continue;
            (held, heldAt, heldImpulse) = (i, local, default);
            return;
        }
    }

    private void SolvePointer(float h)
    {
        if (held < 0) return;
        ref var b = ref bodies[held];
        var arm = new Vector2(b.Cos * heldAt.X - b.Sin * heldAt.Y, b.Sin * heldAt.X + b.Cos * heldAt.Y);
        b.Push(heldImpulse, arm); // start from the last substep's answer
        var spring = new Softness(5, 0.7f, h);
        var wanted = b.VelocityAt(arm) + spring.BiasRate * (b.Position + arm - new Vector2(pointer.X, pointer.Y));

        // Solve the 2x2 system for the impulse that gives the held point the wanted velocity.
        var xx = b.InverseMass + b.InverseInertia * arm.Y * arm.Y;
        var xy = -b.InverseInertia * arm.X * arm.Y;
        var yy = b.InverseMass + b.InverseInertia * arm.X * arm.X;
        var determinant = xx * yy - xy * xy;
        var solved = new Vector2(yy * wanted.X - xy * wanted.Y, xx * wanted.Y - xy * wanted.X) / determinant;

        var before = heldImpulse;
        heldImpulse += -spring.MassScale * solved - spring.ImpulseScale * heldImpulse;
        var limit = 2000 * b.Mass * h; // strong enough to throw things, too weak to wreck a pile
        if (heldImpulse.Length() > limit) heldImpulse *= limit / heldImpulse.Length();
        b.Push(heldImpulse - before, arm);
    }

    // ---- Collision ----

    private void FindContacts()
    {
        var dt = settings.TimeStep;
        for (var i = 0; i < bodies.Length; i++)
        {
            ref var b = ref bodies[i];
            b.Start = b.Position;
            (b.StartSin, b.StartCos) = (b.Sin, b.Cos);
            (b.TurnSin, b.TurnCos) = (0, 1);
            var reach = b.IsCircle ? new Vector2(b.Half.X) : new Vector2(
                MathF.Abs(b.Cos) * b.Half.X + MathF.Abs(b.Sin) * b.Half.Y,
                MathF.Abs(b.Sin) * b.Half.X + MathF.Abs(b.Cos) * b.Half.Y);
            reach += new Vector2(4 * Slop) + Vector2.Abs(b.Velocity) * dt;
            (b.Low, b.High) = (b.Position - reach, b.Position + reach);
        }

        // Sweep: bodies sorted by left edge can only touch the ones that start before they end.
        // The order hardly changes between steps, which is the best case for insertion sort.
        for (var i = 1; i < byLeftEdge.Length; i++)
        {
            var body = byLeftEdge[i];
            var left = bodies[body].Low.X;
            var j = i - 1;
            for (; j >= 0 && bodies[byLeftEdge[j]].Low.X > left; j--) byLeftEdge[j + 1] = byLeftEdge[j];
            byLeftEdge[j + 1] = body;
        }
        pairs.Clear();
        for (var i = 0; i < byLeftEdge.Length; i++)
        {
            var a = byLeftEdge[i];
            ref var first = ref bodies[a];
            for (var j = i + 1; j < byLeftEdge.Length; j++)
            {
                var b = byLeftEdge[j];
                ref var second = ref bodies[b];
                if (second.Low.X > first.High.X) break;
                if (second.Low.Y > first.High.Y || first.Low.Y > second.High.Y) continue;
                if (first.InverseMass + second.InverseMass == 0) continue;
                pairs.Add(a < b ? (a, b) : (b, a));
            }
        }

        // Remember the last step's contacts, then look at each pair closely.
        (previous, contacts) = (contacts, previous);
        previousIndex.Clear();
        for (var i = 0; i < contactCount; i++) previousIndex[Key(previous[i].A, previous[i].B)] = i;
        if (found.Length < pairs.Count) found = new Contact[pairs.Count * 3 / 2];
        pool.Run(collideSlice);

        if (contacts.Length < pairs.Count) contacts = new Contact[found.Length];
        contactCount = 0;
        for (var i = 0; i < pairs.Count; i++)
            if (found[i].Count > 0) contacts[contactCount++] = found[i];
    }

    /// <summary>
    /// Different for every pair. The multiplication spreads them out: the hash of a long is its halves
    /// combined by exclusive or, which is the same for all pairs of neighbours in a row.
    /// </summary>
    private static long Key(int a, int b) => unchecked(((long)a << 32 | (uint)b) * (long)0x9E3779B97F4A7C15);

    private void CollideSlice(int worker)
    {
        var (from, to) = pool.Slice(worker, pairs.Count);
        for (var i = from; i < to; i++)
        {
            var (a, b) = pairs[i];
            ref var contact = ref found[i];
            contact = new Contact { A = a, B = b };
            Collide(ref contact, in bodies[a], in bodies[b]);
            if (contact.Count > 0) Prepare(ref contact, in bodies[a], in bodies[b]);
        }
    }

    private void Prepare(ref Contact c, in State a, in State b)
    {
        c.Friction = MathF.Sqrt(a.Friction * b.Friction);
        c.Bounce = MathF.Max(a.Bounce, b.Bounce);
        var tangent = new Vector2(-c.Normal.Y, c.Normal.X);
        var known = previousIndex.TryGetValue(Key(c.A, c.B), out var old);
        for (var i = 0; i < c.Count; i++)
        {
            ref var p = ref c.Points[i];
            p.ApproachSpeed = Vector2.Dot(b.VelocityAt(p.ArmB) - a.VelocityAt(p.ArmA), c.Normal);
            p.Separation -= Vector2.Dot(p.ArmB - p.ArmA, c.Normal);
            p.NormalMass = 1 / Resistance(a, b, p, c.Normal);
            p.TangentMass = 1 / Resistance(a, b, p, tangent);
            if (!known) continue;
            for (var j = 0; j < previous[old].Count; j++)
            {
                if (previous[old].Points[j].Feature != p.Feature) continue;
                p.NormalImpulse = previous[old].Points[j].NormalImpulse;
                p.TangentImpulse = previous[old].Points[j].TangentImpulse;
            }
        }

        static float Resistance(in State a, in State b, in ContactPoint p, Vector2 direction)
        {
            float ra = Cross(p.ArmA, direction), rb = Cross(p.ArmB, direction);
            return a.InverseMass + b.InverseMass + a.InverseInertia * ra * ra + b.InverseInertia * rb * rb;
        }
    }

    private void Collide(ref Contact c, in State a, in State b)
    {
        // Contacts are found a little before touching, sooner for fast bodies, so that they stop at
        // the surface instead of inside it or beyond.
        var smallest = MathF.Min(a.InverseMass == 0 ? float.MaxValue : Thinnest(a), b.InverseMass == 0 ? float.MaxValue : Thinnest(b));
        var travel = (b.Velocity - a.Velocity).Length() * settings.TimeStep;
        var margin = MathF.Max(4 * Slop, MathF.Min(travel, smallest / 2));

        if (a.IsCircle && b.IsCircle) CircleCircle(ref c, a, b, margin);
        else if (a.IsCircle) BoxCircle(ref c, b, a, margin, flip: true);
        else if (b.IsCircle) BoxCircle(ref c, a, b, margin, flip: false);
        else BoxBox(ref c, a, b, margin);

        static float Thinnest(in State s) => s.IsCircle ? s.Half.X : MathF.Min(s.Half.X, s.Half.Y);
    }

    private static void AddPoint(ref Contact c, in State a, in State b, Vector2 at, float separation, int feature)
    {
        ref var p = ref c.Points[c.Count++];
        p = new ContactPoint { ArmA = at - a.Position, ArmB = at - b.Position, Separation = separation, Feature = feature };
    }

    private static void CircleCircle(ref Contact c, in State a, in State b, float margin)
    {
        var d = b.Position - a.Position;
        var distance = d.Length();
        var separation = distance - a.Half.X - b.Half.X;
        if (separation > margin) return;
        c.Normal = distance > 1e-6f ? d / distance : Vector2.UnitY;
        AddPoint(ref c, a, b, a.Position + c.Normal * (a.Half.X + separation / 2), separation, 0);
    }

    private static void BoxCircle(ref Contact c, in State box, in State circle, float margin, bool flip)
    {
        var d = circle.Position - box.Position;
        var local = new Vector2(box.Cos * d.X + box.Sin * d.Y, box.Cos * d.Y - box.Sin * d.X);
        var nearest = Vector2.Clamp(local, -box.Half, box.Half);
        var gap = local - nearest;
        var distance = gap.Length();
        Vector2 normal;
        if (distance > 1e-6f)
        {
            normal = gap / distance;
        }
        else // the centre is inside: leave by the nearest side
        {
            var depth = box.Half - Vector2.Abs(local);
            normal = depth.X < depth.Y ? new(local.X < 0 ? -1 : 1, 0) : new(0, local.Y < 0 ? -1 : 1);
            distance = -MathF.Min(depth.X, depth.Y);
        }
        var separation = distance - circle.Half.X;
        if (separation > margin) return;

        normal = new(box.Cos * normal.X - box.Sin * normal.Y, box.Sin * normal.X + box.Cos * normal.Y);
        var at = circle.Position - normal * (circle.Half.X + separation / 2);
        c.Normal = flip ? -normal : normal;
        if (flip) AddPoint(ref c, circle, box, at, separation, 0);
        else AddPoint(ref c, box, circle, at, separation, 0);
    }

    /// <summary>Corners counterclockwise, and the outward normal of the edge that starts at each.</summary>
    private static void Outline(in State s, Span<Vector2> corners, Span<Vector2> normals)
    {
        var u = new Vector2(s.Cos, s.Sin);
        var v = new Vector2(-s.Sin, s.Cos);
        corners[0] = s.Position - u * s.Half.X - v * s.Half.Y;
        corners[1] = s.Position + u * s.Half.X - v * s.Half.Y;
        corners[2] = s.Position + u * s.Half.X + v * s.Half.Y;
        corners[3] = s.Position - u * s.Half.X + v * s.Half.Y;
        (normals[0], normals[1], normals[2], normals[3]) = (-v, u, v, -u);
    }

    private static (int Edge, float Separation) WidestGap(
        ReadOnlySpan<Vector2> corners, ReadOnlySpan<Vector2> normals, ReadOnlySpan<Vector2> others)
    {
        var (best, bestGap) = (0, float.MinValue);
        for (var i = 0; i < 4; i++)
        {
            var gap = float.MaxValue;
            for (var j = 0; j < 4; j++) gap = MathF.Min(gap, Vector2.Dot(normals[i], others[j] - corners[i]));
            if (gap > bestGap) (best, bestGap) = (i, gap);
        }
        return (best, bestGap);
    }

    private static void BoxBox(ref Contact c, in State a, in State b, float margin)
    {
        Span<Vector2> cornersA = stackalloc Vector2[4], normalsA = stackalloc Vector2[4];
        Span<Vector2> cornersB = stackalloc Vector2[4], normalsB = stackalloc Vector2[4];
        Outline(a, cornersA, normalsA);
        Outline(b, cornersB, normalsB);
        var (edgeA, gapA) = WidestGap(cornersA, normalsA, cornersB);
        if (gapA > margin) return;
        var (edgeB, gapB) = WidestGap(cornersB, normalsB, cornersA);
        if (gapB > margin) return;

        // The edge with the widest gap is the reference; a slight preference for A stops it flickering.
        var flip = gapB > gapA + 0.1f * Slop;
        var edge = flip ? edgeB : edgeA;
        var corners = flip ? cornersB : cornersA;
        var normals = flip ? normalsB : normalsA;
        var others = flip ? cornersA : cornersB;
        var otherNormals = flip ? normalsA : normalsB;
        var normal = normals[edge];

        // Clip the most opposed edge of the other box to the sides of the reference edge.
        var facing = 0;
        for (var i = 1; i < 4; i++)
            if (Vector2.Dot(otherNormals[i], normal) < Vector2.Dot(otherNormals[facing], normal)) facing = i;
        var origin = corners[edge];
        var along = corners[(edge + 1) & 3] - origin;
        var length = along.Length();
        along /= length;
        Vector2 q1 = others[facing], q2 = others[(facing + 1) & 3];
        float u1 = Vector2.Dot(q1 - origin, along), u2 = Vector2.Dot(q2 - origin, along);
        if (u2 > length || u1 < 0) return;
        Vector2 p1 = q1, p2 = q2;
        if (u1 > length) p1 = Vector2.Lerp(q1, q2, (u1 - length) / (u1 - u2));
        if (u2 < 0) p2 = Vector2.Lerp(q1, q2, u1 / (u1 - u2));

        c.Normal = flip ? -normal : normal;
        var feature = (flip ? 64 : 0) | edge << 4 | facing << 2;
        for (var i = 0; i < 2; i++)
        {
            var p = i == 0 ? p1 : p2;
            var separation = Vector2.Dot(p - origin, normal);
            if (separation <= margin) AddPoint(ref c, a, b, p - normal * (separation / 2), separation, feature | i);
        }
    }

    // ---- Solving ----

    private void Solve()
    {
        var h = settings.TimeStep / settings.Substeps;
        var hertz = MathF.Min(30, 0.25f / h);
        var soft = new Softness(hertz, 10, h);
        var softAgainstFixed = new Softness(2 * hertz, 10, h); // the ground should give less than a box

        for (var substep = 0; substep < settings.Substeps; substep++)
        {
            for (var i = 0; i < bodies.Length; i++)
                if (bodies[i].InverseMass > 0) bodies[i].Velocity.Y += h * settings.Gravity;
            SolvePointer(h);
            WarmStart();
            SolveContacts(soft, softAgainstFixed, h, push: true);
            Move(h);
            SolveContacts(soft, softAgainstFixed, h, push: false);
        }
        Bounce();
    }

    private void WarmStart()
    {
        for (var i = 0; i < contactCount; i++)
        {
            ref var c = ref contacts[i];
            ref var a = ref bodies[c.A];
            ref var b = ref bodies[c.B];
            var tangent = new Vector2(-c.Normal.Y, c.Normal.X);
            for (var j = 0; j < c.Count; j++)
            {
                ref var p = ref c.Points[j];
                var impulse = p.NormalImpulse * c.Normal + p.TangentImpulse * tangent;
                a.Push(-impulse, p.ArmA);
                b.Push(impulse, p.ArmB);
            }
        }
    }

    private void SolveContacts(Softness soft, Softness softAgainstFixed, float h, bool push)
    {
        for (var i = 0; i < contactCount; i++)
        {
            ref var c = ref contacts[i];
            ref var a = ref bodies[c.A];
            ref var b = ref bodies[c.B];
            var spring = a.InverseMass == 0 || b.InverseMass == 0 ? softAgainstFixed : soft;
            var tangent = new Vector2(-c.Normal.Y, c.Normal.X);
            var moved = (b.Position - b.Start) - (a.Position - a.Start);

            for (var j = 0; j < c.Count; j++)
            {
                ref var p = ref c.Points[j];
                var separation = p.Separation + Vector2.Dot(moved + b.Turn(p.ArmB) - a.Turn(p.ArmA), c.Normal);
                float bias = 0, massScale = 1, impulseScale = 0;
                if (separation > 0) bias = separation / h; // may close the gap, but no more
                else if (push)
                {
                    bias = MathF.Max(spring.BiasRate * MathF.Min(0, separation + Slop), -PushSpeed);
                    (massScale, impulseScale) = (spring.MassScale, spring.ImpulseScale);
                }
                var speed = Vector2.Dot(b.VelocityAt(p.ArmB) - a.VelocityAt(p.ArmA), c.Normal);
                var total = MathF.Max(0, p.NormalImpulse - p.NormalMass * massScale * (speed + bias) - impulseScale * p.NormalImpulse);
                var impulse = total - p.NormalImpulse;
                p.NormalImpulse = total;
                p.LargestImpulse = MathF.Max(p.LargestImpulse, total);
                a.Push(-impulse * c.Normal, p.ArmA);
                b.Push(impulse * c.Normal, p.ArmB);
            }

            for (var j = 0; j < c.Count; j++)
            {
                ref var p = ref c.Points[j];
                var speed = Vector2.Dot(b.VelocityAt(p.ArmB) - a.VelocityAt(p.ArmA), tangent);
                var limit = c.Friction * p.NormalImpulse;
                var total = Math.Clamp(p.TangentImpulse - p.TangentMass * speed, -limit, limit);
                var impulse = total - p.TangentImpulse;
                p.TangentImpulse = total;
                a.Push(-impulse * tangent, p.ArmA);
                b.Push(impulse * tangent, p.ArmB);
            }
        }
    }

    private void Move(float h)
    {
        for (var i = 0; i < bodies.Length; i++)
        {
            ref var b = ref bodies[i];
            if (b.InverseMass == 0) continue;
            var speed = b.Velocity.Length();
            if (speed > MaxSpeed) b.Velocity *= MaxSpeed / speed;
            b.Spin *= 1 / (1 + h * 0.05f); // or circles would roll for ever
            b.Position += h * b.Velocity;
            b.Angle += h * b.Spin;
            (b.Sin, b.Cos) = MathF.SinCos(b.Angle);
            b.TurnCos = b.Cos * b.StartCos + b.Sin * b.StartSin;
            b.TurnSin = b.Sin * b.StartCos - b.Cos * b.StartSin;
        }
    }

    private void Bounce()
    {
        for (var i = 0; i < contactCount; i++)
        {
            ref var c = ref contacts[i];
            if (c.Bounce == 0) continue;
            ref var a = ref bodies[c.A];
            ref var b = ref bodies[c.B];
            for (var j = 0; j < c.Count; j++)
            {
                ref var p = ref c.Points[j];
                if (p.ApproachSpeed > -BounceThreshold || p.LargestImpulse == 0) continue;
                var speed = Vector2.Dot(b.VelocityAt(p.ArmB) - a.VelocityAt(p.ArmA), c.Normal);
                var total = MathF.Max(0, p.NormalImpulse - p.NormalMass * (speed + c.Bounce * p.ApproachSpeed));
                var impulse = total - p.NormalImpulse;
                p.NormalImpulse = total;
                a.Push(-impulse * c.Normal, p.ArmA);
                b.Push(impulse * c.Normal, p.ArmB);
            }
        }
    }

    private static float Cross(Vector2 a, Vector2 b) => a.X * b.Y - a.Y * b.X;

    public void Dispose() => pool.Dispose();
}
