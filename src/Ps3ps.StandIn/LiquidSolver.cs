using System.Diagnostics;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>
/// Position based fluids (Macklin and Müller, 2013): move the particles, then shift them a few times
/// so that nowhere is denser than the liquid at rest. Every pass only reads the results of the one
/// before, so the particles can be shared out freely among the workers, or SPUs.
/// </summary>
public sealed partial class LiquidSolver : ISimulation
{
    private const int Passes = 3;               // density corrections per substep
    private const int MaxNeighbours = 48;       // about 20 is normal
    private const float Reach = 2.5f;           // range of influence, in particle spacings

    private readonly struct Obstacle(Body b)
    {
        public readonly float X = b.X, Y = b.Y, HalfWidth = b.HalfWidth, HalfHeight = b.HalfHeight;
        public readonly float Sin = MathF.Sin(b.Angle), Cos = MathF.Cos(b.Angle);
        public readonly float Friction = b.Friction;
        public readonly float Bound = b.IsCircle ? b.HalfWidth : MathF.Sqrt(b.HalfWidth * b.HalfWidth + b.HalfHeight * b.HalfHeight);
    }

    /// <summary>Per particle values that are kept in cell order.</summary>
    private sealed class Columns(int count)
    {
        public readonly float[] X = new float[count], Y = new float[count];         // predicted position
        public readonly float[] FromX = new float[count], FromY = new float[count]; // position before the substep
        public readonly float[] Vx = new float[count], Vy = new float[count];
        public readonly int[] Id = new int[count];                                  // index in the scene
    }

    private readonly WorldSettings settings;
    private Obstacle[] obstacles;
    private readonly int capacity;
    private int count;                          // of particles; less than the capacity only as a part of a cluster
    private int firstGroup;                     // index of the first particle that is not liquid
    private readonly float h, range, rangeSquared, radius;
    private readonly float densityScale, gradientScale, softness; // kernels, divided by the density at rest
    private readonly WorkerPool pool;

    private Columns now, next;
    private readonly int[] cellX, cellY, cellStart, neighbours, neighbourCount;
    private readonly int mask;
    private readonly float[] pressure, shiftX, shiftY;
    private readonly Action<int> predict, findNeighbours, computePressure, computeShift, applyShift, updateVelocity, smoothVelocity;
    private PointerState pointer;
    private uint step;

    public LiquidSolver(World world, int workers) : this(world.Settings, world.Particles.Length, workers)
    {
        obstacles = [.. world.Bodies.Select(b => new Obstacle(b))];
        for (var i = 0; i < count; i++)
        {
            var p = world.Particles[i];
            (now.FromX[i], now.FromY[i], now.Vx[i], now.Vy[i]) = (p.X, p.Y, p.Vx, p.Vy);
        }
        if (world.Groups.Length > 0) (firstGroup, bodies) = (world.Groups[0].First, new(this, world));
    }

    /// <summary>An empty one with room for so many particles, for <see cref="Load"/> and <see cref="Advance(RegionStep)"/>.</summary>
    public LiquidSolver(WorldSettings settings, int capacity, int workers)
    {
        this.settings = settings;
        this.capacity = firstGroup = count = capacity;
        obstacles = [];
        h = settings.TimeStep / settings.Substeps;
        range = Reach * settings.Spacing;
        rangeSquared = range * range;
        radius = settings.Spacing / 2;

        now = new(count);
        next = new(count);
        for (var i = 0; i < count; i++) now.Id[i] = i;
        cellX = new int[count];
        cellY = new int[count];
        var buckets = 1024;
        while (buckets < 2 * count) buckets *= 2;
        mask = buckets - 1;
        cellStart = new int[buckets + 1];
        neighbours = new int[count * MaxNeighbours];
        neighbourCount = new int[count];
        pressure = new float[count];
        shiftX = new float[count];
        shiftY = new float[count];

        // Measure a square grid at the given spacing, and scale the kernels so that its density is 1.
        densityScale = gradientScale = 1;
        float density = 0;
        var cells = (int)Reach + 1;
        for (var i = -cells; i <= cells; i++)
            for (var j = -cells; j <= cells; j++)
                density += Density((i * i + j * j) * settings.Spacing * settings.Spacing);
        densityScale = 1 / density;
        gradientScale = 6 * densityScale; // from differentiating Density
        float gradients = 0;
        for (var i = -cells; i <= cells; i++)
        {
            for (var j = -cells; j <= cells; j++)
            {
                var r2 = (i * i + j * j) * settings.Spacing * settings.Spacing;
                var g = Gradient(r2);
                gradients += g * g * r2;
            }
        }
        softness = 0.1f * gradients; // keeps lone pairs of particles from being flung apart

        pool = new WorkerPool(workers);
        predict = w => Each(w, Predict);
        findNeighbours = w => Each(w, FindNeighbours);
        computePressure = w => Each(w, ComputePressure);
        computeShift = w => Each(w, ComputeShift);
        applyShift = w => Each(w, ApplyShift);
        updateVelocity = w => Each(w, UpdateVelocity);
        smoothVelocity = w => Each(w, SmoothVelocity);
    }

    // ---- As a part of a cluster ----

    public int Capacity => capacity;

    /// <summary>
    /// Changes the fixed and the moving bodies. The world's particles are only those of its groups, where
    /// they were when the run began. Liquid only comes with each step, and may take the room that they leave.
    /// </summary>
    public void Load(World world)
    {
        obstacles = [.. world.Bodies.Select(b => new Obstacle(b))];
        count = capacity;
        firstGroup = capacity - world.Particles.Length;
        for (var i = 0; i < count; i++) now.Id[i] = i;
        bodies = world.Groups.Length == 0 ? null : new(this, world with
        {
            Particles = [.. new Particle[firstGroup], .. world.Particles],
            Groups = [.. world.Groups.Select(g => g with { First = g.First + firstGroup })],
        });
    }

    /// <summary>Goes one step on from the given state, and puts the new state in its place.</summary>
    public void Advance(RegionStep region)
    {
        count = region.Count;
        for (var i = 0; i < count; i++)
        {
            var from = i * RegionStep.ParticleFloats;
            (now.FromX[i], now.FromY[i]) = (region.State[from], region.State[from + 1]);
            (now.Vx[i], now.Vy[i]) = (region.State[from + 2], region.State[from + 3]);
            now.Id[i] = i < region.Liquid ? i : i - region.Liquid + firstGroup;
        }
        pointer = region.Pointer;
        bodies?.Hold(region.Held < 0 ? -1 : region.Held + firstGroup);
        Advance(settings.Substeps);
        for (var i = 0; i < count; i++)
        {
            var to = (now.Id[i] < firstGroup ? now.Id[i] : now.Id[i] - firstGroup + region.Liquid) * RegionStep.ParticleFloats;
            (region.State[to], region.State[to + 1]) = (now.FromX[i], now.FromY[i]);
            (region.State[to + 2], region.State[to + 3]) = (now.Vx[i], now.Vy[i]);
        }
    }

    /// <summary>For each group, the bodies that it is tied to; and which particles of ropes are fixed.</summary>
    internal (int[][] TiedTo, bool[] Pinned) Ties => bodies!.Ties;

    private void Each(int worker, Action<int, int> work)
    {
        var (from, to) = pool.Slice(worker, count);
        work(from, to);
    }

    public override string ToString() => $"{count} liquid particles, {obstacles.Length} bodies{(bodies is null ? "" : $", {bodies.Count} moving")}";

    public void SetPointer(PointerState next) => pointer = next;

    /// <summary>(1 - r²/range²)³: a smooth hill that is 0 at the edge of its range.</summary>
    private float Density(float r2)
    {
        var a = 1 - r2 / rangeSquared;
        return a > 0 ? densityScale * a * a * a : 0;
    }

    /// <summary>
    /// The slope of the density towards a neighbour, divided by the distance. A cone's slope rather
    /// than the hill's, whose flat top would let particles sit on top of each other.
    /// </summary>
    private float Gradient(float r2)
    {
        if (r2 >= rangeSquared) return 0;
        var r = MathF.Sqrt(MathF.Max(r2, 1e-12f));
        var a = 1 - r / range;
        return gradientScale * a * a / (r * range);
    }

    public void ComputeFrame(Frame frame)
    {
        pool.ResetTimes();
        var start = Stopwatch.GetTimestamp();
        var neighbourTicks = Advance(settings.StepsPerFrame * settings.Substeps);
        pool.Report(frame, neighbourTicks, Stopwatch.GetTimestamp() - start);

        step += (uint)settings.StepsPerFrame;
        frame.Step = step;
        frame.Time = step * settings.TimeStep;
        frame.Count = count;
        frame.Stride = 2;
        if (frame.Positions.Length < count * 2) frame.Positions = new float[count * 2];
        for (var i = 0; i < count; i++)
        {
            var id = now.Id[i];
            frame.Positions[id * 2] = now.FromX[i];
            frame.Positions[id * 2 + 1] = now.FromY[i];
        }
    }

    /// <summary>Returns how long finding neighbours took.</summary>
    private long Advance(int substeps)
    {
        long neighbourTicks = 0;
        for (var s = 0; s < substeps; s++)
        {
            if (bodies is not null)
            {
                neighbourTicks += bodies.Substep();
                continue;
            }
            pool.Run(predict);
            var neighbourStart = Stopwatch.GetTimestamp();
            SortIntoCells();
            pool.Run(findNeighbours);
            neighbourTicks += Stopwatch.GetTimestamp() - neighbourStart;
            for (var pass = 0; pass < Passes; pass++)
            {
                pool.Run(computePressure);
                pool.Run(computeShift);
                pool.Run(applyShift);
            }
            pool.Run(updateVelocity);
            pool.Run(smoothVelocity);
            Array.Copy(shiftX, now.Vx, count);
            Array.Copy(shiftY, now.Vy, count);
            Array.Copy(now.X, now.FromX, count);
            Array.Copy(now.Y, now.FromY, count);
        }
        return neighbourTicks;
    }

    private void Predict(int from, int to)
    {
        var fastest = 0.9f * range / h; // faster ones would jump over each other, and through walls
        var pointerRange = 10 * settings.Spacing;
        for (var i = from; i < to; i++)
        {
            float vx = now.Vx[i], vy = now.Vy[i] + h * settings.Gravity;
            if (pointer.Down)
            {
                float dx = pointer.X - now.FromX[i], dy = pointer.Y - now.FromY[i];
                if (dx * dx + dy * dy < pointerRange * pointerRange)
                {
                    var grip = MathF.Min(1, 15 * h);
                    vx += (dx * 10 - vx) * grip;
                    vy += (dy * 10 - vy) * grip;
                }
            }
            var speed = MathF.Sqrt(vx * vx + vy * vy);
            if (speed > fastest) (vx, vy) = (vx * fastest / speed, vy * fastest / speed);
            now.X[i] = now.FromX[i] + h * vx;
            now.Y[i] = now.FromY[i] + h * vy;
            PushOut(ref now.X[i], ref now.Y[i]);
        }
    }

    private void PushOut(ref float x, ref float y)
    {
        foreach (ref readonly var o in obstacles.AsSpan()) PushOut(in o, ref x, ref y);
    }

    private void PushOut(in Obstacle o, ref float x, ref float y)
    {
        float dx = x - o.X, dy = y - o.Y;
        var reach = o.Bound + radius;
        var d2 = dx * dx + dy * dy;
        if (d2 >= reach * reach) return;
        if (o.HalfHeight == 0)
        {
            var d = MathF.Sqrt(MathF.Max(d2, 1e-12f));
            (x, y) = (o.X + dx / d * reach, o.Y + dy / d * reach);
            return;
        }

        float u = o.Cos * dx + o.Sin * dy, v = o.Cos * dy - o.Sin * dx;
        float gapU = MathF.Abs(u) - o.HalfWidth, gapV = MathF.Abs(v) - o.HalfHeight;
        if (gapU >= radius || gapV >= radius) return;
        if (gapU > 0 && gapV > 0) // off a corner
        {
            var d = MathF.Sqrt(gapU * gapU + gapV * gapV);
            if (d >= radius) return;
            u += MathF.CopySign(gapU / d * (radius - d), u);
            v += MathF.CopySign(gapV / d * (radius - d), v);
        }
        else if (gapU > gapV) u = MathF.CopySign(o.HalfWidth + radius, u);
        else v = MathF.CopySign(o.HalfHeight + radius, v);
        (x, y) = (o.X + o.Cos * u - o.Sin * v, o.Y + o.Sin * u + o.Cos * v);
    }

    // ---- Neighbours ----

    private int Bucket(int cx, int cy) => (cx * 73856093 ^ cy * 19349663) & mask;

    /// <summary>Counting sort by grid cell, so that neighbours in space are neighbours in memory.</summary>
    private void SortIntoCells()
    {
        Array.Clear(cellStart);
        for (var i = 0; i < count; i++) cellStart[Bucket(Cell(now.X[i]), Cell(now.Y[i])) + 1]++;
        for (var b = 1; b < cellStart.Length; b++) cellStart[b] += cellStart[b - 1];
        for (var i = 0; i < count; i++)
        {
            int cx = Cell(now.X[i]), cy = Cell(now.Y[i]);
            var to = cellStart[Bucket(cx, cy)]++;
            (cellX[to], cellY[to]) = (cx, cy);
            (next.X[to], next.Y[to]) = (now.X[i], now.Y[i]);
            (next.FromX[to], next.FromY[to]) = (now.FromX[i], now.FromY[i]);
            next.Id[to] = now.Id[i];
        }
        // Each start has moved on to the next bucket's; move them back.
        Array.Copy(cellStart, 0, cellStart, 1, cellStart.Length - 1);
        cellStart[0] = 0;
        (now, next) = (next, now);
    }

    private int Cell(float v) => (int)Math.Clamp(MathF.Floor(v / range), -1e9f, 1e9f);

    private void FindNeighbours(int from, int to)
    {
        var (x, y) = (now.X, now.Y);
        for (var i = from; i < to; i++)
        {
            var at = i * MaxNeighbours;
            var n = 0;
            for (var cy = cellY[i] - 1; cy <= cellY[i] + 1; cy++)
            {
                for (var cx = cellX[i] - 1; cx <= cellX[i] + 1; cx++)
                {
                    var bucket = Bucket(cx, cy);
                    for (var j = cellStart[bucket]; j < cellStart[bucket + 1]; j++)
                    {
                        // Different cells can share a bucket.
                        if (cellX[j] != cx || cellY[j] != cy || j == i || n == MaxNeighbours) continue;
                        float dx = x[i] - x[j], dy = y[i] - y[j];
                        if (dx * dx + dy * dy < rangeSquared) neighbours[at + n++] = j;
                    }
                }
            }
            neighbourCount[i] = n;
        }
    }

    private ReadOnlySpan<int> NeighboursOf(int i) => neighbours.AsSpan(i * MaxNeighbours, neighbourCount[i]);

    // ---- Incompressibility ----

    private void ComputePressure(int from, int to)
    {
        var (x, y) = (now.X, now.Y);
        for (var i = from; i < to; i++)
        {
            float density = densityScale, sumX = 0, sumY = 0, sumSquares = 0;
            foreach (var j in NeighboursOf(i))
            {
                float dx = x[i] - x[j], dy = y[i] - y[j];
                var r2 = dx * dx + dy * dy;
                density += Density(r2);
                var g = Gradient(r2);
                sumX += g * dx;
                sumY += g * dy;
                sumSquares += g * g * r2;
            }
            // Only push apart: pulling together makes the surface clump.
            var excess = MathF.Max(0, density - 1);
            pressure[i] = excess / (sumSquares + sumX * sumX + sumY * sumY + softness);
        }
    }

    private void ComputeShift(int from, int to)
    {
        var (x, y) = (now.X, now.Y);
        var most = 0.2f * settings.Spacing;
        for (var i = from; i < to; i++)
        {
            float sumX = 0, sumY = 0;
            foreach (var j in NeighboursOf(i))
            {
                float dx = x[i] - x[j], dy = y[i] - y[j];
                var push = (pressure[i] + pressure[j]) * Gradient(dx * dx + dy * dy);
                sumX += push * dx;
                sumY += push * dy;
            }
            shiftX[i] = Math.Clamp(sumX, -most, most);
            shiftY[i] = Math.Clamp(sumY, -most, most);
        }
    }

    private void ApplyShift(int from, int to)
    {
        for (var i = from; i < to; i++)
        {
            now.X[i] += shiftX[i];
            now.Y[i] += shiftY[i];
            PushOut(ref now.X[i], ref now.Y[i]);
        }
    }

    private void UpdateVelocity(int from, int to)
    {
        for (var i = from; i < to; i++)
        {
            now.Vx[i] = (now.X[i] - now.FromX[i]) / h;
            now.Vy[i] = (now.Y[i] - now.FromY[i]) / h;
        }
    }

    /// <summary>Viscosity: each particle drifts towards its neighbours' average velocity. Writes to shiftX and shiftY.</summary>
    private void SmoothVelocity(int from, int to)
    {
        var (x, y, vx, vy) = (now.X, now.Y, now.Vx, now.Vy);
        for (var i = from; i < to; i++)
        {
            float sumX = 0, sumY = 0;
            foreach (var j in NeighboursOf(i))
            {
                float dx = x[i] - x[j], dy = y[i] - y[j];
                var w = Density(dx * dx + dy * dy);
                sumX += w * (vx[j] - vx[i]);
                sumY += w * (vy[j] - vy[i]);
            }
            shiftX[i] = vx[i] + settings.Viscosity * sumX;
            shiftY[i] = vy[i] + settings.Viscosity * sumY;
        }
    }

    public void Dispose() => pool.Dispose();
}
