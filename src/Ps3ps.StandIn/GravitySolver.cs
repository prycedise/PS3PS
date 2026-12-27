using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>
/// All-pairs gravity, organised like the PS3 version: the calling thread plays the PPU (it
/// integrates and hands out work) and each worker thread plays an SPU, computing the
/// accelerations of its own slice of particles against all of them.
/// </summary>
public class GravitySolver : ISimulation
{
    private readonly int count;
    private readonly float gravity, softeningSquared, dt;
    private readonly int stepsPerFrame;

    // Padded to a whole number of SIMD vectors; padding has no mass, so it exerts no force.
    private readonly float[] x, y, vx, vy, mass, ax, ay;
    protected float[] X => x;
    protected float[] Y => y;
    protected float[] Mass => mass;
    protected float[] Ax => ax;
    protected float[] Ay => ay;
    protected int Padded => x.Length;

    private readonly WorkerPool pool;
    private readonly Action<int> accelerateSlice;
    private (int From, int To) range; // what the workers are to do
    private bool started;
    private uint step;

    public GravitySolver(Scene scene, int workers) : this(scene, workers, Vector<float>.Count) { }

    /// <param name="padding">Arrays are padded to a multiple of this and of the SIMD width.</param>
    protected GravitySolver(Scene scene, int workers, int padding)
    {
        var s = scene.Settings;
        count = scene.Particles.Length;
        gravity = s.Gravity;
        softeningSquared = s.Softening * s.Softening;
        dt = s.TimeStep;
        stepsPerFrame = s.StepsPerFrame;

        var lanes = Math.Max(padding, Vector<float>.Count);
        var padded = (count + lanes - 1) / lanes * lanes;
        x = new float[padded];
        y = new float[padded];
        vx = new float[padded];
        vy = new float[padded];
        mass = new float[padded];
        ax = new float[padded];
        ay = new float[padded];
        for (var i = 0; i < count; i++)
            (x[i], y[i], vx[i], vy[i], mass[i]) = scene.Particles[i];

        pool = new WorkerPool(workers);
        accelerateSlice = worker =>
        {
            // Every particle costs the same, so equal slices are balanced.
            var (from, to) = pool.Slice(worker, range.To - range.From);
            AccelerateSlice(range.From + from, range.From + to);
        };
    }

    /// <summary>Works out ax and ay of every particle.</summary>
    protected virtual void ComputeForces() => Accelerate(0, count);

    /// <summary>The accelerations of some of the particles, on all of this PC's workers.</summary>
    protected void Accelerate(int from, int to)
    {
        range = (from, to);
        pool.Run(accelerateSlice);
    }

    public override string ToString() => $"{count} particles, gravity";

    public void SetPointer(PointerState pointer) { }

    /// <summary>Advances one frame's worth of steps and fills in everything but the run id and send time.</summary>
    public virtual void ComputeFrame(Frame frame)
    {
        if (!started) ComputeForces(); // not part of any frame's timings
        started = true;
        pool.ResetTimes();
        long forceTicks = 0;
        var start = Stopwatch.GetTimestamp();
        for (var i = 0; i < stepsPerFrame; i++)
        {
            KickAndDrift();
            var forceStart = Stopwatch.GetTimestamp();
            ComputeForces();
            forceTicks += Stopwatch.GetTimestamp() - forceStart;
            AddScaled(vx, ax, dt / 2);
            AddScaled(vy, ay, dt / 2);
        }
        var total = Stopwatch.GetTimestamp() - start;
        step += (uint)stepsPerFrame;

        frame.Step = step;
        frame.Time = step * dt;
        frame.Count = count;
        frame.Stride = 2;
        pool.Report(frame, forceTicks, total);

        if (frame.Positions.Length < count * 2) frame.Positions = new float[count * 2];
        for (var i = 0; i < count; i++)
        {
            frame.Positions[i * 2] = x[i];
            frame.Positions[i * 2 + 1] = y[i];
        }
    }

    /// <summary>The current state, for checking results.</summary>
    public Particle[] Snapshot()
    {
        var result = new Particle[count];
        for (var i = 0; i < count; i++) result[i] = new(x[i], y[i], vx[i], vy[i], mass[i]);
        return result;
    }

    private void KickAndDrift()
    {
        AddScaled(vx, ax, dt / 2);
        AddScaled(vy, ay, dt / 2);
        AddScaled(x, vx, dt);
        AddScaled(y, vy, dt);
    }

    private static void AddScaled(float[] target, float[] source, float scale)
    {
        var t = MemoryMarshal.Cast<float, Vector<float>>(target.AsSpan());
        var s = MemoryMarshal.Cast<float, Vector<float>>(source.AsSpan());
        for (var i = 0; i < t.Length; i++) t[i] += s[i] * scale;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    private void AccelerateSlice(int from, int to)
    {
        var xs = MemoryMarshal.Cast<float, Vector<float>>(x.AsSpan());
        var ys = MemoryMarshal.Cast<float, Vector<float>>(y.AsSpan());
        var ms = MemoryMarshal.Cast<float, Vector<float>>(mass.AsSpan());
        var softening = new Vector<float>(softeningSquared);

        for (var i = from; i < to; i++)
        {
            var px = new Vector<float>(x[i]);
            var py = new Vector<float>(y[i]);
            var sumX = Vector<float>.Zero;
            var sumY = Vector<float>.Zero;
            for (var j = 0; j < xs.Length; j++)
            {
                var dx = xs[j] - px;
                var dy = ys[j] - py;
                var r2 = dx * dx + dy * dy + softening;
                var pull = ms[j] / (r2 * Vector.SquareRoot(r2));
                sumX += dx * pull;
                sumY += dy * pull;
            }
            ax[i] = gravity * Vector.Sum(sumX);
            ay[i] = gravity * Vector.Sum(sumY);
        }
    }

    public virtual void Dispose() => pool.Dispose();
}
