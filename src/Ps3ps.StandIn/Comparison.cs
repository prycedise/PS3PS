using System.Net.Sockets;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>Runs the same scenes on another solver and on this one, and compares where the particles end up.</summary>
public static class Comparison
{
    private const int Steps = 20;
    private const float Tolerance = 0.02f; // in scenes 200 units across; only rounding should differ

    public static readonly string[] Parts = ["gravity", "rigid", "liquid", "cluster"];

    /// <summary>Returns whether everything matched. Checks one of the <see cref="Parts"/>, or all of them.</summary>
    public static async Task<bool> RunAsync(string host, int port, TextWriter output, int limit = int.MaxValue, string? only = null)
    {
        bool Wanted(string part) => only is null || only == part;
        try
        {
            using var client = await SolverClient.ConnectAsync(host, port, TimeSpan.FromSeconds(5));
            var signals = new System.Collections.Concurrent.BlockingCollection<string>();
            var lost = false;
            client.ErrorReceived += signals.Add;
            client.Disconnected += reason => { lost = true; signals.Add(reason); };
            client.Start();
            output.WriteLine($"{client.Info.Name}: up to {client.Info.MaxParticles} particles, {client.Info.Workers} workers");

            var good = true;
            var most = Math.Min(limit, client.Info.MaxParticles);
            if (Wanted("gravity")) good &= await CompareGravity(client, signals, output, most, () => lost);
            if (Wanted("rigid") && client.Info.Supports(WorldKind.Rigid)) good &= await CompareRigid(client, signals, output, limit);
            if (Wanted("liquid") && client.Info.Supports(WorldKind.Liquid)) good &= await CompareLiquids(client, signals, output, most);
            if (Wanted("cluster") && client.Info.IsNode)
            {
                client.Dispose(); // a solver serves one client at a time
                good &= await CompareAsNode($"{host}:{port}", output, Math.Min(limit, client.Info.ParticlesAsNode));
            }
            output.WriteLine(good ? "All results match." : "Some results do not match.");
            return good;
        }
        catch (Exception e) when (e is SocketException or IOException or TimeoutException or ProtocolException or ObjectDisposedException)
        {
            output.WriteLine($"Failed: {e.Message}");
            return false;
        }
    }

    private static async Task<bool> CompareGravity(SolverClient client,
        System.Collections.Concurrent.BlockingCollection<string> signals, TextWriter output, int most, Func<bool> lost)
    {
        output.WriteLine($"{"particles",9} {"workers",7} {"largest error",13} {"ms per step",11} {"G interactions/s",16}");
        var good = true;
        var cases = new List<(int Count, int Workers)> { (1, 6), (2, 1), (33, 6), (Math.Min(1000, most), 6) };
        for (var w = 1; w <= client.Info.Workers; w++) cases.Add((most, w));

        foreach (var (count, workers) in cases)
        {
            var scene = RandomScene(count, workers);
            await client.LoadAsync(scene);
            await client.RunAsync(1);
            var frame = await WaitForFrame(client, signals);
            var error = LargestDifference(scene, frame);
            var ok = error <= Tolerance; // false for NaN
            good &= ok;
            var speed = (double)Steps * count * count / Math.Max(1, frame.ForceUs) / 1000;
            output.WriteLine($"{count,9} {frame.Workers,7} {error,13:0.000000} {frame.ComputeUs / 1000.0 / Steps,11:0.000} {speed,16:0.00}{(ok ? "" : "   WRONG")}");
        }

        if (client.Info.MaxParticles < Wire.ParticleLimit)
        {
            await client.LoadAsync(RandomScene(client.Info.MaxParticles + 1, 0));
            var refused = signals.TryTake(out var answer, TimeSpan.FromSeconds(5)) && !lost();
            output.WriteLine(refused ? $"Too many particles: refused correctly (\"{answer}\")" : $"Too many particles: NOT refused correctly ({answer})");
            good &= refused;
        }
        return good;
    }

    /// <summary>
    /// Simple scenes must end up in the same place. In crowded ones the order in which contacts are
    /// solved makes a difference, so there both solvers only have to do what the scene is about.
    /// </summary>
    private static async Task<bool> CompareRigid(
        SolverClient client, System.Collections.Concurrent.BlockingCollection<string> signals, TextWriter output, int limit)
    {
        const float ramp = 0.35f;
        static Body Box(float x, float y, float half = 0.5f) => new(x, y, 0, half, half, 0, 0, 0, 1, 0.6f, 0);
        static Body Ball(float x, float y, float radius = 0.5f) => new(x, y, 0, radius, 0, 0, 0, 0, 1, 0.6f, 0);
        var ground = new Body(0, -1, 0, 200, 1, 0, 0, 0, 0, 0.6f, 0);
        var slope = new Body(0, 0, ramp, 30, 1, 0, 0, 0, 0, 0.6f, 0);
        var onSlope = Box(-MathF.Sin(ramp) * 1.5f, MathF.Cos(ramp) * 1.5f) with { Angle = ramp };

        var good = true;
        output.WriteLine();
        output.WriteLine($"{"rigid",-24} {"largest error",13}");
        foreach (var (name, steps, tolerance, hold, bodies) in new (string, int, float, PointerState?, Body[])[]
        {
            ("falling", 60, 0.002f, null, [Box(0, 100) with { Vx = 3, Spin = 9 }, Ball(5, 90) with { Spin = -20 }, Box(9, 9)]),
            ("box landing on a corner", 120, 0.02f, null, [ground, Box(0, 3) with { Angle = 0.5f }]),
            ("ball bouncing", 150, 0.02f, null, [ground, Ball(0, 5) with { Bounce = 0.8f, Spin = 5 }]),
            ("box held by friction", 120, 0.005f, null, [slope, onSlope]),
            ("box sliding", 120, 0.02f, null, [slope with { Friction = 0.2f }, onSlope with { Friction = 0.2f }]),
            ("ball rolling", 120, 0.02f, null, [slope, onSlope with { HalfHeight = 0 }]),
            ("ball hitting a box", 60, 0.02f, null, [Ball(-10, 0.2f, 0.3f) with { Vx = 25 }, Box(0, 0)]),
            ("box hitting a ball", 60, 0.02f, null, [Box(-10, 0.2f, 0.3f) with { Vx = 25 }, Ball(0, 0)]),
            ("wall in the way", 60, 0.02f, null, [new(0, 0, 0, 0.1f, 10, 0, 0, 0, 0, 0.6f, 0), Ball(-10, 4, 0.3f) with { Vx = 60, Bounce = 0.5f }]),
            ("box held by the mouse", 120, 0.02f, new(true, 0.3f, 5.2f), [ground, Box(0, 5)]),
        })
        {
            var world = new World(WorldKind.Rigid, new() { StepsPerFrame = steps, TargetFps = 0, Workers = 6 }, bodies, []);
            await client.LoadAsync(world);
            using var solver = new RigidSolver(world, 1);
            if (hold is { } pointer)
            {
                client.SendPointer(pointer);
                client.SendPointer(pointer with { X = pointer.X + 2 });
                solver.SetPointer(pointer);
                solver.SetPointer(pointer with { X = pointer.X + 2 });
            }
            await client.RunAsync(1);
            var frame = await WaitForFrame(client, signals);
            var error = frame.Count == bodies.Length && frame.Stride == 4 && frame.Step == steps
                ? LargestDifference(solver, frame) : float.PositiveInfinity;
            var ok = error <= tolerance; // false for NaN
            good &= ok;
            output.WriteLine($"{name,-24} {error,13:0.000000}{(ok ? "" : "   WRONG")}");
            if (hold is not null) client.SendPointer(default);
        }

        // A pyramid of boxes must stand; a heap must stay in its box and settle about as high.
        var most = Math.Min(limit, client.Info.BodiesIn(WorldKind.Rigid));
        var rows = 1;
        while ((rows + 1) * (rows + 2) / 2 + 1 <= Math.Min(most, 1831)) rows++;
        var pyramid = new List<Body> { ground };
        for (var row = 0; row < rows; row++)
            for (var i = 0; i < rows - row; i++) pyramid.Add(Box((i - (rows - row) / 2f) * 1.05f, 0.5f + row));
        var random = new Random(1);
        var width = MathF.Sqrt(most) / 2;
        List<Body> heap = [ground, new(-width - 1, 100, 0, 1, 100, 0, 0, 0, 0, 0.6f, 0), new(width + 1, 100, 0, 1, 100, 0, 0, 0, 0, 0.6f, 0)];
        for (var i = 0; heap.Count < most; i++)
        {
            var columns = (int)(width * 2 / 1.1f);
            var body = Box((i % columns + 0.6f) * 1.1f - width, 1 + i / columns * 1.1f, 0.25f + 0.2f * random.NextSingle());
            heap.Add(i % 3 == 0 ? body with { HalfHeight = 0 } : body with { Angle = random.NextSingle() * 6, HalfHeight = body.HalfWidth * (0.5f + random.NextSingle() / 2) });
        }

        output.WriteLine();
        output.WriteLine($"{"rigid",-9} {"bodies",6} {"workers",7} {"ms per step",11} {"collision",9} {"slowest step",12}   behaviour");
        for (var w = 1; w <= client.Info.Workers; w++)
        {
            good &= await Crowd("pyramid", pyramid, w, 120, frame =>
            {
                var furthest = 0f;
                for (var i = 0; i < pyramid.Count; i++)
                    furthest = MathF.Max(furthest, MathF.Abs(frame.Positions[i * 4] - pyramid[i].X) + MathF.Abs(frame.Positions[i * 4 + 1] - pyramid[i].Y));
                return (furthest, $"moved at most {furthest:0.000}");
            }, (theirs, ours) => theirs <= ours * 1.5f + 0.1f);
        }
        good &= await Crowd("heap", heap, 6, 360, frame =>
        {
            float height = 0, outside = 0;
            for (var i = 3; i < heap.Count; i++)
            {
                height += frame.Positions[i * 4 + 1] / (heap.Count - 3);
                outside = MathF.Max(outside, MathF.Max(MathF.Abs(frame.Positions[i * 4]) - width, -frame.Positions[i * 4 + 1]));
            }
            return (outside > 0 ? float.NaN : height, $"average height {height:0.000}{(outside > 0 ? ", some got out" : "")}");
        }, (theirs, ours) => MathF.Abs(theirs - ours) <= 0.04f * ours);
        return good;

        async Task<bool> Crowd(string name, List<Body> bodies, int workers, int frames,
            Func<Frame, (float Value, string Text)> measure, Func<float, float, bool> agree)
        {
            var world = new World(WorldKind.Rigid, new() { TargetFps = 0, Workers = workers }, [.. bodies], []);
            await client.LoadAsync(world);
            await client.RunAsync((uint)frames);
            var frame = new Frame();
            client.TakeTimings();
            var (total, collision, slowest) = (0.0, 0.0, 0u);
            // Every frame arrives, though the client may only keep the newest.
            var seen = 0;
            var waited = System.Diagnostics.Stopwatch.StartNew();
            while (frame.Step < frames)
            {
                if (waited.Elapsed.TotalSeconds > 60) throw new TimeoutException("The frames stopped.");
                if (signals.TryTake(out var problem)) throw new ProtocolException(problem);
                if (!client.TryTakeFrame(ref frame)) { await Task.Delay(1); continue; }
                seen++;
                total += frame.ComputeUs / 1000.0;
                collision += frame.ForceUs / 1000.0;
                slowest = Math.Max(slowest, frame.ComputeUs);
            }
            using var solver = new RigidSolver(world, Math.Min(Wire.MaxWorkers, Environment.ProcessorCount));
            var ours = new Frame();
            for (var i = 0; i < frames; i++) solver.ComputeFrame(ours);
            var (theirValue, theirText) = measure(frame);
            var (ourValue, ourText) = measure(ours);
            var ok = agree(theirValue, ourValue); // false for NaN
            output.WriteLine($"{name,-9} {bodies.Count,6} {frame.Workers,7} {total / seen,11:0.000} {collision / seen,9:0.000} {slowest / 1000.0,12:0.000}   {theirText} (here: {ourText}){(ok ? "" : "   WRONG")}");
            return ok;
        }
    }

    private const int LiquidSteps = 5;
    private const float LiquidTolerance = 0.1f; // in particle spacings

    private static async Task<bool> CompareLiquids(
        SolverClient client, System.Collections.Concurrent.BlockingCollection<string> signals, TextWriter output, int most)
    {
        output.WriteLine();
        output.WriteLine($"{"liquid",9} {"workers",7} {"largest error",13} {"ms per step",11} {"sorting ms",10}");
        var good = true;
        var cases = new List<(int Count, int Workers)> { (1, 6), (33, 6), (Math.Min(1000, most), 6) };
        for (var w = 1; w <= client.Info.Workers; w++) cases.Add((most, w));
        foreach (var (count, workers) in cases)
        {
            var world = Tank(count, workers);
            await client.LoadAsync(world);
            await client.RunAsync(1);
            var frame = await WaitForFrame(client, signals);
            var error = float.PositiveInfinity;
            if (frame.Count == world.Particles.Length && frame.Step == LiquidSteps)
            {
                using var solver = new LiquidSolver(world, Math.Min(Wire.MaxWorkers, Environment.ProcessorCount));
                error = LargestDifference(solver, frame) / world.Settings.Spacing;
            }
            var ok = error <= LiquidTolerance; // false for NaN
            good &= ok;
            output.WriteLine($"{frame.Count,9} {frame.Workers,7} {error,13:0.000000} {frame.ComputeUs / 1000.0 / LiquidSteps,11:0.000} {frame.ForceUs / 1000.0 / LiquidSteps,10:0.000}{(ok ? "" : "   WRONG")}");
        }
        return good;
    }

    /// <summary>Runs scenes shared with the other solver, and on this PC alone.</summary>
    private static async Task<bool> CompareAsNode(string address, TextWriter output, int most)
    {
        output.WriteLine();
        output.WriteLine($"{"cluster",9} {"largest error",13} {"ms per step",11} {"this PC alone",13} {"its share",9}");
        using var node = await NodeClient.ConnectAsync(address, TimeSpan.FromSeconds(5));
        var workers = Math.Min(Wire.MaxWorkers, Environment.ProcessorCount);
        var good = true;
        foreach (var count in new[] { 100, 1000, 8192, 16384, most }.Select(n => Math.Min(n, most)).Distinct())
        {
            var scene = RandomScene(count, 0);
            using var alone = new GravitySolver(scene, workers);
            using var cluster = new ClusterSolver(scene, workers, [node], useAll: true);
            Frame a = new(), b = new();
            alone.ComputeFrame(a);
            cluster.ComputeFrame(b);
            var error = 0f;
            for (var i = 0; i < count * 2; i++) error = MathF.Max(error, MathF.Abs(a.Positions[i] - b.Positions[i]));
            var ok = error <= Tolerance && cluster.Machines == 2;
            good &= ok;
            if (cluster.Machines == 2 && count >= 1000)
            {
                // The shares have settled by now, so this is the speed to expect.
                alone.ComputeFrame(a);
                cluster.ComputeFrame(b);
            }
            output.WriteLine($"{count,9} {error,13:0.000000} {b.ComputeUs / 1000.0 / Steps,11:0.000} {a.ComputeUs / 1000.0 / Steps,13:0.000} {(cluster.Machines == 2 ? cluster.Shares[1] : 0),9:P0}{(ok ? "" : "   WRONG")}");
            if (cluster.Machines != 2) break;
        }
        return good;
    }

    /// <summary>A block of liquid about to fall on some obstacles.</summary>
    private static World Tank(int count, int workers)
    {
        var settings = new WorldSettings { StepsPerFrame = LiquidSteps, TargetFps = 0, Workers = workers };
        var size = settings.Spacing;
        static Body Fixed(float x, float y, float halfWidth, float halfHeight, float angle) =>
            new(x, y, angle, halfWidth, halfHeight, 0, 0, 0, 0, 0.6f, 0);
        Body[] bodies =
        [
            Fixed(0, -0.15f, 10, 0.15f, 0), Fixed(-6.15f, 8, 0.15f, 8, 0),
            Fixed(-3, 0.3f, 0.6f, 0, 0), Fixed(1, 0.5f, 1.2f, 0.12f, 0.5f), Fixed(-5, 0.6f, 0.3f, 0.3f, 0.8f),
        ];
        var random = new Random(count);
        var rows = (int)MathF.Ceiling(MathF.Sqrt(count));
        float Shake() => (random.NextSingle() - 0.5f) * 0.1f * size;
        var particles = new Particle[count];
        for (var i = 0; i < count; i++)
            particles[i] = new(-5.9f + size * (i / rows) + Shake(), 1.3f + size * (i % rows) + Shake(), 1, -4, 1);
        return new(WorldKind.Liquid, settings, bodies, particles);
    }

    private static Scene RandomScene(int count, int workers)
    {
        var random = new Random(count);
        float Next(float range) => (random.NextSingle() * 2 - 1) * range;
        var particles = new Particle[count];
        for (var i = 0; i < count; i++)
            particles[i] = new(Next(100), Next(100), Next(5), Next(5), (0.5f + random.NextSingle()) * 1000 / Math.Max(1000, count));
        return new(new() { StepsPerFrame = Steps, TargetFps = 0, Workers = workers }, particles);
    }

    private static async Task<Frame> WaitForFrame(SolverClient client, System.Collections.Concurrent.BlockingCollection<string> signals)
    {
        var frame = new Frame();
        var deadline = DateTime.UtcNow.AddSeconds(20);
        while (DateTime.UtcNow < deadline)
        {
            if (client.TryTakeFrame(ref frame)) return frame;
            if (signals.TryTake(out var problem)) throw new ProtocolException(problem);
            await Task.Delay(1);
        }
        throw new TimeoutException("No frame arrived.");
    }

    private static float LargestDifference(Scene scene, Frame theirs)
    {
        if (theirs.Count != scene.Particles.Length || theirs.Step != Steps) return float.PositiveInfinity;
        using var solver = new GravitySolver(scene, Math.Min(Wire.MaxWorkers, Environment.ProcessorCount));
        return LargestDifference(solver, theirs);
    }

    private static float LargestDifference(ISimulation solver, Frame theirs)
    {
        var ours = new Frame();
        solver.ComputeFrame(ours);
        var largest = 0f;
        for (var i = 0; i < theirs.Count * theirs.Stride; i++)
            largest = MathF.Max(largest, MathF.Abs(theirs.Positions[i] - ours.Positions[i])); // MathF.Max keeps NaN
        return largest;
    }
}
