using System.Net.Sockets;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>Runs the same scenes on another solver and on this one, and compares where the particles end up.</summary>
public static class Comparison
{
    private const int Steps = 20;
    private const float Tolerance = 0.02f; // in scenes 200 units across; only rounding should differ

    public static readonly string[] Parts = ["gravity", "rigid", "liquid", "bodies", "cluster", "worlds"];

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
            if (Wanted("bodies") && client.Info.MovesBodiesInLiquid) good &= await CompareBodies(client, signals, output, most);
            client.Dispose(); // a solver serves one client at a time
            if (Wanted("cluster") && client.Info.IsNode)
                good &= await CompareAsNode($"{host}:{port}", output, Math.Min(Math.Min(limit, Wire.ParticleLimit), client.Info.ParticlesAsNode));
            if (Wanted("worlds") && client.Info.IsRegionNode) good &= await CompareWorlds($"{host}:{port}", output, limit);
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
        if (client.Info.GravityParticles > most) cases.Add((Math.Min(client.Info.GravityParticles, 2 * most), 6)); // more than fits at once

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

        if (client.Info.GravityParticles < Wire.MostParticles)
        {
            await client.LoadAsync(RandomScene(client.Info.GravityParticles + 1, 0));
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

    /// <summary>
    /// Moving bodies among liquid. As with rigid ones, simple scenes must end up in the same place, and
    /// crowded ones must only behave the same: the middle of each body must be about where it is here.
    /// </summary>
    private static async Task<bool> CompareBodies(
        SolverClient client, System.Collections.Concurrent.BlockingCollection<string> signals, TextWriter output, int most)
    {
        const float spacing = 0.1f;
        static Body Fixed(float x, float y, float halfWidth, float halfHeight, float angle = 0) =>
            new(x, y, angle, halfWidth, halfHeight, 0, 0, 0, 0, 0.6f, 0);
        static Body Box(float x, float y, float half = 0.45f, Material material = Material.Solid, float density = 1) =>
            new(x, y, 0, half, half, 0, 0, 0, density, 0.6f, 0, material);
        static Body Ball(float x, float y, float radius = 0.5f, Material material = Material.Solid, float density = 1) =>
            Box(x, y, radius, material, density) with { HalfHeight = 0 };
        static Body Rope(float fromX, float fromY, float toX, float toY) => new((fromX + toX) / 2, (fromY + toY) / 2, MathF.Atan2(toY - fromY, toX - fromX),
            MathF.Sqrt((toX - fromX) * (toX - fromX) + (toY - fromY) * (toY - fromY)) / 2, 0.05f, 0, 0, 0, 1, 0.5f, 0, Material.Rope);
        static Particle[] Water(float left, float right, float top)
        {
            var random = new Random(3);
            float Shake() => (random.NextSingle() - 0.5f) * 0.1f * spacing;
            return [.. from i in Enumerable.Range(0, (int)((right - left) / spacing + 0.5f)) from j in Enumerable.Range(0, (int)(top / spacing + 0.5f))
                select new Particle(left + (i + 0.5f) * spacing + Shake(), (j + 0.5f) * spacing + Shake(), 0, 0, 1)];
        }
        var floor = Fixed(0, -0.3f, 12, 0.3f);
        Body[] tank = [floor, Fixed(-3.3f, 4, 0.3f, 4), Fixed(3.3f, 4, 0.3f, 4)];

        var good = true;
        output.WriteLine();
        output.WriteLine($"{"bodies among liquid",-28} {"steps",5} {"largest error",13}   in particle spacings");
        foreach (var (name, steps, tolerance, hold, bodies, liquid) in new (string, int, float, PointerState?, Body[], Particle[])[]
        {
            ("solid falling", 40, 0.05f, null, [Box(0, 50) with { Vx = 3, Spin = 5 }, Ball(5, 40) with { Spin = -8 }], []),
            ("jelly falling", 40, 0.05f, null, [Box(0, 50, 0.6f, Material.Soft) with { Vx = 3, Spin = 5 }], []),
            ("box landing", 60, 0.2f, null, [floor, Box(0, 1.2f)], []),
            // Which way it tips over depends on the last bit: nudged by a millionth, it ends up as far off here, too.
            ("box landing on a corner", 60, 2.5f, null, [floor, Box(0, 1.5f) with { Angle = 0.4f }], []),
            ("box sliding down", 60, 0.2f, null, [Fixed(0, 0, 9, 0.5f, 0.6f) with { Friction = 0.1f }, Box(-0.6f, 0.9f) with { Angle = 0.6f, Friction = 0.1f }], []),
            ("jelly landing", 60, 0.3f, null, [floor, Ball(0, 1.5f, 0.7f, Material.Soft)], []),
            ("ball hitting a ball", 40, 0.3f, null, [Ball(-2, 50.1f) with { Vx = 6 }, Ball(0, 50)], []),
            ("ball on a rope", 90, 0.3f, null, [Fixed(0, 6, 0.5f, 0.15f), Rope(0, 6, -2.6f, 4.5f), Ball(-2.6f, 4.5f, 0.5f, Material.Solid, 4)], []),
            ("jelly on a rope", 60, 0.4f, null, [Fixed(0, 6, 0.5f, 0.15f), Rope(0, 6, -2.6f, 4.5f), Ball(-2.6f, 4.5f, 0.5f, Material.Soft)], []),
            ("box held by the mouse", 40, 0.2f, new(true, 0.3f, 5.2f), [floor, Box(0, 5)], []),
            ("jelly held by the mouse", 40, 0.3f, new(true, 0.3f, 5.2f), [floor, Box(0, 5, 0.45f, Material.Soft)], []),
            ("box dropped into liquid", 12, 0.2f, null, [.. tank, Box(0, 1.6f)], Water(-3, 3, 1)),
            ("everything in liquid", 8, 0.2f, null, [.. tank, Box(-1.5f, 1.55f, 0.45f, Material.Soft), Ball(0, 1.6f, 0.5f, Material.Solid, 3), Rope(1, 1.2f, 2.5f, 1.3f)], Water(-3, 3, 1)),
        })
        {
            var world = BodyParticles.MakeWorld(new() { Spacing = spacing, StepsPerFrame = steps, TargetFps = 0, Workers = 6 }, bodies, liquid);
            await client.LoadAsync(world);
            using var solver = new LiquidSolver(world, 1);
            if (hold is { } pointer)
            {
                client.SendPointer(pointer);
                solver.SetPointer(pointer);
            }
            await client.RunAsync(1);
            var frame = await WaitForFrame(client, signals);
            var error = frame.Count == world.Particles.Length && frame.Step == steps ? LargestDifference(solver, frame) / spacing : float.PositiveInfinity;
            var ok = error <= tolerance; // false for NaN
            good &= ok;
            output.WriteLine($"{name,-28} {steps,5} {error,13:0.000000}{(ok ? "" : "   WRONG")}");
            if (hold is not null) client.SendPointer(default);
        }

        // Too large for it, though not for the C# solver: it has to say so and carry on.
        await client.LoadAsync(BodyParticles.MakeWorld(new() { Spacing = spacing }, [Box(0, 9, 3.2f)], []));
        var answer = signals.TryTake(out var refusal, TimeSpan.FromMilliseconds(500)) ? $"refused (\"{refusal}\")" : "accepted";
        output.WriteLine($"A body of {4096} particles: {answer}");

        // Everything at once, for 3 seconds: two sizes, and the smaller one with any number of workers.
        List<Body> Mix(int bodies)
        {
            // Nothing may start inside anything else: that would throw things out of the tank.
            List<Body> all = [.. tank];
            if (bodies <= 10) all.AddRange([Fixed(0, 7, 0.5f, 0.15f), Rope(0, 7, -2, 6), Ball(-2, 6, 0.4f, Material.Solid, 3)]);
            for (var i = 0; i < bodies; i++)
            {
                float x = -2.4f + i % 5 * 1.2f, y = 2 + i / 5 * 1.1f;
                all.Add((i % 4) switch
                {
                    0 => Box(x, y, 0.45f, Material.Soft),
                    1 => Ball(x, y, 0.5f, Material.Solid, 0.5f),
                    2 => Ball(x, y, 0.5f, Material.Soft),
                    _ => Box(x, y, 0.4f, Material.Solid, 2),
                });
            }
            return all;
        }
        output.WriteLine();
        output.WriteLine($"{"particles",9} {"bodies",6} {"workers",7} {"ms per step",11} {"neighbours",10} {"slowest step",12}   behaviour");
        var runs = Enumerable.Range(1, client.Info.Workers).Select(w => (Bodies: 6, Top: 1.5f, Workers: w)).Append((30, 1.5f, client.Info.Workers));
        foreach (var (count, top, workers) in runs)
        {
            const int Frames = 180;
            var world = BodyParticles.MakeWorld(new() { Spacing = spacing, TargetFps = 0, Workers = workers }, [.. Mix(count)], Water(-3, 3, top));
            if (world.Particles.Length > most) continue;
            await client.LoadAsync(world);
            await client.RunAsync(Frames);
            using var solver = new LiquidSolver(world, Math.Min(Wire.MaxWorkers, Environment.ProcessorCount));
            var (ours, frame) = (new Frame(), new Frame());
            var (total, near, slowest, seen) = (0.0, 0.0, 0u, 0);
            var waited = System.Diagnostics.Stopwatch.StartNew();
            while (frame.Step < Frames)
            {
                if (waited.Elapsed.TotalSeconds > 120) throw new TimeoutException("The frames stopped.");
                if (signals.TryTake(out var problem)) throw new ProtocolException(problem);
                if (!client.TryTakeFrame(ref frame)) { await Task.Delay(1); continue; }
                seen++;
                total += frame.ComputeUs / 1000.0;
                near += frame.ForceUs / 1000.0;
                slowest = Math.Max(slowest, frame.ComputeUs);
            }
            for (var i = 0; i < Frames; i++) solver.ComputeFrame(ours);
            var (theirHeight, theirOutside) = Heights(world, frame);
            var (ourHeight, _) = Heights(world, ours);
            var ok = theirOutside <= 0.05f && MathF.Abs(theirHeight - ourHeight) <= 0.1f * ourHeight; // false for NaN
            good &= ok;
            output.WriteLine($"{world.Particles.Length,9} {world.Groups.Length,6} {workers,7} {total / seen,11:0.000} {near / seen,10:0.000} {slowest / 1000.0,12:0.000}   average height {theirHeight:0.000} (here: {ourHeight:0.000}){(theirOutside > 0.05f ? $", {theirOutside:0.00} outside" : "")}{(ok ? "" : "   WRONG")}");
        }
        return good;

        static (float Height, float Outside) Heights(World world, Frame frame)
        {
            float height = 0, outside = 0;
            for (var i = 0; i < frame.Count; i++)
            {
                float x = frame.Positions[i * 2], y = frame.Positions[i * 2 + 1];
                height += y / frame.Count;
                outside = MathF.Max(outside, MathF.Max(MathF.Abs(x) - 3, -y));
            }
            return (height, outside);
        }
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

    /// <summary>
    /// Runs worlds of which the other solver has half, to see that they behave as on this PC alone. Then
    /// lets the shares settle, to see whether two machines are faster than one.
    /// </summary>
    private static async Task<bool> CompareWorlds(string address, TextWriter output, int limit)
    {
        const int Checked = 90, Settling = 60, Measured = 30;
        output.WriteLine();
        output.WriteLine($"{"shared world",-14} {"items",6} {"height",7} {"here",7} {"fastest",8} {"here",7}   {"ms per step",11} {"exchange",8} {"here",7} {"its share",9}");
        using var node = await NodeClient.ConnectAsync(address, TimeSpan.FromSeconds(5));
        var workers = Math.Min(Wire.MaxWorkers, Environment.ProcessorCount);
        var good = true;
        var worlds = new List<(string, World)> { ("soft bodies", Splash(Math.Min(6000, limit))) };
        foreach (var count in new[] { 1000, 3000, 6000 }.Select(n => Math.Min(n, limit)).Distinct()) worlds.Add(("heap", WideHeap(count)));
        foreach (var count in new[] { 8192, 16384, 32768 }.Select(n => Math.Min(n, limit)).Distinct()) worlds.Add(("liquid", WidePool(count)));
        foreach (var (name, world) in worlds)
        {
            Frame theirs = new(), ours = new();
            ISimulation alone = world.Kind == WorldKind.Rigid ? new RigidSolver(world, workers) : new LiquidSolver(world, workers);
            double here = 0, there = 0, exchange = 0;
            var share = 0.0;
            bool ok;
            (float Height, float Fastest) a, b;
            using (alone)
            {
                using (var cluster = WorldCluster.Create(world, workers, [node], output.WriteLine, evenly: true))
                {
                    a = Watch(cluster, theirs);
                    b = Watch(alone, ours);
                    ok = cluster.Machines == 2 && MathF.Abs(a.Height - b.Height) <= 0.03f * b.Height && a.Fastest <= 1.5f * b.Fastest + 1;
                }
                if (ok)
                {
                    using var cluster = WorldCluster.Create(world, workers, [node], output.WriteLine, useAll: true);
                    for (var i = 0; i < Settling + Measured; i++)
                    {
                        cluster.ComputeFrame(theirs);
                        if (i >= Settling) (there, exchange) = (there + theirs.ComputeUs / 1000.0 / Measured, exchange + theirs.ForceUs / 1000.0 / Measured);
                    }
                    for (var i = 0; i < Measured; i++)
                    {
                        alone.ComputeFrame(ours);
                        here += ours.ComputeUs / 1000.0 / Measured;
                    }
                    share = cluster.Machines == 2 ? cluster.Shares[1] : 0;
                    ok = cluster.Machines == 2;
                }
            }
            good &= ok;
            output.WriteLine($"{name,-14} {theirs.Count,6} {a.Height,7:0.000} {b.Height,7:0.000} {a.Fastest,8:0.0} {b.Fastest,7:0.0}   {there,11:0.000} {exchange,8:0.000} {here,7:0.000} {share,9:P0}{(ok ? "" : "   WRONG")}");
            if (!node.Connected) break;
        }
        return good;

        // The average height at the end, and how fast the fastest thing is then.
        static (float, float) Watch(ISimulation solver, Frame frame)
        {
            float[] before = [];
            for (var i = 0; i < Checked; i++)
            {
                if (i == Checked - 1) before = [.. frame.Positions];
                solver.ComputeFrame(frame);
            }
            float height = 0, fastest = 0;
            for (var i = 0; i < frame.Count; i++)
            {
                var at = i * frame.Stride;
                height += frame.Positions[at + 1] / frame.Count;
                fastest = MathF.Max(fastest, 60 * MathF.Max(MathF.Abs(frame.Positions[at] - before[at]), MathF.Abs(frame.Positions[at + 1] - before[at + 1])));
            }
            return (height, float.IsFinite(height) ? fastest : float.PositiveInfinity);
        }

        static Body Fixed(float x, float y, float halfWidth, float halfHeight) => new(x, y, 0, halfWidth, halfHeight, 0, 0, 0, 0, 0.6f, 0);
        static Body[] Trough(float half, float height) =>
            [Fixed(0, -1, half + 2, 1), Fixed(-half - 1, height, 1, height), Fixed(half + 1, height, 1, height)];

        static World WideHeap(int count)
        {
            const int Rows = 20;
            var random = new Random(1);
            var half = (count / Rows + 1) * 0.55f;
            var bodies = Trough(half, 20).ToList();
            for (var i = 0; bodies.Count < count; i++)
            {
                bodies.Add(new((i / Rows + 0.5f) * 1.1f - half, 0.6f + i % Rows * 1.1f, random.NextSingle(), 0.45f, i % 3 == 0 ? 0 : 0.4f,
                    0, 0, 0, 1, 0.6f, 0));
            }
            return new(WorldKind.Rigid, new() { TargetFps = 0 }, [.. bodies], []);
        }

        static Particle[] Water(int columns, int rows, float half) => [.. from c in Enumerable.Range(0, columns) from r in Enumerable.Range(0, rows)
            select new Particle((c + 0.5f + 0.1f * MathF.Sin(r * 7 + c)) * 0.12f - half, (r + 0.5f) * 0.12f, 0, 0, 1)];

        static World WidePool(int count)
        {
            var columns = Math.Max(1, count / 40);
            var half = columns * 0.08f; // there is room to flow
            return new(WorldKind.Liquid, new() { TargetFps = 0 }, Trough(half, 5), Water(columns, 40, half));
        }

        static World Splash(int count)
        {
            var columns = Math.Max(20, count / 25);
            var half = columns * 0.06f;
            var bodies = Trough(half, 5).ToList();
            for (var i = 0; i * 2 < 2 * half - 3; i++)
            {
                var x = i * 2 - half + 1.5f;
                bodies.Add(new(x, 4, i, 0.6f, i % 3 == 0 ? 0 : 0.45f, 0, 0, 0, i % 2 == 0 ? 1 : 0.5f, 0.5f, 0, i % 2 == 0 ? Material.Soft : Material.Solid));
            }
            return BodyParticles.MakeWorld(new() { TargetFps = 0 }, [.. bodies], Water(columns, 20, half));
        }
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
