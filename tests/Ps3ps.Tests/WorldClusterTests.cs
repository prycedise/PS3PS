using System.Net;
using Ps3ps.Protocol;
using Ps3ps.StandIn;

namespace Ps3ps.Tests;

public class WorldClusterTests
{
    private static readonly TimeSpan Timeout = TimeSpan.FromSeconds(5);

    /// <summary>What a PS3 has room for.</summary>
    private static readonly RegionLimits LikePs3 = new(8192, 256, 2000, 240, 2048, 4096, 128);

    private static Body Wall(float x, float y, float halfWidth, float halfHeight) => new(x, y, 0, halfWidth, halfHeight, 0, 0, 0, 0, 0.6f, 0);
    private static Body Box(float x, float y, float half, float density = 1) => new(x, y, 0, half, half, 0, 0, 0, density, 0.6f, 0);

    private static World Towers(int columns, int height = 6) => new(WorldKind.Rigid, new() { TargetFps = 0 },
        [Wall(0, -0.5f, columns, 0.5f), .. from c in Enumerable.Range(0, columns) from i in Enumerable.Range(0, height)
                                          select Box(c * 1.2f - columns * 0.6f, 0.4f + i * 0.8f, 0.4f)], []);

    /// <summary>A trough of liquid that is already level, with these bodies in it.</summary>
    private static World Pool(int columns, int rows, params Body[] bodies)
    {
        const float spacing = 0.12f;
        var half = columns * spacing / 2;
        var random = new Random(1);
        float Shake() => (random.NextSingle() - 0.5f) * 0.01f;
        var liquid = from c in Enumerable.Range(0, columns) from r in Enumerable.Range(0, rows)
                     select new Particle((c + 0.5f) * spacing - half + Shake(), (r + 0.5f) * spacing + Shake(), 0, 0, 1);
        Body[] all = [Wall(0, -0.5f, half + 2, 0.5f), Wall(-half - 1, 5, 1, 6), Wall(half + 1, 5, 1, 6), .. bodies];
        return BodyParticles.MakeWorld(new() { TargetFps = 0 }, all,
            [.. liquid.Where(p => Array.TrueForAll(all, b => b.Distance(p.X, p.Y) > spacing / 2))]);
    }

    private static async Task<(StandInServer[] Servers, NodeClient[] Clients)> Nodes(params RegionLimits[] limits)
    {
        var servers = limits.Select(l => new StandInServer(IPAddress.Loopback, 0, limits: l)).ToArray();
        var clients = await Task.WhenAll(servers.Select(s => NodeClient.ConnectAsync($"127.0.0.1:{s.Port}", Timeout)));
        return (servers, clients);
    }

    private static async Task Share(World world, RegionLimits[] limits, Action<WorldCluster, StandInServer[]> check)
    {
        var (servers, clients) = await Nodes(limits);
        try
        {
            using var cluster = WorldCluster.Create(world, 2, clients, useAll: true);
            Assert.Equal(limits.Length + 1, cluster.Machines);
            check(cluster, servers);
        }
        finally
        {
            foreach (var c in clients) c.Dispose();
            foreach (var s in servers) s.Dispose();
        }
    }

    [Fact]
    public Task TowersStandWhereverTheyAreCut() => Share(Towers(24), [RegionLimits.None, RegionLimits.None], (cluster, _) =>
    {
        var world = Towers(24);
        using var alone = new RigidSolver(world, 2);
        Frame frame = new(), expected = new();
        for (var i = 0; i < 200; i++)
        {
            cluster.ComputeFrame(frame);
            alone.ComputeFrame(expected);
        }
        Assert.Equal((200u, world.Bodies.Length, 4, 3), (frame.Step, frame.Count, frame.Stride, frame.Workers));
        for (var i = 0; i < world.Bodies.Length; i++)
        {
            Assert.Equal(expected.Positions[i * 4], frame.Positions[i * 4], 0.01f);
            Assert.Equal(expected.Positions[i * 4 + 1], frame.Positions[i * 4 + 1], 0.005f);
        }
        Assert.Equal(1, cluster.Shares.Sum(), 1e-9);
        Assert.All(cluster.Shares, s => Assert.InRange(s, 0.01, 0.98));
    });

    [Fact]
    public Task ThingsAreHandedOnWhenTheyCrossACut()
    {
        // A row of discs without gravity, all going the same way at the same speed, and one wall in the way.
        var settings = new WorldSettings { Gravity = 0, TargetFps = 0 };
        var world = new World(WorldKind.Rigid, settings, [.. Enumerable.Range(0, 60).Select(i =>
            new Body(i * 2, i % 3 * 3, 0, 0.5f, 0, 20, 0, 1, 1, 0, 0))], []);
        return Share(world, [RegionLimits.None, RegionLimits.None], (cluster, _) =>
        {
            var frame = new Frame();
            for (var i = 0; i < 300; i++) cluster.ComputeFrame(frame);
            for (var i = 0; i < 60; i++) Assert.Equal(i * 2 + 100, frame.Positions[i * 4], 0.05f);
        });
    }

    [Fact]
    public Task RigidBodiesSpillOverWhenANodeIsFull() => Share(Towers(60), [LikePs3 with { Bodies = 100 }], (cluster, _) =>
    {
        var frame = new Frame();
        for (var i = 0; i < 60; i++) cluster.ComputeFrame(frame);
        Assert.Equal(2, cluster.Machines); // it would have been lost, had it been given too much
        Assert.InRange(cluster.Shares[1], 0.05, 100.0 / 360);
    });

    [Fact]
    public Task LiquidStaysLevel() => Share(Pool(120, 20), [RegionLimits.None, LikePs3 with { Particles = 1200 }], (cluster, _) =>
    {
        var world = Pool(120, 20);
        using var alone = new LiquidSolver(world, 2);
        Frame frame = new(), expected = new();
        for (var i = 0; i < 100; i++)
        {
            cluster.ComputeFrame(frame);
            alone.ComputeFrame(expected);
        }
        Assert.Equal(3, cluster.Machines);
        Assert.All(cluster.Shares, s => Assert.InRange(s, 0.01, 0.98));
        static float Height(Frame f, int from, int to) => Enumerable.Range(0, f.Count)
            .Where(i => f.Positions[i * 2] >= from && f.Positions[i * 2] < to).Average(i => f.Positions[i * 2 + 1]);
        for (var x = -7; x < 7; x++) Assert.Equal(Height(expected, x, x + 1), Height(frame, x, x + 1), 0.08f);
    });

    /// <summary>Deep liquid presses hard on the edge of what a machine is given. None of that may reach its region.</summary>
    [Theory]
    [InlineData(4)]
    [InlineData(8)]
    public Task DeepLiquidHasNoSeams(int substeps)
    {
        var world = Pool(240, 80);
        world = world with { Settings = world.Settings with { Substeps = substeps } };
        return Share(world, [RegionLimits.None], (cluster, _) =>
        {
            using var alone = new LiquidSolver(world, 2);
            Frame ours = new(), theirs = new();
            for (var i = 0; i < 5; i++) // rounding differences double with every step, so not for long
            {
                cluster.ComputeFrame(theirs);
                alone.ComputeFrame(ours);
            }
            Assert.InRange(cluster.Shares[1], 0.1, 0.9);
            var furthest = 0f;
            for (var i = 0; i < ours.Count * 2; i++) furthest = MathF.Max(furthest, MathF.Abs(ours.Positions[i] - theirs.Positions[i]));
            Assert.InRange(furthest / world.Settings.Spacing, 0, 0.01f);
        });
    }

    [Fact]
    public Task BodiesAreNeverCut()
    {
        Body[] bodies =
        [
            new(-4, 3, 0.2f, 0.6f, 0.4f, 0, 0, 0, 1, 0.5f, 0, Material.Soft), new(0, 3, 0, 3, 0.2f, 0, 0, 0, 0.4f, 0.5f, 0),
            Box(3, 8, 0.3f, 0), new(3, 7, MathF.PI / 2, 1, 0.06f, 0, 0, 0, 1, 0.5f, 0, Material.Rope), Box(3, 5.8f, 0.4f, 2),
        ];
        var world = Pool(100, 12, bodies);
        return Share(world, [LikePs3, LikePs3], (cluster, _) =>
        {
            var frame = new Frame();
            for (var i = 0; i < 150; i++) cluster.ComputeFrame(frame);
            Assert.Equal(3, cluster.Machines);
            foreach (var g in world.Groups)
            {
                // Solids keep their shape exactly, and the others roughly.
                var most = g.Material == Material.Solid ? 0.002f : 0.15f;
                var (first, last) = (g.First, g.First + g.Count - 1);
                float Apart(Func<int, (float X, float Y)> at) =>
                    MathF.Sqrt(MathF.Pow(at(first).X - at(last).X, 2) + MathF.Pow(at(first).Y - at(last).Y, 2));
                Assert.Equal(Apart(i => (world.Particles[i].X, world.Particles[i].Y)),
                    Apart(i => (frame.Positions[i * 2], frame.Positions[i * 2 + 1])), most);
            }
            // The weight still hangs from the rope.
            var weight = world.Groups[^1];
            Assert.InRange(frame.Positions[weight.First * 2 + 1], 4.5f, 6);
        });
    }

    [Fact]
    public Task FixedBodiesBeyondANodesLimitAreLeftOutWhereItDoesNotLook()
    {
        // A floor of 400 pieces. If one were missing where it matters, the liquid would leak out.
        var world = Pool(200, 5);
        world = world with { Bodies = [.. world.Bodies[1..], .. Enumerable.Range(0, 400).Select(i => Wall(-13 + i * 0.065f, -0.2f, 0.05f, 0.2f))] };
        return Share(world, [LikePs3 with { Particles = 500 }], (cluster, _) =>
        {
            var frame = new Frame();
            for (var i = 0; i < 100; i++) cluster.ComputeFrame(frame);
            Assert.Equal(2, cluster.Machines);
            Assert.True(cluster.Shares[1] > 0.05);
            for (var i = 0; i < frame.Count; i++) Assert.True(frame.Positions[i * 2 + 1] > 0);
        });
    }

    [Theory]
    [InlineData(WorldKind.Rigid)]
    [InlineData(WorldKind.Liquid)]
    public Task TheMouseReachesWhateverMachineHasTheThing(WorldKind kind)
    {
        // Something light at either end, held in turn and lifted.
        var world = kind == WorldKind.Rigid ? Towers(24, 1) : Pool(150, 6, Box(-6, 2, 0.3f, 0.5f), Box(6, 2, 0.3f, 0.5f));
        return Share(world, [RegionLimits.None, RegionLimits.None], (cluster, _) =>
        {
            var frame = new Frame();
            for (var i = 0; i < 30; i++) cluster.ComputeFrame(frame);
            int[] things = kind == WorldKind.Rigid ? [1, 24] : [world.Groups[0].First, world.Groups[1].First];
            foreach (var thing in things)
            {
                var (x, y, _, _, _) = cluster.Motion(thing);
                cluster.SetPointer(new(true, x, y));
                for (var i = 0; i < 90; i++)
                {
                    cluster.SetPointer(new(true, x, y + 3 * MathF.Min(1, i / 60f)));
                    cluster.ComputeFrame(frame);
                }
                Assert.Equal(y + 3, cluster.Motion(thing).Y, 0.5f);
                cluster.SetPointer(default);
            }
        });
    }

    [Theory]
    [InlineData(WorldKind.Rigid)]
    [InlineData(WorldKind.Liquid)]
    public Task CarriesOnWithoutALostNode(WorldKind kind)
    {
        var world = kind == WorldKind.Rigid ? Towers(24) : Pool(80, 10);
        return Share(world, [RegionLimits.None, RegionLimits.None], (cluster, servers) =>
        {
            var frame = new Frame();
            for (var i = 0; i < 40; i++) cluster.ComputeFrame(frame);
            servers[0].Dispose();
            for (var i = 0; i < 40; i++) cluster.ComputeFrame(frame);
            Assert.Equal((2, 80u), (cluster.Machines, frame.Step));
            Assert.Equal(1, cluster.Shares.Sum(), 1e-9);
            servers[1].Dispose();
            for (var i = 0; i < 40; i++) cluster.ComputeFrame(frame);
            Assert.Equal((1, 120u), (cluster.Machines, frame.Step));
            if (kind == WorldKind.Rigid)
                for (var i = 0; i < world.Bodies.Length; i++) Assert.Equal(world.Bodies[i].Y, frame.Positions[i * 4 + 1], 0.05f);
        });
    }

    [Theory]
    [InlineData(WorldKind.Rigid)]
    [InlineData(WorldKind.Liquid)]
    public async Task ServesTheDesignerLikeAnyOtherSolver(WorldKind kind)
    {
        using var node = new StandInServer(IPAddress.Loopback, 0);
        using var server = new StandInServer(IPAddress.Loopback, 0, nodes: [$"127.0.0.1:{node.Port}"]);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, Timeout);
        client.Start();
        var world = kind == WorldKind.Rigid ? Towers(20) : Pool(60, 10, Box(0, 2, 0.3f));
        Assert.Null(world.Validate(client.Info));
        for (var run = 0; run < 2; run++) // the nodes are kept for the next run
        {
            await client.LoadAsync(world);
            await client.RunAsync(1);
            var frame = await Next(client);
            Assert.Equal((2, 1u), (frame.Workers, frame.Step));
            Assert.Equal(kind == WorldKind.Rigid ? world.Bodies.Length : world.Particles.Length, frame.Count);
        }
    }

    private static async Task<Frame> Next(SolverClient client)
    {
        var frame = new Frame();
        var deadline = DateTime.UtcNow + Timeout;
        while (!client.TryTakeFrame(ref frame))
        {
            Assert.True(DateTime.UtcNow < deadline);
            await Task.Delay(1);
        }
        return frame;
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public async Task WithoutLimitsLargeScenesRun(bool asCluster)
    {
        using var node = new StandInServer(IPAddress.Loopback, 0);
        using var server = new StandInServer(IPAddress.Loopback, 0, nodes: asCluster ? [$"127.0.0.1:{node.Port}"] : null, unlimited: true);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, Timeout);
        client.Start();
        Assert.Equal((Wire.MostParticles, Wire.MostBodies), (client.Info.MaxParticles, client.Info.BodiesIn(WorldKind.Rigid)));
        foreach (var world in new[] { Pool(4000, 25), Towers(3000, 4) })
        {
            Assert.Null(world.Validate(client.Info));
            Assert.NotNull(world.Validate(Wire.BodyLimit, Wire.ParticleLimit));
            await client.LoadAsync(world);
            await client.RunAsync(1);
            Assert.Equal(Math.Max(world.Particles.Length, world.Bodies.Length), (await Next(client)).Count);
        }
    }

    [Fact]
    public async Task WithLimitsLargeMessagesAreRefused()
    {
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, Timeout);
        var lost = new TaskCompletionSource();
        client.Disconnected += _ => lost.TrySetResult();
        client.Start();
        try { await client.LoadAsync(Pool(4000, 25)); }
        catch (IOException) { }
        await lost.Task.WaitAsync(Timeout);
    }

    [Fact]
    public void StepLayoutIsAsDocumented()
    {
        byte[] b = [];
        var step = new RegionStep { Count = 3, Liquid = 2, LiquidWanted = 1, Held = -1, Pointer = new(true, 1, 2) };
        for (var i = 0; i < 12; i++) step.Need(12)[i] = i;
        Assert.Equal(64 + 48, Wire.EncodeStep(step, WorldKind.Liquid, 7, ref b));
        Assert.Equal("00000007" + "00000003" + "00000002" + "00000001" + "00000000" + "FFFFFFFF", Convert.ToHexString(b.AsSpan(0, 24)));
        Assert.Equal("00000001" + "3F800000" + "40000000", Convert.ToHexString(b.AsSpan(40, 12)));
        var got = new RegionStep();
        Assert.Equal(7u, Wire.DecodeStep(b.AsSpan(0, 112), WorldKind.Liquid, got));
        Assert.Equal((3, 2, 1, -1), (got.Count, got.Liquid, got.LiquidWanted, got.Held));

        got.ComputeUs = 9;
        for (var i = 0; i < 12; i++) got.State[i] += 100;
        Assert.Equal(32 + 32, Wire.EncodeState(got, WorldKind.Liquid, 7, ref b)); // without the second particle
        Assert.Equal("00000007" + "00000002" + "00000009", Convert.ToHexString(b.AsSpan(0, 12)));
        Wire.DecodeState(b.AsSpan(0, 64), WorldKind.Liquid, 7, step);
        Assert.Equal([100, 101, 102, 103, 4, 5, 6, 7, 108, 109, 110, 111], step.State[..12]);

        step = new RegionStep { Count = 1 };
        step.Changes.Add((5, Box(1, 2, 3)));
        step.Need(8)[7] = 1;
        Assert.Equal(64 + 48 + 32, Wire.EncodeStep(step, WorldKind.Rigid, 1, ref b));
        Assert.Equal("00000005", Convert.ToHexString(b.AsSpan(64 + 44, 4)));
        Assert.Equal("3F800000", Convert.ToHexString(b.AsSpan(64 + 48 + 28, 4)));
        Wire.DecodeStep(b.AsSpan(0, 144), WorldKind.Rigid, got);
        Assert.Equal((5, Box(1, 2, 3)), got.Changes[0]);
        Assert.Equal(LikePs3, Wire.DecodeLimits(Wire.EncodeLimits(LikePs3)));
    }
}