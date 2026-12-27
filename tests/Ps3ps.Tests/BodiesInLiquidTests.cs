using System.Net;
using Ps3ps.Protocol;
using Ps3ps.StandIn;

namespace Ps3ps.Tests;

/// <summary>Solid and soft bodies and ropes, with and without liquid around them.</summary>
public class BodiesInLiquidTests
{
    private const float S = 0.12f; // particle spacing

    private static Body Wall(float x, float y, float halfWidth, float halfHeight, float angle = 0, float friction = 0.6f) =>
        new(x, y, angle, halfWidth, halfHeight, 0, 0, 0, 0, friction, 0);

    private static readonly Body[] Tank = [Wall(0, -0.3f, 3.6f, 0.3f), Wall(-3.3f, 4, 0.3f, 4), Wall(3.3f, 4, 0.3f, 4)]; // 6 wide, floor at 0

    private static Body Box(float x, float y, float half = 0.48f, float density = 1, Material material = Material.Solid) =>
        new(x, y, 0, half, half, 0, 0, 0, density, 0.6f, 0, material);

    private static Particle[] Water(float top) =>
        [.. from i in Enumerable.Range(0, (int)(6 / S))
            from j in Enumerable.Range(0, (int)(top / S))
            select new Particle(-3 + S * (i + 0.5f), S * (j + 0.5f), 0, 0, 1)];

    /// <summary>Runs a world and gives access to where its moving bodies are.</summary>
    private sealed class Runner : IDisposable
    {
        public readonly World World;
        private readonly LiquidSolver solver;
        private readonly Frame frame = new();

        public Runner(Body[] bodies, Particle[]? liquid = null, WorldSettings? settings = null, int workers = 4)
        {
            World = BodyParticles.MakeWorld(settings ?? new() { Spacing = S }, bodies, liquid ?? []);
            Assert.Null(World.Validate(100, 32768));
            solver = new(World, workers);
        }

        public Runner Run(float seconds, Action? each = null)
        {
            for (var i = 0; i < seconds * 60 - 0.5f; i++)
            {
                solver.ComputeFrame(frame);
                each?.Invoke();
            }
            return this;
        }

        public void Point(bool down, float x, float y) => solver.SetPointer(new(down, x, y));

        public float[] Positions => frame.Positions[..(frame.Count * 2)];

        public (float X, float Y) At(int id) => (frame.Positions[id * 2], frame.Positions[id * 2 + 1]);

        public (float X, float Y)[] Points(int body) =>
            [.. Enumerable.Range(World.Groups[body].First, World.Groups[body].Count).Select(At)];

        public (float X, float Y) Middle(int body)
        {
            var p = Points(body);
            return (p.Average(q => q.X), p.Average(q => q.Y));
        }

        /// <summary>The angle from the first particle to the next corner: 0 for a box that is level.</summary>
        public float Tilt(int body, int corner)
        {
            var p = Points(body);
            return MathF.Atan2(p[corner].Y - p[0].Y, p[corner].X - p[0].X);
        }

        public (float Width, float Height) Size(int body)
        {
            var p = Points(body);
            return (p.Max(q => q.X) - p.Min(q => q.X) + S, p.Max(q => q.Y) - p.Min(q => q.Y) + S);
        }

        public void Dispose() => solver.Dispose();
    }

    [Fact]
    public void ParticlesFillTheShapes()
    {
        var (box, edge, line) = BodyParticles.Fill(Box(5, 5), S);
        Assert.Equal((64, 28, false), (box.Count, edge, line));
        Assert.Equal(0.42, box.Max(p => p.U), 1e-5);
        Assert.Equal(0, box.Sum(p => p.V), 1e-4);

        var (ball, rim, _) = BodyParticles.Fill(new(0, 0, 0, 0.5f, 0, 0, 0, 0, 1, 0, 0), S);
        Assert.All(ball[..rim], p => Assert.Equal(0.44, MathF.Sqrt(p.U * p.U + p.V * p.V), 1e-4));
        var closest = ball.SelectMany((a, i) => ball.Skip(i + 1).Select(b => MathF.Sqrt((a.U - b.U) * (a.U - b.U) + (a.V - b.V) * (a.V - b.V)))).Min();
        Assert.True(closest > 0.95 * S);

        var (rope, _, isLine) = BodyParticles.Fill(Box(0, 0, 1.2f, material: Material.Rope), S);
        Assert.Equal((21, true, -1.2f, 1.2f), (rope.Count, isLine, rope[0].U, rope[^1].U));
        Assert.Single(BodyParticles.Fill(Box(0, 0, 0.01f), S).Points);
    }

    [Fact]
    public void ABodyFallsAndSpinsFreely()
    {
        using var run = new Runner([Box(0, 0) with { Vx = 2, Spin = 3 }]);
        var (x, y) = run.Run(1).Middle(0);
        Assert.Equal(2, x, 0.03);
        Assert.Equal(-5, y, 0.05);
        Assert.Equal(3, run.Tilt(0, 7), 0.05);
    }

    [Theory]
    [InlineData(0.24f)]
    [InlineData(0.48f)]
    [InlineData(1.2f)]
    public void ABoxComesToRestOnTheFloor(float half)
    {
        using var run = new Runner([.. Tank, Box(0, 3, half)]);
        var (x, y) = run.Run(3).Middle(0);
        Assert.Equal(half, y, 0.02);
        Assert.Equal(0, run.Tilt(0, (int)(2 * half / S) - 1), 0.02);
        var later = run.Run(1).Middle(0);
        Assert.Equal(x, later.X, 0.01);
        Assert.Equal(y, later.Y, 0.01);
    }

    [Fact]
    public void AStackStands()
    {
        using var run = new Runner([.. Tank, .. Enumerable.Range(0, 6).Select(i => Box(0, 0.48f + 0.96f * i))]);
        run.Run(6);
        for (var i = 0; i < 6; i++)
        {
            // They settle into each other's bumps by half a particle, sideways and down.
            Assert.Equal(0, run.Middle(i).X, 0.2);
            Assert.InRange(run.Middle(i).Y, 0.48 + 0.92 * i - 0.1, 0.48 + 0.96 * i + 0.05);
        }
    }

    [Theory]
    [InlineData(0.8f, false)] // the slope is 0.36
    [InlineData(0.1f, true)]
    public void FrictionDecidesWhetherABoxSlides(float friction, bool slides)
    {
        const float angle = 0.35f;
        var (sin, cos) = MathF.SinCos(angle);
        using var run = new Runner([Wall(0, 0, 20, 1, angle, friction),
            Box(-sin * 1.48f, cos * 1.48f) with { Angle = angle, Friction = friction }]);
        var before = run.Run(1 / 60f).Middle(0);
        var after = run.Run(1).Middle(0);
        var along = (after.X - before.X) * cos + (after.Y - before.Y) * sin;
        if (slides) Assert.InRange(along, -1.6, -0.9); // without friction it would be 1.7; the formula says 1.25
        else Assert.InRange(along, -0.05, 0.05);
    }

    [Fact]
    public void ACollisionConservesMomentum()
    {
        using var run = new Runner([Box(-2, 0) with { Vx = 5 }, Box(0, 0.3f, 0.96f, 2)], settings: new() { Spacing = S, Gravity = 0 });
        run.Run(1);
        var (a, b) = (run.Middle(0), run.Middle(1));
        run.Run(1);
        var (a2, b2) = (run.Middle(0), run.Middle(1));
        Assert.Equal(5, a2.X - a.X + 8 * (b2.X - b.X), 0.3); // masses 1 and 8
        Assert.Equal(0, a2.Y - a.Y + 8 * (b2.Y - b.Y), 0.3);
        Assert.True(b2.X - b.X > 0.3);
    }

    [Fact]
    public void LightThingsFloatAndHeavyOnesSink()
    {
        using var run = new Runner([.. Tank, Box(-1.5f, 3.2f, density: 0.4f), Box(1.5f, 3.2f, density: 3)], Water(2.4f));
        run.Run(8);
        var level = Enumerable.Range(0, run.World.Groups[0].First).Select(i => run.At(i).Y).Order().ToArray()[^25];
        Assert.InRange(run.Middle(0).Y, level - 0.15, level + 0.35); // 0.1 above it if exactly 0.4 is under water
        Assert.InRange(run.Middle(1).Y, 0.4, 0.75); // on the floor
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(0.5f)]
    [InlineData(1f)]
    public void AJellySquashesAndRecovers(float softness)
    {
        using var run = new Runner([.. Tank, Box(0, 3, 0.6f, 1, Material.Soft) with { Softness = softness }]);
        var flattest = 9f;
        run.Run(1.5f, () => flattest = Math.Min(flattest, run.Size(0).Height));
        Assert.InRange(flattest, 0.3, 1.16 - 0.2 * softness); // a soft one clearly more
        var (width, height) = run.Run(8).Size(0);
        Assert.InRange(height, 1.05, 1.22);
        Assert.InRange(width, 1.17, 1.4);
        Assert.InRange(run.Middle(0).X, -0.3, 0.3);
    }

    [Theory]
    [InlineData(Material.Solid, Material.Solid)]
    [InlineData(Material.Solid, Material.Soft)]
    [InlineData(Material.Soft, Material.Solid)]
    [InlineData(Material.Soft, Material.Soft)]
    public void ThingsDoNotSinkIntoEachOther(Material falling, Material below)
    {
        // Falls 5 onto the other
        using var run = new Runner([.. Tank, Box(0, 0.6f, 0.6f, 1, below), Box(0.2f, 6.7f, 0.5f, 2, falling)]);
        run.Run(4);
        var (a, b) = (run.Points(0), run.Points(1));
        Assert.All(b, p => Assert.True(a.Min(q => MathF.Sqrt((p.X - q.X) * (p.X - q.X) + (p.Y - q.Y) * (p.Y - q.Y))) > 0.6f * S));
        Assert.InRange(run.Middle(1).Y, 0.4, 2); // on top, or fallen off
    }

    [Fact]
    public void BodiesThatStartInsideEachOtherComeApart()
    {
        using var run = new Runner([Box(0, 0, 0.6f), Box(0.3f, 0.1f, 0.5f, 1, Material.Soft)], settings: new() { Spacing = S, Gravity = 0 });
        run.Run(1.5f);
        var (a, b) = (run.Points(0), run.Points(1));
        Assert.All(b, p => Assert.True(a.Min(q => MathF.Sqrt((p.X - q.X) * (p.X - q.X) + (p.Y - q.Y) * (p.Y - q.Y))) > 0.8f * S));
        Assert.InRange(MathF.Abs(run.Middle(1).X - run.Middle(0).X), 0.5, 6); // without exploding
    }

    [Theory]
    [InlineData(Material.Solid)]
    [InlineData(Material.Soft)]
    public void ABodyThatStartsInTheFloorDoesNotShootOut(Material material)
    {
        using var run = new Runner([.. Tank, Box(0, 0.25f, material: material)]);
        var highest = 0f;
        run.Run(3, () => highest = MathF.Max(highest, run.Middle(0).Y));
        Assert.InRange(highest, 0.4, 1.4); // a jelly hops a little
        Assert.Equal(0.48, run.Middle(0).Y, 0.05);
    }

    [Fact]
    public void AJellyStaysSmooth()
    {
        using var run = new Runner([.. Tank, Box(0, 0.6f, 0.6f, 1, Material.Soft) with { Softness = 0.8f }, Box(0.3f, 1.8f, 0.3f, 3)]);
        run.Run(5, () =>
        {
            // Neighbours along the edge stay about as far apart as they were.
            var p = run.Points(0)[..run.World.Groups[0].Edge];
            for (var i = 0; i < p.Length; i++)
            {
                var q = p[(i + 1) % p.Length];
                Assert.InRange(MathF.Sqrt((p[i].X - q.X) * (p[i].X - q.X) + (p[i].Y - q.Y) * (p[i].Y - q.Y)), 0.4f * S, 1.8f * S);
            }
        });
    }

    [Theory]
    [InlineData(0.05f)]
    [InlineData(20f)]
    public void ARopeHoldsWhatHangsFromIt(float density)
    {
        // From inside a beam to the middle of a ball
        var rope = new Body(0, 4, MathF.PI / 2, 2, 0.06f, 0, 0, 0, 0.5f, 0.5f, 0, Material.Rope);
        var ball = new Body(0, 2, 0, 0.5f, 0, 3, 0, 0, density, 0.5f, 0);
        using var run = new Runner([Wall(0, 6.1f, 1, 0.15f), rope, ball]);
        var (left, right, furthest, nearest) = (0f, 0f, 0f, 99f);
        run.Run(6, () =>
        {
            var (x, y) = run.Middle(1);
            var d = MathF.Sqrt(x * x + (y - 6) * (y - 6));
            (left, right, furthest, nearest) = (Math.Min(left, x), Math.Max(right, x), Math.Max(furthest, d), Math.Min(nearest, d));
        });
        Assert.InRange(furthest, 3.9, 4.2); // it does not stretch
        Assert.InRange(nearest, 3.5, 4.1);
        if (density < 1) return; // the rope is heavier, and soon stops it
        Assert.InRange(right, 1.4, 2.1); // and it swings: v^2 / 2g = 0.45 high, 1.8 wide
        Assert.InRange(left, -2.1, -1.2);
    }

    [Theory]
    [InlineData(Material.Solid)]
    [InlineData(Material.Soft)]
    public void ATautRopeDoesNotJerkWhatItIsTiedTo(Material material)
    {
        // From a beam at (0, 6), 3 long, to places in a ball that are between its particles
        foreach (var angle in new[] { 0f, 0.5f, 1.2f, MathF.PI / 2 })
        {
            foreach (var (u, v) in new[] { (0f, 0f), (0.04f, 0f), (-0.04f, 0.03f), (0.21f, -0.13f), (-0.3f, 0.2f) })
            {
                var (sin, cos) = MathF.SinCos(angle);
                float endX = -3 * cos, endY = 6 - 3 * sin;
                var rope = new Body(endX / 2, (endY + 6) / 2, angle, 1.5f, 0.05f, 0, 0, 0, 1, 0.5f, 0, Material.Rope);
                var ball = new Body(endX - u, endY - v, 0, 0.5f, 0, 0, 0, 0, 4, 0.5f, 0, material);
                using var run = new Runner([Wall(0, 6, 0.2f, 0.15f), rope, ball]);
                var (x, y) = run.Run(0.05f).Middle(1);
                var moved = MathF.Sqrt((x - ball.X) * (x - ball.X) + (y - ball.Y) * (y - ball.Y));
                Assert.True(moved < 0.03f, $"moved {moved} at angle {angle}, tied at ({u}, {v})"); // falling freely: 0.0125
            }
        }
    }

    [Fact]
    public void ABridgeSagsButHoldsABox()
    {
        var rope = new Body(0, 3, 0, 2.1f, 0.06f, 0, 0, 0, 1, 0.8f, 0, Material.Rope);
        using var run = new Runner([Wall(-2.5f, 3, 0.5f, 0.3f), Wall(2.5f, 3, 0.5f, 0.3f), rope, Box(0, 3.7f)]);
        Assert.InRange(run.Run(4).Middle(1).Y, 2.4, 3.6);
        var length = run.Points(0).Zip(run.Points(0).Skip(1)).Sum(p => MathF.Sqrt(MathF.Pow(p.First.X - p.Second.X, 2) + MathF.Pow(p.First.Y - p.Second.Y, 2)));
        Assert.InRange(length, 4.1, 4.5);
    }

    [Theory]
    [InlineData(Material.Solid)]
    [InlineData(Material.Soft)]
    public void ThePointerDragsABody(Material material)
    {
        using var run = new Runner([.. Tank, Box(0, 0.5f, material: material)]);
        run.Run(0.5f).Point(true, 0, 0.5f);
        run.Run(0.1f).Point(true, 1.5f, 3);
        var (x, y) = run.Run(3).Middle(0);
        Assert.Equal(1.5, x, 0.25);
        Assert.Equal(3, y, 0.25);
        run.Point(false, 1.5f, 3);
        Assert.Equal(0.48, run.Run(3).Middle(0).Y, 0.1);
    }

    /// <summary>One of everything.</summary>
    private static Body[] Mixture =>
    [
        .. Tank, Box(-2, 3, 0.4f, 0.5f), Box(-0.5f, 3.2f, 0.5f, 0.8f, Material.Soft), Box(-0.4f, 4.6f, 0.4f, 2),
        new(1.5f, 4, 0, 0.5f, 0, 0, 0, 2, 1.5f, 0.3f, 0), new(1.5f, 5, MathF.PI / 2, 1, 0.06f, 0, 0, 0, 1, 0.5f, 0, Material.Rope),
    ];

    [Fact]
    public void EverythingTogetherStaysInTheTankAndCalmsDown()
    {
        using var run = new Runner(Mixture, Water(1.8f));
        run.Run(8);
        for (var i = 0; i < run.Positions.Length / 2; i++)
        {
            Assert.InRange(run.At(i).X, -3.02f, 3.02f);
            Assert.InRange(run.At(i).Y, -0.02f, 9);
        }
        var before = Enumerable.Range(0, 5).Select(run.Middle).ToArray();
        run.Run(1);
        for (var b = 0; b < 5; b++) Assert.InRange(MathF.Abs(run.Middle(b).X - before[b].X) + MathF.Abs(run.Middle(b).Y - before[b].Y), 0, 0.4);
    }

    [Fact]
    public void TheResultDoesNotDependOnWorkerCount()
    {
        float[] Result(int workers)
        {
            using var run = new Runner(Mixture, Water(1.2f), workers: workers);
            return run.Run(1).Positions;
        }
        Assert.Equal(Result(1), Result(6));
    }

    [Fact]
    public void GroupsSurviveTheWireAndBadOnesAreRefused()
    {
        var world = BodyParticles.MakeWorld(new() { Spacing = S }, Mixture, Water(0.3f));
        var back = Wire.DecodeWorld(Wire.EncodeWorld(world));
        Assert.Equal(world.Groups, back.Groups);
        Assert.Equal(world.Particles, back.Particles);
        Assert.Null(back.Validate(100, 8192));

        World With(Group g) => world with { Groups = [g, .. world.Groups[1..]] };
        var first = world.Groups[0];
        foreach (var bad in new[]
        {
            first with { First = -1 }, first with { First = 0 }, first with { Count = 0 }, first with { Count = int.MaxValue },
            first with { Count = first.Count - 1 }, first with { Mass = 0 }, first with { Mass = float.NaN }, first with { Volume = -1 },
            first with { Stiffness = 2 }, first with { Friction = -1 }, first with { Edge = 0 }, first with { Edge = first.Count + 1 }, first with { Material = (Material)3 },
        }) Assert.NotNull(With(bad).Validate(100, 8192));
        Assert.NotNull((world with { Groups = world.Groups[..^1] }).Validate(100, 8192));
        Assert.Contains("too large", BodyParticles.MakeWorld(new(), [Box(0, 0, 9e4f)], []).Validate(100, 8192));
        Assert.Contains("too small", BodyParticles.MakeWorld(new(), [Box(0, 0, float.NaN)], []).Validate(100, 8192));
    }

    [Fact]
    public async Task OnlySolversThatCanAreAsked()
    {
        var world = BodyParticles.MakeWorld(new(), [Box(0, 0, 1, 1, Material.Soft)], []);
        Assert.Contains("PS3 cannot run moving or soft", world.Validate(new SolverInfo("PS3", 8192, 6, 2000, 7, 256)));
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, TimeSpan.FromSeconds(5));
        Assert.Null(world.Validate(client.Info));
    }
}