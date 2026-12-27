using System.Net;
using Ps3ps.Protocol;
using Ps3ps.StandIn;

namespace Ps3ps.Tests;

public class WorldTests
{
    private static readonly Body Ground = new(0, -1, 0, 50, 1, 0, 0, 0, 0, 0.6f, 0); // its top is y = 0

    private static Body Box(float x, float y, float half = 0.5f, float friction = 0.6f, float bounce = 0) =>
        new(x, y, 0, half, half, 0, 0, 0, 1, friction, bounce);

    private static Body Ball(float x, float y, float radius = 0.5f, float bounce = 0) =>
        new(x, y, 0, radius, 0, 0, 0, 0, 1, 0.6f, bounce);

    private static RigidSolver Rigid(params Body[] bodies) => new(new(WorldKind.Rigid, new(), bodies, []), 3);

    private static Frame Run(ISimulation simulation, float seconds, Action<Frame>? each = null)
    {
        var frame = new Frame();
        for (var i = 0; i < seconds * 60; i++)
        {
            simulation.ComputeFrame(frame);
            each?.Invoke(frame);
        }
        return frame;
    }

    private static (float X, float Y, float Angle) At(Frame f, int body) =>
        (f.Positions[body * 4], f.Positions[body * 4 + 1], f.Positions[body * 4 + 2]);

    [Fact]
    public void FallingBodyFollowsGravity()
    {
        using var solver = Rigid(Box(0, 100) with { Vx = 3, Spin = 1 });
        var (x, y, angle) = At(Run(solver, 1), 0);
        Assert.Equal(3, x, 0.01);
        Assert.Equal(95, y, 0.05);
        Assert.Equal(1, angle, 0.05);
    }

    [Fact]
    public void ThingsComeToRestOnTheGround()
    {
        using var solver = Rigid(Ground, Box(-3, 2), Ball(3, 2), Box(0, 3) with { Angle = 0.5f });
        var frame = Run(solver, 4);
        for (var i = 1; i < 4; i++)
        {
            Assert.Equal(0.5, At(frame, i).Y, 0.02);
            Assert.InRange(solver.Motion(i).Velocity.Length(), 0, 0.02);
        }
    }

    [Fact]
    public void TallStackStands()
    {
        using var solver = Rigid([Ground, .. Enumerable.Range(0, 12).Select(i => Box(0, 0.5f + i))]);
        var frame = Run(solver, 10);
        for (var i = 0; i < 12; i++)
        {
            var (x, y, angle) = At(frame, i + 1);
            Assert.Equal(0, x, 0.05);
            Assert.Equal(0.5 + i, y, 0.12);
            Assert.Equal(0, angle, 0.02);
        }
    }

    [Fact]
    public void PyramidStands()
    {
        var bodies = new List<Body> { Ground };
        for (var row = 0; row < 15; row++)
            for (var i = 0; i < 15 - row; i++) bodies.Add(Box(i * 1.05f + row * 0.525f - 7, 0.5f + row));
        using var solver = Rigid([.. bodies]);
        var (x, y, _) = At(Run(solver, 5), bodies.Count - 1);
        Assert.Equal(14 * 0.525 - 7, x, 0.15);
        Assert.Equal(14.5, y, 0.25);
    }

    [Theory]
    [InlineData(1f)]
    [InlineData(0.5f)]
    public void BounceGivesBackItsShareOfTheSpeed(float bounce)
    {
        using var solver = Rigid(Ground, Ball(0, 5.5f, bounce: bounce)); // falls 5
        var (hit, highest) = (false, 0f);
        Run(solver, 2.2f, f =>
        {
            hit |= solver.Motion(1).Velocity.Y > 0;
            if (hit) highest = MathF.Max(highest, At(f, 1).Y);
        });
        Assert.Equal(5 * bounce * bounce, highest - 0.5, 0.3);
    }

    [Theory]
    [InlineData(0.6f, false)] // the slope is 0.36
    [InlineData(0.2f, true)]
    public void FrictionDecidesWhetherABoxSlides(float friction, bool slides)
    {
        const float angle = 0.35f;
        var (sin, cos) = MathF.SinCos(angle);
        var ramp = new Body(0, 0, angle, 30, 1, 0, 0, 0, 0, friction, 0);
        using var solver = Rigid(ramp, Box(-sin * 1.5f, cos * 1.5f, friction: friction) with { Angle = angle });
        var (x, y, _) = At(Run(solver, 2), 1);
        var along = x * cos + y * sin;
        // Sliding from rest: a = g (sin - friction * cos), s = a t^2 / 2
        Assert.Equal(slides ? -10 * (sin - friction * cos) * 2 : 0, along, slides ? 0.15 : 0.03);
    }

    [Fact]
    public void CollisionConservesMomentum()
    {
        var world = new World(WorldKind.Rigid, new() { Gravity = 0 },
            [Box(-3, 0) with { Vx = 5, Bounce = 0.5f }, Box(0, 0.3f, 1) with { Bounce = 0.5f }], []);
        using var solver = new RigidSolver(world, 1);
        Run(solver, 2);
        var (a, b) = (solver.Motion(0).Velocity, solver.Motion(1).Velocity);
        Assert.Equal(5, a.X + 4 * b.X, 0.01); // masses 1 and 4
        Assert.Equal(0, a.Y + 4 * b.Y, 0.01);
        Assert.True(b.X > 0.5);
    }

    [Fact]
    public void FastBallDoesNotPassThroughAThinWall()
    {
        var wall = new Body(0, 0, 0, 0.1f, 10, 0, 0, 0, 0, 0.6f, 0);
        var world = new World(WorldKind.Rigid, new() { Gravity = 0 }, [wall, Ball(-10, 0, 0.3f) with { Vx = 25 }], []);
        using var solver = new RigidSolver(world, 1);
        Assert.InRange(At(Run(solver, 2), 1).X, -30, -0.3f);
    }

    [Fact]
    public void PointerDragsABody()
    {
        using var solver = Rigid(Ground, Box(0, 0.5f));
        Run(solver, 0.5f);
        solver.SetPointer(new(true, 0, 0.5f));
        solver.SetPointer(new(true, 4, 5));
        var (x, y, _) = At(Run(solver, 3), 1);
        Assert.Equal(4, x, 0.2);
        Assert.Equal(5, y, 0.2);
        solver.SetPointer(new(false, 4, 5));
        Assert.Equal(0.5, At(Run(solver, 3), 1).Y, 0.05);
    }

    // ---- Liquid ----

    private const float Spacing = 0.12f;

    /// <summary>A block of liquid at the left of a tank 6 wide, inside walls 0.3 thick.</summary>
    private static World Tank(int columns, int rows, int substeps = 4)
    {
        Body Wall(float x, float y, float halfWidth, float halfHeight) => new(x, y, 0, halfWidth, halfHeight, 0, 0, 0, 0, 0.6f, 0);
        var particles = from i in Enumerable.Range(0, columns)
                        from j in Enumerable.Range(0, rows)
                        select new Particle(-3 + Spacing * (i + 0.5f), Spacing * (j + 0.5f), 0, 0, 1);
        return new(WorldKind.Liquid, new() { Spacing = Spacing, Substeps = substeps },
            [Wall(0, -0.15f, 3.3f, 0.15f), Wall(-3.15f, 4, 0.15f, 4), Wall(3.15f, 4, 0.15f, 4)], [.. particles]);
    }

    [Fact]
    public void LiquidFillsTheTankAndCalmsDown()
    {
        using var solver = new LiquidSolver(Tank(20, 30), 4);
        var frame = Run(solver, 12);
        var x = Enumerable.Range(0, frame.Count).Select(i => frame.Positions[i * 2]).ToArray();
        var y = Enumerable.Range(0, frame.Count).Select(i => frame.Positions[i * 2 + 1]).ToArray();
        Assert.All(x, v => Assert.InRange(v, -3.01f, 3.01f));
        Assert.All(y, v => Assert.InRange(v, -0.01f, 8f));

        // 600 particles of 0.12 x 0.12 fill a tank 6 wide to 1.44, so their mean height is 0.72.
        Assert.InRange(y.Average(), 0.6, 0.8);
        // Level: the left and right thirds are equally deep.
        var left = x.Zip(y).Where(p => p.First < -1).Average(p => p.Second);
        var right = x.Zip(y).Where(p => p.First > 1).Average(p => p.Second);
        Assert.Equal(left, right, 0.08);

        var before = frame.Positions[..(frame.Count * 2)];
        Run(solver, 1f / 60);
        solver.ComputeFrame(frame);
        var speeds = before.Zip(frame.Positions).Select(p => MathF.Abs(p.First - p.Second) * 30).Order().ToArray();
        Assert.InRange(speeds[speeds.Length / 2], 0, 0.2f);
    }

    [Fact]
    public void LiquidDoesNotDependOnWorkerCount()
    {
        float[] Result(int workers)
        {
            using var solver = new LiquidSolver(Tank(12, 20), workers);
            var frame = Run(solver, 1);
            return frame.Positions[..(frame.Count * 2)];
        }
        Assert.Equal(Result(1), Result(6));
    }

    [Fact]
    public void LiquidFallsFreely()
    {
        var world = new World(WorldKind.Liquid, new(), [], [new(0, 0, 1, 0, 1)]);
        using var solver = new LiquidSolver(world, 2);
        var frame = Run(solver, 1);
        Assert.Equal(1, frame.Positions[0], 0.01);
        Assert.Equal(-5, frame.Positions[1], 0.05);
    }

    // ---- Protocol ----

    [Fact]
    public void WorldLayoutIsAsDocumented()
    {
        var world = new World(WorldKind.Liquid,
            new() { Gravity = -1, TimeStep = 0.5f, StepsPerFrame = 2, TargetFps = 3, Workers = 4, Substeps = 5, Spacing = 0.25f, Viscosity = 1 },
            [new(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 0.5f)], [new(1, 2, -1, -2, 1)]);
        var bytes = Wire.EncodeWorld(world);
        Assert.Equal(
            "00000002" + "00000001" + "00000001" + "BF800000" + "3F000000" + "00000002" + "00000003" + "00000004" +
            "00000005" + "3E800000" + "3F800000" + "00000000" + "00000000" + "00000000" + "00000000" + "00000000" +
            "3F800000" + "40000000" + "40400000" + "40800000" + "40A00000" + "40C00000" + "40E00000" + "41000000" +
            "41100000" + "41200000" + "3F000000" + "00000000" +
            "3F800000" + "40000000" + "BF800000" + "C0000000",
            Convert.ToHexString(bytes));
        var back = Wire.DecodeWorld(bytes);
        Assert.Equal((world.Kind, world.Settings), (back.Kind, back.Settings));
        Assert.Equal(world.Bodies, back.Bodies);
        Assert.Equal(world.Particles, back.Particles);

        var pointer = Wire.EncodePointer(new(true, 1, -2));
        Assert.Equal("00000001" + "3F800000" + "C0000000" + "00000000", Convert.ToHexString(pointer));
        Assert.Equal(new(true, 1, -2), Wire.DecodePointer(pointer));
    }

    [Fact]
    public async Task WorldsRunOverTheNetwork()
    {
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, TimeSpan.FromSeconds(5));
        client.Start();
        Assert.True(client.Info.Supports(WorldKind.Rigid) && client.Info.Supports(WorldKind.Liquid));

        async Task<Frame> One(World world)
        {
            await client.LoadAsync(world);
            client.SendPointer(new(true, 0, 0));
            await client.RunAsync(1);
            var frame = new Frame();
            for (var i = 0; i < 2000; i++)
            {
                if (client.TryTakeFrame(ref frame)) return frame;
                await Task.Delay(1);
            }
            throw new TimeoutException();
        }
        var rigid = await One(new(WorldKind.Rigid, new(), [Ground, Ball(0, 5) with { Angle = 2 }], []));
        Assert.Equal((2, 4, 2f), (rigid.Count, rigid.Stride, rigid.Positions[6]));
        var liquid = await One(Tank(5, 5));
        Assert.Equal((25, 2), (liquid.Count, liquid.Stride));
    }

    [Fact]
    public void SolverCanAcceptMoreBodiesAloneThanInALiquid()
    {
        var info = Wire.DecodeWelcome(Wire.EncodeWelcome(new("PS3", 8192, 6, 3, 7, 2)));
        Assert.Equal((3, 2), (info.BodiesIn(WorldKind.Rigid), info.BodiesIn(WorldKind.Liquid)));
        Assert.Null(new World(WorldKind.Rigid, new(), [Ground, Ground, Ground], []).Validate(info));
        Assert.Contains("at most 2", (Tank(2, 2) with { Bodies = [Ground, Ground, Ground] }).Validate(info));

        // Solvers from before there were two limits
        info = Wire.DecodeWelcome(Wire.EncodeWelcome(new("PS3", 8192, 6, 256, 4)));
        Assert.Equal(256, info.BodiesIn(WorldKind.Liquid));
    }

    [Fact]
    public void SolverThatOnlyKnowsGravityIsRecognised()
    {
        var info = Wire.DecodeWelcome(Wire.EncodeWelcome(new("PS3", 8192, 6)));
        Assert.Contains("PS3 cannot run liquids", Tank(2, 2).Validate(info));
    }
}
