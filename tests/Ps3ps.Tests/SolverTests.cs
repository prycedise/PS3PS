using Ps3ps.Protocol;
using Ps3ps.StandIn;

namespace Ps3ps.Tests;

public class SolverTests
{
    private static Particle[] RandomParticles(int count, int seed = 1)
    {
        var random = new Random(seed);
        float Next(float range) => (random.NextSingle() * 2 - 1) * range;
        return Enumerable.Range(0, count)
            .Select(_ => new Particle(Next(100), Next(100), Next(5), Next(5), 0.5f + random.NextSingle()))
            .ToArray();
    }

    // Straight from docs/PROTOCOL.md, in double precision and without any cleverness.
    private static (double X, double Y, double Vx, double Vy)[] Reference(Scene scene, int steps)
    {
        var (s, p) = (scene.Settings, scene.Particles);
        var state = p.Select(q => (X: (double)q.X, Y: (double)q.Y, Vx: (double)q.Vx, Vy: (double)q.Vy)).ToArray();

        (double, double)[] Accelerations() => state.Select(a =>
        {
            double ax = 0, ay = 0;
            for (var j = 0; j < state.Length; j++)
            {
                double dx = state[j].X - a.X, dy = state[j].Y - a.Y;
                var f = s.Gravity * p[j].Mass / Math.Pow(dx * dx + dy * dy + (double)s.Softening * s.Softening, 1.5);
                ax += dx * f;
                ay += dy * f;
            }
            return (ax, ay);
        }).ToArray();

        void Kick((double X, double Y)[] a)
        {
            for (var i = 0; i < state.Length; i++)
            {
                state[i].Vx += a[i].X * s.TimeStep / 2;
                state[i].Vy += a[i].Y * s.TimeStep / 2;
            }
        }

        var acceleration = Accelerations();
        for (var step = 0; step < steps; step++)
        {
            Kick(acceleration);
            for (var i = 0; i < state.Length; i++)
            {
                state[i].X += state[i].Vx * s.TimeStep;
                state[i].Y += state[i].Vy * s.TimeStep;
            }
            acceleration = Accelerations();
            Kick(acceleration);
        }
        return state;
    }

    [Theory]
    [InlineData(1, 1)]
    [InlineData(3, 6)] // fewer particles than workers
    [InlineData(101, 4)] // not a multiple of the SIMD width
    [InlineData(400, 6)]
    public void MatchesDoublePrecisionReference(int count, int workers)
    {
        var scene = new Scene(new SimulationSettings { StepsPerFrame = 10 }, RandomParticles(count));
        using var solver = new GravitySolver(scene, workers);
        var frame = new Frame();
        solver.ComputeFrame(frame);
        solver.ComputeFrame(frame);

        var expected = Reference(scene, 20);
        var actual = solver.Snapshot();
        for (var i = 0; i < count; i++)
        {
            Assert.Equal(expected[i].X, actual[i].X, 0.005);
            Assert.Equal(expected[i].Y, actual[i].Y, 0.005);
            Assert.Equal(expected[i].Vx, actual[i].Vx, 0.02);
            Assert.Equal(expected[i].Vy, actual[i].Vy, 0.02);
            Assert.Equal(actual[i].X, frame.Positions[i * 2]);
            Assert.Equal(actual[i].Y, frame.Positions[i * 2 + 1]);
        }
        Assert.Equal(20u, frame.Step);
        Assert.Equal(20f / 60, frame.Time, 1e-5f);
    }

    [Fact]
    public void ResultDoesNotDependOnWorkerCount()
    {
        var scene = new Scene(new SimulationSettings { StepsPerFrame = 50 }, RandomParticles(333));
        Particle[] Run(int workers)
        {
            using var solver = new GravitySolver(scene, workers);
            solver.ComputeFrame(new Frame());
            return solver.Snapshot();
        }
        Assert.Equal(Run(1), Run(6));
    }

    [Fact]
    public void KeepsEnergyAndMomentum()
    {
        var scene = new Scene(new SimulationSettings { StepsPerFrame = 1000 }, RandomParticles(200));
        using var solver = new GravitySolver(scene, 4);
        solver.ComputeFrame(new Frame());

        var (energy, px, py) = Conserved(scene.Settings, scene.Particles);
        var (energyAfter, pxAfter, pyAfter) = Conserved(scene.Settings, solver.Snapshot());
        Assert.InRange(energyAfter / energy, 0.99, 1.01);
        Assert.Equal(px, pxAfter, 0.5);
        Assert.Equal(py, pyAfter, 0.5);
    }

    private static (double Energy, double Px, double Py) Conserved(SimulationSettings s, Particle[] p)
    {
        double energy = 0, px = 0, py = 0;
        for (var i = 0; i < p.Length; i++)
        {
            energy += 0.5 * p[i].Mass * ((double)p[i].Vx * p[i].Vx + (double)p[i].Vy * p[i].Vy);
            px += (double)p[i].Mass * p[i].Vx;
            py += (double)p[i].Mass * p[i].Vy;
            for (var j = 0; j < i; j++)
            {
                double dx = p[i].X - p[j].X, dy = p[i].Y - p[j].Y;
                energy -= (double)s.Gravity * p[i].Mass * p[j].Mass
                    / Math.Sqrt(dx * dx + dy * dy + (double)s.Softening * s.Softening);
            }
        }
        return (energy, px, py);
    }
}
