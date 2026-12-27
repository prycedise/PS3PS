namespace Ps3ps.Protocol;

public record struct Particle(float X, float Y, float Vx, float Vy, float Mass);

public sealed record SimulationSettings
{
    public float Gravity { get; init; } = 100;
    public float Softening { get; init; } = 2;
    public float TimeStep { get; init; } = 1f / 60;
    public int StepsPerFrame { get; init; } = 1;

    /// <summary>0 means as fast as possible.</summary>
    public int TargetFps { get; init; } = 60;

    /// <summary>0 means all that the solver has.</summary>
    public int Workers { get; init; }
}

public sealed record Scene(SimulationSettings Settings, Particle[] Particles)
{
    /// <summary>Returns what is wrong with the scene, or null if a solver can run it.</summary>
    public string? Validate(int maxParticles)
    {
        var s = Settings;
        if (Particles.Length == 0) return "The scene has no particles.";
        if (Particles.Length > maxParticles)
            return $"The scene has {Particles.Length} particles; this solver accepts at most {maxParticles}.";
        if (!float.IsFinite(s.Gravity)) return "Gravity must be a finite number.";
        if (!float.IsFinite(s.Softening) || s.Softening <= 0) return "Softening must be greater than 0.";
        // The kernel divides by softening cubed; keep that a normal float.
        if (s.Softening < 1e-6f) return "Softening is too small.";
        if (!float.IsFinite(s.TimeStep) || s.TimeStep <= 0) return "The time step must be greater than 0.";
        if (s.StepsPerFrame is < 1 or > 1000) return "Steps per frame must be from 1 to 1000.";
        if (s.TargetFps is < 0 or > 1000) return "Frames per second must be from 0 to 1000.";
        if (s.Workers is < 0 or > Wire.MaxWorkers) return $"Workers must be from 0 to {Wire.MaxWorkers}.";

        foreach (var p in Particles)
        {
            if (!float.IsFinite(p.X) || !float.IsFinite(p.Y) || !float.IsFinite(p.Vx) ||
                !float.IsFinite(p.Vy) || !float.IsFinite(p.Mass))
                return "A particle has a position, velocity or mass that is not a finite number.";
        }
        return null;
    }
}
