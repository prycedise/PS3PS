namespace Ps3ps.Protocol;

public enum WorldKind { Rigid = 1, Liquid = 2 }

/// <summary>A box, or a circle if HalfHeight is 0 (HalfWidth is then the radius). Density 0 means fixed in place.</summary>
public record struct Body(
    float X, float Y, float Angle, float HalfWidth, float HalfHeight,
    float Vx, float Vy, float Spin, float Density, float Friction, float Bounce)
{
    public readonly bool IsCircle => HalfHeight == 0;
    public readonly bool IsFixed => Density == 0;

    /// <summary>How far a point is from the surface; negative inside.</summary>
    public readonly float Distance(float x, float y)
    {
        float dx = x - X, dy = y - Y;
        if (IsCircle) return MathF.Sqrt(dx * dx + dy * dy) - HalfWidth;
        var (sin, cos) = MathF.SinCos(Angle);
        var px = MathF.Abs(cos * dx + sin * dy) - HalfWidth;
        var py = MathF.Abs(cos * dy - sin * dx) - HalfHeight;
        float ox = MathF.Max(px, 0), oy = MathF.Max(py, 0);
        return MathF.Sqrt(ox * ox + oy * oy) + MathF.Min(MathF.Max(px, py), 0);
    }
}

public sealed record WorldSettings
{
    /// <summary>Acceleration along y; negative is down.</summary>
    public float Gravity { get; init; } = -10;
    public float TimeStep { get; init; } = 1f / 60;
    public int StepsPerFrame { get; init; } = 1;
    public int TargetFps { get; init; } = 60;
    public int Workers { get; init; }

    /// <summary>Solver passes within a step. More is stiffer and slower.</summary>
    public int Substeps { get; init; } = 4;

    /// <summary>Liquid only: distance between particles at rest.</summary>
    public float Spacing { get; init; } = 0.12f;

    /// <summary>Liquid only: 0 is thin, 1 is thick.</summary>
    public float Viscosity { get; init; } = 0.2f;
}

/// <summary>Rigid bodies, or liquid particles among fixed bodies. Particle masses are not used.</summary>
public sealed record World(WorldKind Kind, WorldSettings Settings, Body[] Bodies, Particle[] Particles)
{
    public const float SmallestSize = 0.005f;

    /// <summary>Returns what is wrong with the world, or null if the solver can run it.</summary>
    public string? Validate(SolverInfo solver)
    {
        if (!Enum.IsDefined(Kind) || !solver.Supports(Kind))
            return $"{solver.Name} cannot run {(Kind == WorldKind.Liquid ? "liquids" : "rigid bodies")} yet.";
        return Validate(solver.BodiesIn(Kind), solver.MaxParticles);
    }

    public string? Validate(int maxBodies, int maxParticles)
    {
        var s = Settings;
        if (Kind == WorldKind.Rigid && Particles.Length > 0) return "A rigid body world cannot have particles.";
        if (Kind == WorldKind.Rigid && Bodies.Length == 0) return "There are no bodies.";
        if (Kind == WorldKind.Liquid && Particles.Length == 0) return "There is no liquid.";
        if (Bodies.Length > maxBodies) return $"There are {Bodies.Length} bodies; this solver accepts at most {maxBodies}.";
        if (Particles.Length > maxParticles)
            return $"There are {Particles.Length} particles; this solver accepts at most {maxParticles}.";
        if (!float.IsFinite(s.Gravity)) return "Gravity must be a finite number.";
        if (!float.IsFinite(s.TimeStep) || s.TimeStep <= 0) return "The time step must be greater than 0.";
        if (s.StepsPerFrame is < 1 or > 1000) return "Steps per frame must be from 1 to 1000.";
        if (s.TargetFps is < 0 or > 1000) return "Frames per second must be from 0 to 1000.";
        if (s.Workers is < 0 or > Wire.MaxWorkers) return $"Workers must be from 0 to {Wire.MaxWorkers}.";
        if (s.Substeps is < 1 or > 50) return "Substeps must be from 1 to 50.";
        if (!(s.Spacing >= SmallestSize && s.Spacing <= 1000)) return "The liquid's spacing is out of range.";
        if (!(s.Viscosity is >= 0 and <= 1)) return "Viscosity must be from 0 to 1.";

        foreach (var b in Bodies)
        {
            if (!float.IsFinite(b.X + b.Y + b.Angle + b.Vx + b.Vy + b.Spin)) return "A body has a value that is not a finite number.";
            if (!(b.HalfWidth is >= SmallestSize and <= 1e5f) || !(b.IsCircle || b.HalfHeight is >= SmallestSize and <= 1e5f))
                return "A body is too small or too large.";
            if (!(b.Density is >= 0 and <= 1e6f) || !(b.Friction is >= 0 and <= 100) || !(b.Bounce is >= 0 and <= 1))
                return "A body has an impossible density, friction or bounce.";
            if (Kind == WorldKind.Liquid && !b.IsFixed) return "Bodies in a liquid must be fixed in place.";
        }
        foreach (var p in Particles)
            if (!float.IsFinite(p.X + p.Y + p.Vx + p.Vy)) return "A particle has a value that is not a finite number.";
        return null;
    }
}