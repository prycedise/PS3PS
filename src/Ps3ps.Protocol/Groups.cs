namespace Ps3ps.Protocol;

/// <summary>What a moving body among liquid is made of. In a rigid world everything is solid.</summary>
public enum Material { Solid, Soft, Rope }

/// <summary>
/// A moving body among liquid: a run of particles that hold together. Their places in the scene are
/// the body's shape at rest.
/// </summary>
/// <param name="Mass">Of each particle; a particle of liquid has 1.</param>
/// <param name="Volume">Of each particle, as a share of what a particle of liquid takes up.</param>
/// <param name="Edge">How many of the first particles go around its edge, in order; all of them if it is a line.</param>
/// <param name="Stiffness">Soft only: how much of the way back to its shape it goes per substep, 0 to 1.</param>
public record struct Group(
    int First, int Count, int Edge, Material Material, float Mass, float Volume, float Stiffness, float Friction);

/// <summary>Turns the bodies of a design into particles.</summary>
public static class BodyParticles
{
    /// <summary>
    /// Points that fill a body, relative to its middle and before turning it. The first ones go around the
    /// edge, counterclockwise; a rope, or a box only one particle thick, is a line from end to end.
    /// </summary>
    public static (List<(float U, float V)> Points, int Edge, bool IsLine) Fill(Body b, float spacing)
    {
        var points = new List<(float, float)>();
        if (b.Material == Material.Rope)
        {
            var links = Math.Max(1, (int)(2 * b.HalfWidth / spacing + 0.01f));
            for (var i = 0; i <= links; i++) points.Add((b.HalfWidth * (2f * i / links - 1), 0));
            return (points, points.Count, true);
        }

        if (b.IsCircle)
        {
            var edge = 0;
            var ring = b.HalfWidth - spacing / 2;
            for (; ring >= spacing / 2; ring -= spacing)
            {
                var n = (int)(MathF.PI / MathF.Asin(Math.Min(1, spacing / (2 * ring))) + 0.01f);
                for (var i = 0; i < n; i++)
                {
                    var (sin, cos) = MathF.SinCos(MathF.Tau * i / n);
                    points.Add((ring * cos, ring * sin));
                }
                if (edge == 0) edge = n;
            }
            if (points.Count == 0 || ring >= -0.05f * spacing) points.Add((0, 0));
            return (points, Math.Max(1, edge), edge < 3);
        }

        int columns = Along(b.HalfWidth), rows = Along(b.HalfHeight);
        if (columns == 1 || rows == 1)
        {
            for (var i = 0; i < columns * rows; i++) points.Add((At(b.HalfWidth, columns, i), At(b.HalfHeight, rows, i)));
            return (points, points.Count, true);
        }
        void Add(int i, int j) => points.Add((At(b.HalfWidth, columns, i), At(b.HalfHeight, rows, j)));
        for (var i = 0; i < columns - 1; i++) Add(i, 0);
        for (var j = 0; j < rows - 1; j++) Add(columns - 1, j);
        for (var i = columns - 1; i > 0; i--) Add(i, rows - 1);
        for (var j = rows - 1; j > 0; j--) Add(0, j);
        var around = points.Count;
        for (var j = 1; j < rows - 1; j++)
            for (var i = 1; i < columns - 1; i++) Add(i, j);
        return (points, around, false);

        int Along(float half) => Math.Max(1, (int)(2 * half / spacing + 0.01f));
        float At(float half, int count, int i) => count == 1 ? 0 : (half - spacing / 2) * (2f * i / (count - 1) - 1);
    }

    private static float Area(Body b, float spacing) => b.Material == Material.Rope ? 2 * b.HalfWidth * spacing
        : b.IsCircle ? MathF.PI * b.HalfWidth * b.HalfWidth : 4 * b.HalfWidth * b.HalfHeight;

    /// <summary>
    /// A world in which the fixed bodies are obstacles, and the others are groups of particles that
    /// come after the liquid, in the same order.
    /// </summary>
    /// <param name="maxParticles">Far larger bodies are refused before they are filled.</param>
    public static World MakeWorld(WorldSettings settings, Body[] bodies, Particle[] liquid, int maxParticles = Wire.ParticleLimit)
    {
        var world = new World(WorldKind.Liquid, settings, [.. bodies.Where(b => b.IsFixed)], liquid);
        var moving = bodies.Where(b => !b.IsFixed).ToArray();
        // Bad numbers are reported as they are, before they can turn into endless particles.
        var problem = (world with { Bodies = bodies }).ValidateNumbers();
        if (moving.Length == 0 || problem is not null) return world with { Problem = problem };
        if (moving.Sum(b => (double)Area(b, settings.Spacing)) / settings.Spacing / settings.Spacing > 2.0 * maxParticles)
            return world with { Problem = "The moving bodies are too large for this particle spacing." };

        var particles = new List<Particle>(liquid);
        var groups = new List<Group>();
        foreach (var b in moving)
        {
            var (points, edge, _) = Fill(b, settings.Spacing);
            var volume = Area(b, settings.Spacing) / (points.Count * settings.Spacing * settings.Spacing);
            // Each step of softness counts about equally: 0.1, 0.025 and 0.006 for firm, medium and very soft.
            // Any softer, and they cannot carry their own weight.
            var stiffness = MathF.Pow(10, -1 - 1.2f * b.Softness);
            groups.Add(new(particles.Count, points.Count, edge, b.Material, b.Density * volume, volume, stiffness, b.Friction));
            var (sin, cos) = MathF.SinCos(b.Angle);
            foreach (var (u, v) in points)
            {
                float x = cos * u - sin * v, y = sin * u + cos * v;
                particles.Add(new(b.X + x, b.Y + y, b.Vx - b.Spin * y, b.Vy + b.Spin * x, 1));
            }
        }
        return world with { Particles = [.. particles], Groups = [.. groups] };
    }
}
