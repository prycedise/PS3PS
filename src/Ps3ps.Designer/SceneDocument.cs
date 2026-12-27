using System.IO;
using System.Text.Json;
using Ps3ps.Protocol;

namespace Ps3ps.Designer;

/// <summary>Everything a scene file holds. Gravity scenes use Settings and the others World.</summary>
public sealed record Design(SceneKind Kind, SimulationSettings Settings, WorldSettings World, Particle[] Particles, Body[] Bodies)
{
    public Scene ToScene() => new(Settings, Particles);
    public World ToWorld() => Kind == SceneKind.Rigid
        ? new(WorldKind.Rigid, World, Bodies, Particles) : BodyParticles.MakeWorld(World, Bodies, Particles, Limits.Particles);
}

/// <summary>The particles and bodies being designed, with selection and undo.</summary>
public sealed class SceneDocument
{
    private const int UndoLimit = 100;
    private const long UndoItems = 20_000_000; // particles and bodies in all of the steps, about 500 MB
    private readonly List<(Particle[], Body[])> undo = [];
    private readonly List<(Particle[], Body[])> redo = [];

    public List<Particle> Particles { get; } = [];
    public List<Body> Bodies { get; } = [];

    /// <summary>Indices of particles in the gravity tab, and of bodies in the others.</summary>
    public HashSet<int> Selected { get; } = [];
    public bool Dirty { get; set; }

    public event Action? Changed;

    /// <summary>Call before an edit (or a whole drag) to make it one undo step.</summary>
    public void Checkpoint()
    {
        undo.Add(([.. Particles], [.. Bodies]));
        while (undo.Count > UndoLimit || (undo.Count > 1 && undo.Sum(u => (long)u.Item1.Length + u.Item2.Length) > UndoItems)) undo.RemoveAt(0);
        redo.Clear();
        Dirty = true;
    }

    public void NotifyChanged() => Changed?.Invoke();

    public void Undo() => Restore(undo, redo);
    public void Redo() => Restore(redo, undo);

    private void Restore(List<(Particle[], Body[])> from, List<(Particle[], Body[])> to)
    {
        if (from.Count == 0) return;
        to.Add(([.. Particles], [.. Bodies]));
        SetContents(from[^1].Item1, from[^1].Item2);
        from.RemoveAt(from.Count - 1);
        Dirty = true;
        NotifyChanged();
    }

    private void SetContents(Particle[] particles, Body[] bodies)
    {
        Particles.Clear();
        Particles.AddRange(particles);
        Bodies.Clear();
        Bodies.AddRange(bodies);
        Selected.Clear();
    }

    /// <summary>Adds as many as the limit allows; returns false if some did not fit.</summary>
    public bool Add(IReadOnlyCollection<Particle> particles)
    {
        var room = Math.Max(0, Limits.Particles - Particles.Count);
        Particles.AddRange(particles.Take(room));
        NotifyChanged();
        return particles.Count <= room;
    }

    /// <summary>Adds as many as the limit allows; returns false if some did not fit.</summary>
    public bool Add(IReadOnlyCollection<Body> bodies)
    {
        var room = Math.Max(0, Limits.Bodies - Bodies.Count);
        Bodies.AddRange(bodies.Take(room));
        NotifyChanged();
        return bodies.Count <= room;
    }

    public void RemoveWhere(Predicate<Particle> particle, Predicate<Body> body)
    {
        if (Particles.RemoveAll(particle) + Bodies.RemoveAll(body) == 0) return;
        Selected.Clear();
        NotifyChanged();
    }

    public void DeleteSelected(SceneKind kind)
    {
        if (Selected.Count == 0) return;
        Checkpoint();
        T[] Keep<T>(List<T> all, bool selectable) => [.. all.Where((_, i) => !selectable || !Selected.Contains(i))];
        SetContents(Keep(Particles, kind == SceneKind.Gravity), Keep(Bodies, kind != SceneKind.Gravity));
        NotifyChanged();
    }

    public void SelectAll(SceneKind kind)
    {
        Selected.UnionWith(Enumerable.Range(0, kind == SceneKind.Gravity ? Particles.Count : Bodies.Count));
        NotifyChanged();
    }

    /// <summary>Starts over with these particles and no history.</summary>
    public void Reset(Particle[] particles, Body[] bodies)
    {
        SetContents(particles, bodies);
        undo.Clear();
        redo.Clear();
        Dirty = false;
        NotifyChanged();
    }

    // File format: JSON. Version 1 is a gravity scene, with each particle as [x, y, vx, vy, mass].
    // Version 2 adds the other kinds, and each body as its fields in the order of the Body type. The
    // last two, material and softness, are left out if it is solid.
    private sealed record SceneFile(
        int Version, SimulationSettings? Settings, float[][] Particles,
        string? Kind = null, WorldSettings? World = null, float[][]? Bodies = null);

    private static readonly JsonSerializerOptions Json = new() { PropertyNamingPolicy = JsonNamingPolicy.CamelCase };

    public static void Save(string path, Design design)
    {
        var particles = design.Particles.Select(p => new[] { p.X, p.Y, p.Vx, p.Vy, p.Mass }).ToArray();
        var file = design.Kind == SceneKind.Gravity
            ? new SceneFile(1, design.Settings, particles)
            : new SceneFile(2, null, particles, design.Kind.ToString(), design.World, [.. design.Bodies.Select(Fields)]);
        static float[] Fields(Body b)
        {
            float[] all = [b.X, b.Y, b.Angle, b.HalfWidth, b.HalfHeight, b.Vx, b.Vy, b.Spin, b.Density, b.Friction, b.Bounce, (float)b.Material, b.Softness];
            return b.Material == Material.Solid ? all[..11] : all;
        }
        // Write beside the target first, so a failure cannot destroy the previous version.
        var temporary = path + ".tmp";
        File.WriteAllText(temporary, JsonSerializer.Serialize(file, Json));
        File.Move(temporary, path, overwrite: true);
    }

    /// <exception cref="InvalidDataException">The file is not a usable scene.</exception>
    public static Design Load(string path)
    {
        SceneFile? file;
        try { file = JsonSerializer.Deserialize<SceneFile>(File.ReadAllText(path), Json); }
        catch (JsonException e) { throw new InvalidDataException("This is not a PS3PS scene file.", e); }

        if (file is not { Particles: not null } || file.Particles.Any(p => p is not { Length: 5 }))
            throw new InvalidDataException("This is not a PS3PS scene file.");
        if (file.Version is not (1 or 2)) throw new InvalidDataException($"Unsupported scene file version {file.Version}.");
        var particles = file.Particles.Select(p => new Particle(p[0], p[1], p[2], p[3], p[4])).ToArray();

        Design design;
        string? problem;
        if (file.Version == 1)
        {
            if (file.Settings is null) throw new InvalidDataException("This is not a PS3PS scene file.");
            design = new(SceneKind.Gravity, file.Settings, new(), particles, []);
            problem = design.ToScene().Validate(Wire.MostParticles); // larger ones than can run now are fine to open
        }
        else
        {
            if (file is not { World: not null, Bodies: not null } || file.Bodies.Any(b => b is not { Length: 11 or 13 }) ||
                !Enum.TryParse<SceneKind>(file.Kind, out var kind) || kind is not (SceneKind.Rigid or SceneKind.Liquid))
                throw new InvalidDataException("This is not a PS3PS scene file.");
            design = new(kind, new(), file.World, particles, [.. file.Bodies.Select(b =>
                new Body(b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10])
                    { Material = b.Length > 11 ? (Material)b[11] : Material.Solid, Softness = b.Length > 11 ? b[12] : 0.5f })]);
            var world = kind == SceneKind.Rigid ? design.ToWorld() : BodyParticles.MakeWorld(design.World, design.Bodies, particles, Wire.MostParticles);
            problem = world.Validate(Wire.MostBodies, Wire.MostParticles);
        }
        // A scene without anything to simulate cannot run, but it is a fine thing to save and open.
        var empty = design.Kind == SceneKind.Rigid ? design.Bodies.Length == 0
            : particles.Length == 0 && Array.TrueForAll(design.Bodies, b => b.IsFixed);
        if (problem is not null && !empty) throw new InvalidDataException(problem);
        return design;
    }

    /// <summary>What a tab shows at first, so that there is something to run.</summary>
    public static (Particle[] Particles, Body[] Bodies) Sample(Options options)
    {
        Body Wall(double x, double y, double halfWidth, double halfHeight, double angle = 0) =>
            options.Body(x, y, halfWidth, halfHeight, angle, isFixed: true);

        switch (options.Kind)
        {
            case SceneKind.Gravity:
                return (Disk(0, 0, 200, options), []);
            case SceneKind.Rigid:
                return ([], [
                    Wall(0, -0.25, 16, 0.25), Wall(-15.75, 5, 0.25, 5), Wall(15.75, 5, 0.25, 5),
                    .. Pyramid(-2, 9, 0, options),
                    Wall(-11, 8, 3.5, 0.15, -0.4),
                    options.Body(-13, 10.2, 1, 0) with { Density = 4 },
                    options.Body(11.5, 1, 1, 0), options.Body(11.5, 2.5, 0.5, 0.5), options.Body(11.5, 3.6, 0.6, 0),
                ]);
            default:
                return (Fill(-5.85, 0.15, -2, 6, options.Spacing), [
                    Wall(0, -0.15, 6.3, 0.15), Wall(-6.15, 4, 0.15, 4), Wall(6.15, 4, 0.15, 4),
                    Wall(0.5, 1.2, 0.6, 0), Wall(3, 2, 1.2, 0.12, 0.5),
                ]);
        }
    }

    /// <summary>Particles on a grid that fills a rectangle, slightly shaken so that they do not balance on each other.</summary>
    public static Particle[] Fill(double left, double bottom, double right, double top, float spacing)
    {
        var columns = (int)Math.Min((right - left) / spacing, Limits.Particles);
        var rows = (int)Math.Min((top - bottom) / spacing, Limits.Particles);
        var random = new Random(1);
        float Shake() => (random.NextSingle() - 0.5f) * 0.1f * spacing;
        return [.. (from row in Enumerable.Range(0, rows)
                    from column in Enumerable.Range(0, columns)
                    select new Particle(
                        (float)(left + (column + 0.5) * spacing) + Shake(), (float)(bottom + (row + 0.5) * spacing) + Shake(), 0, 0, 1))
            .Take(Limits.Particles)];
    }

    /// <summary>A pyramid of blocks with this many along its base, which rests at the given height.</summary>
    public static Body[] Pyramid(double left, int blocks, double bottom, Options options)
    {
        double size = options.BlockSize, step = size * 1.05;
        return [.. from row in Enumerable.Range(0, blocks)
                   from i in Enumerable.Range(0, blocks - row)
                   select options.Body(left + size / 2 + (i + row / 2.0) * step, bottom + size * (row + 0.5), size / 2, size / 2)];
    }

    /// <summary>A disk of particles on roughly circular orbits, around an optional heavy centre.</summary>
    public static Particle[] Disk(float cx, float cy, float radius, Options options)
    {
        var random = Random.Shared;
        var s = options.Settings;
        var hasCentre = options.CentreMass > 0;
        var result = new List<Particle>(options.DiskCount + 1);
        if (hasCentre) result.Add(new(cx, cy, 0, 0, options.CentreMass));

        const float hole = 0.08f; // keep clear of the centre, where orbits are too fast for the time step
        for (var i = 0; i < options.DiskCount; i++)
        {
            var fraction = MathF.Sqrt(hole * hole + (1 - hole * hole) * random.NextSingle());
            var r = radius * fraction;
            var (sin, cos) = MathF.SinCos(random.NextSingle() * MathF.Tau);

            // Treat the disk inside r as if it were concentrated at the centre: close enough.
            var enclosed = options.CentreMass + options.Mass * options.DiskCount * fraction * fraction;
            var pull = s.Gravity * enclosed * r / MathF.Pow(r * r + s.Softening * s.Softening, 1.5f);
            var speed = MathF.Sqrt(MathF.Max(0, pull * r));
            result.Add(new(cx + r * cos, cy + r * sin, -speed * sin, speed * cos, options.Mass));
        }
        return [.. result];
    }
}
