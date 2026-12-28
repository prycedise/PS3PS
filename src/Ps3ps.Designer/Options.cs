using System.ComponentModel;
using Ps3ps.Protocol;

namespace Ps3ps.Designer;

/// <summary>The tabs of the app.</summary>
public enum SceneKind { Gravity, Rigid, Liquid }

/// <summary>The numbers in the side panel of one tab. Setters throw on bad input, which WPF shows as a red box.</summary>
public sealed class Options(SceneKind kind = SceneKind.Gravity) : INotifyPropertyChanged
{
    public SceneKind Kind => kind;

    public event PropertyChangedEventHandler? PropertyChanged;

    /// <summary>A setting that is saved with the scene was changed.</summary>
    public event Action? SettingsEdited;

    private SimulationSettings settings = new();
    private WorldSettings world = new();

    /// <summary>For the rigid and liquid tabs, which do not use <see cref="Settings"/>.</summary>
    public WorldSettings World
    {
        get => world;
        set
        {
            world = value;
            PropertyChanged?.Invoke(this, new(null));
        }
    }

    public SimulationSettings Settings
    {
        get => settings;
        set
        {
            settings = value;
            PropertyChanged?.Invoke(this, new(null)); // refresh every box
        }
    }

    public float Gravity { get => settings.Gravity; set => Edit(settings with { Gravity = Finite(value) }); }
    public float Softening { get => settings.Softening; set => Edit(settings with { Softening = AtLeast(1e-6f, value) }); }

    public float WorldGravity { get => world.Gravity; set => Edit(world with { Gravity = Finite(value) }); }
    public int Substeps { get => world.Substeps; set => Edit(world with { Substeps = Within(1, 50, value) }); }
    public float Spacing { get => world.Spacing; set => Edit(world with { Spacing = Between(Protocol.World.SmallestSize, 1000, value) }); }
    public float Viscosity { get => world.Viscosity; set => Edit(world with { Viscosity = Between(0, 1, value) }); }

    // Every tab has these.
    private bool IsLiquid => kind == SceneKind.Liquid;
    private bool IsGravity => kind == SceneKind.Gravity;

    public float TimeStep
    {
        get => IsGravity ? settings.TimeStep : world.TimeStep;
        set
        {
            AtLeast(1e-9f, value);
            Edit(settings with { TimeStep = value });
            Edit(world with { TimeStep = value });
        }
    }

    public int StepsPerFrame
    {
        get => IsGravity ? settings.StepsPerFrame : world.StepsPerFrame;
        set
        {
            Within(1, 1000, value);
            Edit(settings with { StepsPerFrame = value });
            Edit(world with { StepsPerFrame = value });
        }
    }

    public int TargetFps
    {
        get => IsGravity ? settings.TargetFps : world.TargetFps;
        set
        {
            Within(0, 1000, value);
            Edit(settings with { TargetFps = value });
            Edit(world with { TargetFps = value });
        }
    }

    public int Workers
    {
        get => IsGravity ? settings.Workers : world.Workers;
        set
        {
            Within(0, Wire.MaxWorkers, value);
            Edit(settings with { Workers = value });
            Edit(world with { Workers = value });
        }
    }

    // Not saved with the scene, like everything from here on.
    private float preRenderSeconds = 10;

    /// <summary>How long a pre-rendered run takes to play.</summary>
    public float PreRenderSeconds { get => preRenderSeconds; set => preRenderSeconds = Between(0.1f, 3600, value); }

    // Tool options.
    private float mass = 1, brushRadius = kind == SceneKind.Gravity ? 20 : 0.5f, centreMass = 2000;
    private int brushCount = 5, diskCount = 1000;

    public float Mass { get => mass; set => mass = Finite(value); }
    public float BrushRadius { get => brushRadius; set => brushRadius = AtLeast(1e-3f, value); }
    public int BrushCount { get => brushCount; set => brushCount = Within(1, 1000, value); }
    public int DiskCount { get => diskCount; set => diskCount = Within(1, Limits.Particles, value); }
    public float CentreMass { get => centreMass; set => centreMass = AtLeast(0, value); }

    // For bodies
    private float density = 1, friction = 0.6f, bounce = 0.1f, thickness = 0.3f, blockSize = 0.8f;

    public float Density { get => density; set => density = IsLiquid ? Between(0.05f, 50, value) : Between(1e-6f, 1e6f, value); }
    public float Friction { get => friction; set => friction = Between(0, 100, value); }
    public float Bounce { get => bounce; set => bounce = Between(0, 1, value); }
    public float Thickness { get => thickness; set => thickness = Between(0.02f, 1000, value); }
    public float BlockSize { get => blockSize; set => blockSize = Between(0.02f, 1000, value); }
    public bool Fixed { get; set; }

    // For bodies among liquid
    private float softness = 0.5f;

    /// <summary>0 = fixed in place, 1 = solid, 2 = soft: the order in the list.</summary>
    public int MaterialChoice { get; set; } = 2;
    public float Softness { get => softness; set => softness = Between(0, 1, value); }

    /// <summary>A body made of the chosen material.</summary>
    public Body Body(double x, double y, double halfWidth, double halfHeight, double angle = 0, bool isFixed = false) =>
        new((float)x, (float)y, (float)angle, (float)halfWidth, (float)halfHeight, 0, 0, 0,
            isFixed || (IsLiquid ? MaterialChoice == 0 : Fixed) ? 0 : density, friction, bounce,
            IsLiquid && !isFixed && MaterialChoice == 2 ? Material.Soft : Material.Solid, softness);

    /// <summary>A rope is as thick as the particles that it is made of.</summary>
    public Body Rope(double x, double y, double halfLength, double angle) =>
        new((float)x, (float)y, (float)angle, (float)halfLength, Math.Max(Protocol.World.SmallestSize, Spacing / 2), 0, 0, 0,
            density, friction, 0, Material.Rope);

    private void Edit(WorldSettings changed)
    {
        if (changed == world) return;
        world = changed;
        SettingsEdited?.Invoke();
    }

    private void Edit(SimulationSettings changed)
    {
        if (changed == settings) return;
        settings = changed;
        SettingsEdited?.Invoke();
    }

    private static float Finite(float v) => float.IsFinite(v) ? v : throw new ArgumentException("Must be a number.");

    private static float AtLeast(float min, float v) =>
        Finite(v) >= min ? v : throw new ArgumentException($"Must be at least {min}.");

    private static float Between(float min, float max, float v) =>
        v >= min && v <= max ? v : throw new ArgumentException($"Must be from {min} to {max}.");

    private static int Within(int min, int max, int v) =>
        v >= min && v <= max ? v : throw new ArgumentException($"Must be from {min} to {max}.");
}
