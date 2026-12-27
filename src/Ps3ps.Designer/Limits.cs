using Ps3ps.Protocol;

namespace Ps3ps.Designer;

/// <summary>How much a scene can hold. The solver that it runs on may take less, and says so.</summary>
public static class Limits
{
    /// <summary>Whether the user has asked to go without them, as far as the PC's memory allows.</summary>
    public static bool Off { get; set; }

    public static int Particles => Off ? Wire.MostParticles : Wire.ParticleLimit;
    public static int Bodies => Off ? Wire.MostBodies : Wire.BodyLimit;

    /// <summary>90 rows is about the usual limit on bodies.</summary>
    public static int PyramidRows => Off ? 1000 : 90;
}