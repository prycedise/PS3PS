using System.Runtime.InteropServices;
using Ps3ps.Protocol;

namespace Ps3ps.Designer;

/// <summary>
/// Frames computed ahead, to play back smoothly however long they took. The thread that reads from the
/// solver adds them, while the window looks at those that are there.
/// </summary>
public sealed class Recording(int wanted, double framesPerSecond, long mostBytes)
{
    /// <param name="Positions">Laid out as in <see cref="Frame.Positions"/>.</param>
    public sealed record Picture(float[] Positions, int Count, int Stride, float Time);

    private readonly Lock gate = new();
    private readonly List<Picture> pictures = [];
    private long bytes;
    private bool outOfMemory;

    public int Wanted => wanted;
    public double FramesPerSecond => framesPerSecond;

    public int Count { get { lock (gate) return pictures.Count; } }
    public bool OutOfMemory { get { lock (gate) return outOfMemory; } }
    public bool IsFull { get { lock (gate) return outOfMemory || pictures.Count >= wanted; } }
    public Picture this[int i] { get { lock (gate) return pictures[i]; } }

    public void Add(Frame frame)
    {
        lock (gate)
        {
            if (outOfMemory || pictures.Count >= wanted) return;
            var floats = frame.Count * frame.Stride;
            if (bytes + floats * 4L > mostBytes)
            {
                outOfMemory = true;
                return;
            }
            try { pictures.Add(new(frame.Positions.AsSpan(0, floats).ToArray(), frame.Count, frame.Stride, frame.Time)); }
            catch (OutOfMemoryException) { outOfMemory = true; }
            bytes += floats * 4L;
        }
    }

    /// <summary>Where playback is after some more seconds, in frames. It stops at the last one unless it loops.</summary>
    public (double Position, bool Ended) Advance(double position, double seconds, bool loop)
    {
        var count = Count;
        position += seconds * framesPerSecond;
        if (position < count) return (position, false);
        return loop && count > 0 ? (position % count, false) : (Math.Max(0, count - 1), true);
    }

    /// <summary>Half of the memory that is free now, so that the PC stays usable.</summary>
    public static long SensibleSize()
    {
        var status = new MemoryStatus { Length = (uint)Marshal.SizeOf<MemoryStatus>() };
        return GlobalMemoryStatusEx(ref status) ? (long)(status.AvailablePhysical / 2) : 1L << 30;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct MemoryStatus
    {
        public uint Length, Load;
        public ulong TotalPhysical, AvailablePhysical, TotalPageFile, AvailablePageFile, TotalVirtual, AvailableVirtual, AvailableExtended;
    }

    [DllImport("kernel32.dll")]
    [return: MarshalAs(UnmanagedType.Bool)]
    private static extern bool GlobalMemoryStatusEx(ref MemoryStatus status);
}
