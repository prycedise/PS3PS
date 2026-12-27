using System.Diagnostics;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>Something the server can run.</summary>
public interface ISimulation : IDisposable
{
    /// <summary>Advances one frame and fills in everything but the run id and send time.</summary>
    void ComputeFrame(Frame frame);

    void SetPointer(PointerState pointer);
}

/// <summary>
/// Threads that wait for work, as the SPUs do. One caller at a time hands all of them the same
/// job, and each finds its share by its index.
/// </summary>
public sealed class WorkerPool : IDisposable
{
    private readonly Barrier barrier;
    private readonly Thread[] threads;
    private readonly long[] ticks;
    private Action<int>? job;

    public WorkerPool(int workers)
    {
        ticks = new long[workers];
        barrier = new Barrier(workers + 1);
        threads = new Thread[workers];
        for (var w = 0; w < workers; w++)
        {
            var index = w;
            threads[w] = new Thread(() => Work(index)) { IsBackground = true, Name = $"Solver worker {w}" };
            threads[w].Start();
        }
    }

    /// <summary>The part of 0..count that belongs to a worker.</summary>
    public (int From, int To) Slice(int worker, int count) =>
        ((int)((long)count * worker / threads.Length), (int)((long)count * (worker + 1) / threads.Length));

    /// <summary>Runs the job on every worker and waits for all of them. The job must not throw.</summary>
    public void Run(Action<int> work)
    {
        job = work;
        barrier.SignalAndWait(); // release the workers
        barrier.SignalAndWait(); // wait for all of them to finish
    }

    private void Work(int index)
    {
        while (true)
        {
            barrier.SignalAndWait();
            if (job is null) return;
            var start = Stopwatch.GetTimestamp();
            job(index);
            ticks[index] += Stopwatch.GetTimestamp() - start;
            barrier.SignalAndWait();
        }
    }

    public void ResetTimes() => Array.Clear(ticks);

    /// <summary>Writes the timings of a frame, given how long its first phase and all of it took.</summary>
    public void Report(Frame frame, long firstPhase, long total)
    {
        frame.Workers = threads.Length;
        frame.ComputeUs = Microseconds(total);
        frame.ForceUs = Microseconds(firstPhase);
        frame.IntegrateUs = Microseconds(total - firstPhase);
        Array.Clear(frame.WorkerUs);
        for (var w = 0; w < threads.Length; w++) frame.WorkerUs[w] = Microseconds(ticks[w]);
    }

    private static uint Microseconds(long ticks) => (uint)(ticks * 1_000_000 / Stopwatch.Frequency);

    public void Dispose()
    {
        job = null;
        barrier.SignalAndWait();
        foreach (var t in threads) t.Join();
        barrier.Dispose();
    }
}