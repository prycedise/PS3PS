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
/// job, and each finds its share by its index. The caller does the first share itself.
/// </summary>
/// <remarks>
/// A step consists of up to a hundred short jobs, and waking a sleeping thread can take longer than one of
/// them, above all on Linux. So threads watch for the next job for a moment before they go to sleep.
/// </remarks>
public sealed class WorkerPool : IDisposable
{
    private static readonly long Patience = Stopwatch.Frequency / 5000; // 0.2 ms

    private readonly Thread[] threads; // of the second worker and on
    private readonly long[] ticks;
    private readonly object jobs = new(), results = new(); // to sleep on
    private Action<int>? job;
    private int round;    // goes up with every job
    private int unfinished; // threads still working on it
    private int sleepers, callerSleeps;

    public WorkerPool(int workers)
    {
        ticks = new long[workers];
        threads = new Thread[workers - 1];
        for (var w = 1; w < workers; w++)
        {
            var index = w;
            threads[w - 1] = new Thread(() => Work(index)) { IsBackground = true, Name = $"Solver worker {w}" };
            threads[w - 1].Start();
        }
    }

    /// <summary>The part of 0..count that belongs to a worker.</summary>
    public (int From, int To) Slice(int worker, int count) =>
        ((int)((long)count * worker / ticks.Length), (int)((long)count * (worker + 1) / ticks.Length));

    /// <summary>Runs the job on every worker and waits for all of them. The job must not throw.</summary>
    public void Run(Action<int> work)
    {
        Start(work);
        DoShare(work, 0);
        if (Watch(() => Volatile.Read(ref unfinished) == 0)) return;
        lock (results)
        {
            Interlocked.Exchange(ref callerSleeps, 1);
            while (Volatile.Read(ref unfinished) > 0) Monitor.Wait(results);
            callerSleeps = 0;
        }
    }

    private void Start(Action<int>? work)
    {
        job = work;
        unfinished = threads.Length;
        // Either this sees the sleeper, or the sleeper sees the new round: both write before they read.
        Interlocked.Increment(ref round);
        if (Volatile.Read(ref sleepers) == 0) return;
        lock (jobs) Monitor.PulseAll(jobs);
    }

    private void Work(int index)
    {
        for (var seen = 0; ; seen++)
        {
            if (!Watch(() => Volatile.Read(ref round) != seen))
            {
                lock (jobs)
                {
                    Interlocked.Increment(ref sleepers);
                    while (Volatile.Read(ref round) == seen) Monitor.Wait(jobs);
                    Interlocked.Decrement(ref sleepers);
                }
            }
            if (job is not { } work) return;
            DoShare(work, index);
            if (Interlocked.Decrement(ref unfinished) > 0 || Volatile.Read(ref callerSleeps) == 0) continue;
            lock (results) Monitor.PulseAll(results);
        }
    }

    private void DoShare(Action<int> work, int index)
    {
        var start = Stopwatch.GetTimestamp();
        work(index);
        ticks[index] += Stopwatch.GetTimestamp() - start;
    }

    /// <summary>False if it did not happen soon. Lets other threads have the processor if they need it.</summary>
    private static bool Watch(Func<bool> happened)
    {
        var start = Stopwatch.GetTimestamp();
        for (var i = 0; !happened(); i++)
        {
            if (i < 50) Thread.SpinWait(10);
            else if (Stopwatch.GetTimestamp() - start < Patience) Thread.Yield();
            else return false;
        }
        return true;
    }
    public void ResetTimes() => Array.Clear(ticks);

    /// <summary>Writes the timings of a frame, given how long its first phase and all of it took.</summary>
    public void Report(Frame frame, long firstPhase, long total)
    {
        frame.Workers = ticks.Length;
        frame.ComputeUs = Microseconds(total);
        frame.ForceUs = Microseconds(firstPhase);
        frame.IntegrateUs = Microseconds(total - firstPhase);
        Array.Clear(frame.WorkerUs);
        for (var w = 0; w < ticks.Length; w++) frame.WorkerUs[w] = Microseconds(ticks[w]);
    }

    private static uint Microseconds(long ticks) => (uint)(ticks * 1_000_000 / Stopwatch.Frequency);

    public void Dispose()
    {
        Start(null);
        foreach (var t in threads) t.Join();
    }
}