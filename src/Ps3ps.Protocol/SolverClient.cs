using System.Net.Sockets;
using System.Text;

namespace Ps3ps.Protocol;

/// <summary>Sums over the frames received since the last call to <see cref="SolverClient.TakeTimings"/>.</summary>
public sealed class TimingTotals
{
    public int Frames;
    public long Bytes;
    public long ComputeUs, ForceUs, IntegrateUs, SendUs;
    public readonly long[] WorkerUs = new long[Wire.MaxWorkers];
}

/// <summary>
/// The designer's end of a connection. A background thread reads all the time, as the protocol
/// requires, and keeps only the newest frame unless there is a <see cref="Recorder"/>. Events are raised on that thread.
/// </summary>
public sealed class SolverClient : IDisposable
{
    private readonly TcpClient tcp;
    private readonly MessageStream messages;
    private readonly Lock frameLock = new();
    private Frame incoming = new();
    private Frame newest = new();
    private bool hasNewFrame;
    private TimingTotals totals = new();
    private uint runId;
    private volatile bool disposed;

    public SolverInfo Info { get; }

    /// <summary>
    /// Gets every frame of the current run, on the reading thread. The arrays are reused, so copy what you
    /// need. Set it between loading and running.
    /// </summary>
    public Action<Frame>? Recorder { get; set; }

    public event Action<string>? ErrorReceived;

    /// <summary>The connection failed or the solver closed it. Not raised by Dispose.</summary>
    public event Action<string>? Disconnected;

    private SolverClient(TcpClient tcp, MessageStream messages, SolverInfo info)
    {
        this.tcp = tcp;
        this.messages = messages;
        Info = info;
    }

    /// <summary>Connects and shakes hands. Call <see cref="Start"/> once the events are hooked up.</summary>
    public static async Task<SolverClient> ConnectAsync(string host, int port, TimeSpan timeout)
    {
        var (tcp, messages, info) = await OpenAsync(host, port, timeout).ConfigureAwait(false);
        return new(tcp, messages, info);
    }

    internal static async Task<(TcpClient, MessageStream, SolverInfo)> OpenAsync(string host, int port, TimeSpan timeout)
    {
        var tcp = new TcpClient { NoDelay = true };
        try
        {
            using (var cancel = new CancellationTokenSource(timeout))
            {
                try { await tcp.ConnectAsync(host, port, cancel.Token).ConfigureAwait(false); }
                catch (OperationCanceledException) { throw new TimeoutException($"No answer from {host}:{port}."); }
            }

            tcp.SendTimeout = 5000;
            tcp.ReceiveTimeout = (int)timeout.TotalMilliseconds;
            var messages = new MessageStream(tcp.GetStream());
            var info = await Task.Run(() => Handshake(messages)).ConfigureAwait(false);
            tcp.ReceiveTimeout = 0;
            if (Math.Max(info.MaxParticles, info.ParticlesAsNode) > Wire.ParticleLimit) // one step may take many seconds
            {
                messages.MaxPayload = Wire.MostPayload;
                tcp.SendTimeout = 0;
            }
            return (tcp, messages, info);
        }
        catch
        {
            tcp.Dispose();
            throw;
        }
    }

    private static SolverInfo Handshake(MessageStream messages)
    {
        messages.Send(MessageType.Hello);
        var header = messages.Receive(out var payload);
        return header.Type switch
        {
            MessageType.Welcome => Wire.DecodeWelcome(payload),
            MessageType.Error => throw new ProtocolException(Encoding.UTF8.GetString(payload)),
            _ => throw new ProtocolException($"Expected WELCOME, got {header.Type}."),
        };
    }

    public void Start() => new Thread(ReadLoop) { IsBackground = true, Name = "Solver reader" }.Start();

    /// <summary>Sends a scene as a new run. Frames of earlier runs are dropped from here on.</summary>
    public Task LoadAsync(Scene scene) => LoadAsync(MessageType.Load, () => Wire.EncodeScene(scene));

    public Task LoadAsync(World world) => LoadAsync(MessageType.LoadWorld, () => Wire.EncodeWorld(world));

    private Task LoadAsync(MessageType type, Func<byte[]> encode)
    {
        uint id;
        lock (frameLock)
        {
            id = ++runId;
            hasNewFrame = false;
            totals = new();
            Recorder = null;
        }
        return Task.Run(() => messages.Send(type, id, encode()));
    }

    /// <param name="frames">How many frames to compute; 0 means until paused.</param>
    public Task RunAsync(uint frames = 0) =>
        Task.Run(() => messages.Send(MessageType.Run, runId, Wire.EncodeRun(frames)));

    /// <summary>Sent on the calling thread, so that a drag arrives in order.</summary>
    public void SendPointer(PointerState pointer) =>
        messages.Send(MessageType.Pointer, runId, Wire.EncodePointer(pointer));

    public Task PauseAsync() => Task.Run(() => messages.Send(MessageType.Pause, runId));

    /// <summary>Swaps the newest unseen frame into <paramref name="frame"/>. False if there is none.</summary>
    public bool TryTakeFrame(ref Frame frame)
    {
        lock (frameLock)
        {
            if (!hasNewFrame) return false;
            (frame, newest) = (newest, frame);
            hasNewFrame = false;
            return true;
        }
    }

    public TimingTotals TakeTimings()
    {
        lock (frameLock)
        {
            var result = totals;
            totals = new();
            return result;
        }
    }

    private void ReadLoop()
    {
        string reason;
        try
        {
            while (true)
            {
                var header = messages.Receive(out var payload);
                switch (header.Type)
                {
                    case MessageType.Frame:
                        Wire.DecodeFrame(payload, header.RunId, incoming);
                        PublishFrame(Wire.HeaderSize + header.Length);
                        break;
                    case MessageType.Error:
                        ErrorReceived?.Invoke(Encoding.UTF8.GetString(payload));
                        break;
                    default:
                        throw new ProtocolException($"Unexpected {header.Type} message.");
                }
            }
        }
        catch (EndOfStreamException) { reason = "The solver closed the connection."; }
        catch (Exception e) when (e is IOException or ObjectDisposedException or ProtocolException) { reason = e.Message; }

        var wanted = disposed;
        Dispose();
        if (!wanted) Disconnected?.Invoke(reason);
    }

    private void PublishFrame(int bytes)
    {
        lock (frameLock)
        {
            if (incoming.RunId != runId) return;
            Recorder?.Invoke(incoming);
            totals.Frames++;
            totals.Bytes += bytes;
            totals.ComputeUs += incoming.ComputeUs;
            totals.ForceUs += incoming.ForceUs;
            totals.IntegrateUs += incoming.IntegrateUs;
            totals.SendUs += incoming.SendUs;
            for (var i = 0; i < Wire.MaxWorkers; i++) totals.WorkerUs[i] += incoming.WorkerUs[i];
            (incoming, newest) = (newest, incoming);
            hasNewFrame = true;
        }
    }

    public void Dispose()
    {
        disposed = true;
        tcp.Dispose();
    }
}
