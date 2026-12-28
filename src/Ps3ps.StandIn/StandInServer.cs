using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using System.Text;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

/// <summary>A solver on this PC that speaks the same protocol as the PS3. Serves one client at a time.</summary>
public sealed class StandInServer : IDisposable
{
    /// <summary>16 bytes each is 128 KB, about the most an SPU can hold in its 256 KB next to its code.</summary>
    public const int DefaultMaxParticles = 8192;

    private readonly string[]? nodes;
    private readonly RegionLimits limits;
    private readonly TcpListener listener;
    private readonly SolverInfo info;
    private readonly Action<string> log;
    private readonly ManualResetEventSlim idle = new(true);
    private readonly Lock gate = new();
    private Socket? active;
    private volatile bool stopping;

    public int Port => ((IPEndPoint)listener.LocalEndpoint).Port;

    public int Workers => info.Workers;
    public bool HasClient => !idle.IsSet;

    /// <param name="maxParticles">By default as many as the PS3; for a cluster, as many as its nodes accept.</param>
    /// <param name="nodes">
    /// Addresses of other solvers. If given, this server is a cluster: it shares the work with them.
    /// </param>
    /// <param name="unlimited">Accept as much as fits in memory, however slow it gets.</param>
    /// <param name="limits">What to accept as a node of a cluster that shares a world; no limits by default.</param>
    public StandInServer(
        IPAddress address, int port, int? maxParticles = null, Action<string>? log = null, string[]? nodes = null, bool unlimited = false,
        RegionLimits? limits = null)
    {
        this.limits = limits ?? RegionLimits.None;
        this.nodes = nodes;
        this.log = log ?? (_ => { });
        var workers = Math.Min(Wire.MaxWorkers, Environment.ProcessorCount);
        const uint kinds = 1u << (int)WorldKind.Rigid | 1u << (int)WorldKind.Liquid | 8;
        info = unlimited ? new(nodes is null ? "Stand-in" : "Cluster", Wire.MostParticles, workers, Wire.MostBodies,
                nodes is null ? kinds | 17 : kinds, 0, nodes is null ? Wire.MostParticles : 0)
            : nodes is null ? new("Stand-in", maxParticles ?? DefaultMaxParticles, workers, Wire.BodyLimit, kinds | 17, 0, Wire.ParticleLimit)
            : new("Cluster", maxParticles ?? Wire.ParticleLimit, workers, Wire.BodyLimit, kinds);
        listener = new TcpListener(address, port);
        listener.Start();
        new Thread(AcceptLoop) { IsBackground = true, Name = "Stand-in listener" }.Start();
    }

    private void AcceptLoop()
    {
        while (!stopping)
        {
            Socket socket;
            try { socket = listener.AcceptSocket(); }
            catch (Exception e) when (e is SocketException or ObjectDisposedException or InvalidOperationException)
            {
                if (stopping) return;
                continue;
            }

            // A client that just left may still be finishing its last frame.
            if (!idle.Wait(1000))
            {
                Refuse(socket);
                continue;
            }
            lock (gate)
            {
                if (stopping) { socket.Dispose(); return; }
                active = socket;
                idle.Reset();
            }
            new Thread(() => Serve(socket)) { IsBackground = true, Name = "Stand-in session" }.Start();
        }
    }

    private static void Refuse(Socket socket)
    {
        using var stream = new NetworkStream(socket, ownsSocket: true);
        try
        {
            socket.ReceiveTimeout = socket.SendTimeout = 1000;
            var messages = new MessageStream(stream);
            messages.Receive(out _); // closing with unread data would discard our answer
            SendError(messages, "The solver is busy with another client.");
        }
        catch (Exception e) when (e is IOException or ProtocolException) { }
    }

    private void Serve(Socket socket)
    {
        var who = socket.RemoteEndPoint;
        log($"{who} connected");
        try
        {
            socket.NoDelay = true;
            socket.SetSocketOption(SocketOptionLevel.Socket, SocketOptionName.KeepAlive, true);
            using var stream = new NetworkStream(socket, ownsSocket: true);
            var messages = new MessageStream(stream);
            if (info.MaxParticles > Wire.ParticleLimit) messages.MaxPayload = Wire.MostPayload;
            try
            {
                using var session = new Session(socket, messages, info, log, nodes, limits);
                session.Run();
            }
            catch (ProtocolException e)
            {
                log($"{who}: {e.Message}");
                SendError(messages, e.Message);
            }
        }
        catch (Exception e) when (e is IOException or SocketException or ObjectDisposedException)
        {
            // The usual way for a session to end: the client went away.
        }
        finally
        {
            log($"{who} disconnected");
            lock (gate) active = null;
            idle.Set();
        }
    }

    private static void SendError(MessageStream messages, string text) =>
        messages.Send(MessageType.Error, 0, Encoding.UTF8.GetBytes(text));

    public void Dispose()
    {
        lock (gate)
        {
            if (stopping) return;
            stopping = true;
            active?.Dispose();
        }
        listener.Stop();
        idle.Wait(2000);
    }

    /// <summary>One client. A single thread alternates between messages and frames, as the PPU will.</summary>
    private sealed class Session(
        Socket socket, MessageStream messages, SolverInfo info, Action<string> log, string[]? nodeAddresses,
        RegionLimits limits) : IDisposable
    {
        private readonly List<NodeClient> nodes = [];
        private NodeSolver? asNode;
        private LocalRegion? region; // as a node that shares a world
        private WorldKind regionKind;
        private readonly RegionStep regionStep = new();
        private byte[] answer = [];
        private readonly Frame frame = new();
        private byte[] payloadBuffer = [];
        private ISimulation? solver;
        private bool running;
        private uint framesLeft; // 0 = no limit
        private long framePeriod; // Stopwatch ticks; 0 = as fast as possible
        private long nextFrameAt;
        private int readySize; // of a frame that is computed but not sent; 0 = none

        public void Run()
        {
            if (messages.Receive(out _).Type != MessageType.Hello) throw new ProtocolException("Expected HELLO.");
            if (nodeAddresses is not null)
            {
                var missing = ConnectNodes();
                if (missing.Count > 0) throw new ProtocolException(missing[0]);
                info = info with
                {
                    Name = $"Cluster of {nodes.Count + 1}",
                };
            }
            messages.Send(MessageType.Welcome, 0, Wire.EncodeWelcome(info));

            using var timer = new FineTimer();
            while (true)
            {
                if (!running)
                {
                    HandleMessage();
                    continue;
                }
                var wait = framePeriod == 0 ? 0 : nextFrameAt - Stopwatch.GetTimestamp();
                if (socket.Poll(0, SelectMode.SelectRead)) HandleMessage();
                // Compute early and send on time, so that slow and fast frames arrive equally far apart.
                else if (readySize == 0) PrepareFrame();
                else if (wait <= 0) SendFrame();
                else if (wait > Stopwatch.Frequency / 500) Thread.Sleep(1);
                else Thread.SpinWait(50);
            }
        }

        /// <summary>Connects to the nodes that we have no connection to. Returns what went wrong.</summary>
        private List<string> ConnectNodes()
        {
            var problems = new List<string>();
            var attempts = nodeAddresses!.Where(a => nodes.TrueForAll(n => n.Address != a))
                .Select(a => (Address: a, Task: NodeClient.ConnectAsync(a, TimeSpan.FromSeconds(3)))).ToArray();
            foreach (var (address, task) in attempts)
            {
                try { nodes.Add(task.GetAwaiter().GetResult()); }
                catch (Exception e) when (e is IOException or SocketException or TimeoutException or ProtocolException or FormatException)
                {
                    problems.Add($"Node {address}: {e.Message}");
                }
            }
            return problems;
        }

        private ISimulation CreateGravity(Scene scene, int workers)
        {
            if (nodeAddresses is null) return new GravitySolver(scene, workers);
            Reconnect();
            // Every node has to know all the particles. Without limits, there may be more than some can take.
            var able = nodes.Where(n => n.Info.ParticlesAsNode >= scene.Particles.Length).ToArray();
            return new ClusterSolver(scene, workers, able, log);
        }

        private ISimulation CreateWorld(World world, int workers)
        {
            if (nodeAddresses is not null)
            {
                Reconnect();
                return WorldCluster.Create(world, workers, nodes, log);
            }
            return world.Kind == WorldKind.Rigid ? new RigidSolver(world, workers) : new LiquidSolver(world, workers);
        }

        /// <summary>A node that was lost in an earlier run gets another chance.</summary>
        private void Reconnect()
        {
            nodes.RemoveAll(n => !n.Connected);
            foreach (var problem in ConnectNodes()) log(problem);
        }

        /// <summary>For gravity, what the cluster and all of its nodes can take.</summary>
        private int MostInGravity => info.MaxParticles > Wire.ParticleLimit || nodes.Count == 0 ? info.MaxParticles
            : Math.Min(info.MaxParticles, nodes.Min(n => n.Info.ParticlesAsNode));

        private void HandleMessage()
        {
            var header = messages.Receive(out var payload);
            switch (header.Type)
            {
                case MessageType.Load:
                    var scene = Wire.DecodeScene(payload);
                    Load(header.RunId, scene.Validate(MostInGravity), scene.Settings.Workers, scene.Settings.TargetFps,
                        workers => CreateGravity(scene, workers));
                    break;
                case MessageType.LoadWorld:
                    var world = Wire.DecodeWorld(payload);
                    Load(header.RunId, world.Validate(info), world.Settings.Workers, world.Settings.TargetFps,
                        workers => CreateWorld(world, workers));
                    break;
                case MessageType.Pointer:
                    solver?.SetPointer(Wire.DecodePointer(payload));
                    break;
                case MessageType.Run:
                    var frames = Wire.DecodeRun(payload);
                    if (solver is null)
                    {
                        SendError(messages, "RUN without a scene.");
                        break;
                    }
                    if (!running) nextFrameAt = Stopwatch.GetTimestamp();
                    running = true;
                    framesLeft = frames;
                    break;
                case MessageType.Pause:
                    running = false;
                    break;
                case MessageType.NodeLoad when nodeAddresses is null:
                    Unload();
                    var (gravity, softening, mass) = Wire.DecodeNodeLoad(payload);
                    if (mass.Length > info.ParticlesAsNode) throw new ProtocolException("Too many particles for this node.");
                    asNode = new(gravity, softening, mass, info.Workers);
                    log($"part of a cluster, {mass.Length} particles");
                    break;
                case MessageType.Accelerate when asNode is not null:
                    var size = asNode.Accelerate(payload, ref answer);
                    messages.Send(MessageType.Accelerations, 0, answer.AsSpan(0, size));
                    break;
                case MessageType.NodeLimits when nodeAddresses is null:
                    messages.Send(MessageType.NodeLimits, 0, Wire.EncodeLimits(limits));
                    break;
                case MessageType.NodeWorld when nodeAddresses is null:
                    LoadRegion(Wire.DecodeWorld(payload));
                    break;
                case MessageType.NodeStep when region is not null:
                    var sequence = Wire.DecodeStep(payload, regionKind, regionStep);
                    if ((regionStep.Count > limits.Particles ? "Too many particles." : region.Problem(regionStep)) is { } problem) throw new ProtocolException(problem);
                    region.Step(regionStep);
                    var length = Wire.EncodeState(regionStep, regionKind, sequence, ref answer);
                    messages.Send(MessageType.NodeState, 0, answer.AsSpan(0, length));
                    break;
                default:
                    throw new ProtocolException($"Unexpected message type {(ushort)header.Type}.");
            }
        }

        private void LoadRegion(World world)
        {
            // It comes again whenever other bodies are near, so keep what can be used again.
            var problem = world.Kind == WorldKind.Liquid && world.Particles.Length == 0 // the liquid comes with the steps
                ? (world with { Particles = [default] }).Validate(int.MaxValue, int.MaxValue) : world.Validate(int.MaxValue, int.MaxValue);
            if (world.Kind == WorldKind.Rigid ? world.Bodies.Length > limits.Bodies
                : world.Bodies.Length > limits.Obstacles || world.Groups.Length > limits.Groups || world.Particles.Length > limits.GroupPlaces ||
                  Array.Exists(world.Groups, g => g.Count > limits.GroupSize))
                problem = "That is more than this node can take.";
            if (problem is not null) throw new ProtocolException(problem);
            if (region is null || regionKind != world.Kind)
            {
                Unload();
                log($"part of a cluster, {(world.Kind == WorldKind.Rigid ? "rigid bodies" : "liquid")}");
                (region, regionKind) = (new(world.Kind, info.Workers), world.Kind);
            }
            region.Load(world);
        }

        private void Load(uint runId, string? problem, int workersWanted, int targetFps, Func<int, ISimulation> create)
        {
            Unload();
            if (problem is not null)
            {
                SendError(messages, problem);
                return;
            }

            var workers = workersWanted == 0 ? info.Workers : Math.Min(workersWanted, info.Workers);
            try { solver = create(workers); }
            catch (OutOfMemoryException)
            {
                SendError(messages, "There is not enough memory for this scene.");
                return;
            }
            framePeriod = targetFps == 0 ? 0 : Stopwatch.Frequency / targetFps;
            frame.RunId = runId;
            frame.SendUs = 0;
            log($"run {runId}: {solver}, {workers} workers");
        }

        private void Unload()
        {
            running = false;
            solver?.Dispose();
            solver = null;
            asNode?.Dispose();
            asNode = null;
            region?.Dispose();
            region = null;
            readySize = 0;
        }

        private void PrepareFrame()
        {
            solver!.ComputeFrame(frame);
            var needed = Wire.FrameSize(frame.Count, frame.Stride);
            if (payloadBuffer.Length < needed) payloadBuffer = new byte[needed];
            readySize = Wire.EncodeFrame(frame, payloadBuffer);
        }

        /// <summary>A frame that is still waiting when a pause comes is kept for the next RUN.</summary>
        private void SendFrame()
        {
            var start = Stopwatch.GetTimestamp();
            messages.Send(MessageType.Frame, frame.RunId, payloadBuffer.AsSpan(0, readySize));
            readySize = 0;
            var now = Stopwatch.GetTimestamp();
            frame.SendUs = (uint)((now - start) * 1_000_000 / Stopwatch.Frequency);

            // Catch up after a late frame, but forget a long stall instead of racing through it.
            nextFrameAt = Math.Max(nextFrameAt + framePeriod, now - 3 * framePeriod);
            if (framesLeft > 0 && --framesLeft == 0) running = false;
        }

        public void Dispose()
        {
            Unload();
            foreach (var node in nodes) node.Dispose();
        }
    }

    /// <summary>What this PC does when it is a node of a cluster that runs elsewhere.</summary>
    private sealed class NodeSolver(float gravity, float softening, float[] mass, int workers) : GravitySolver(
        new(new() { Gravity = gravity, Softening = softening }, [.. mass.Select(m => new Particle(0, 0, 0, 0, m))]),
        workers, Wire.NodeChunk)
    {
        public int Accelerate(ReadOnlySpan<byte> request, ref byte[] answer)
        {
            var (from, to, sequence) = Wire.DecodeAccelerate(request, X, Y);
            var start = Stopwatch.GetTimestamp();
            Accelerate(from, to);
            var us = (uint)((Stopwatch.GetTimestamp() - start) * 1_000_000 / Stopwatch.Frequency);
            return Wire.EncodeAccelerations(from, to, sequence, us, Ax.AsSpan(from, to - from), Ay.AsSpan(from, to - from), ref answer);
        }
    }

    /// <summary>Asks Windows for 1 ms waits; the default of about 16 ms makes 60 fps pacing uneven.</summary>
    private sealed class FineTimer : IDisposable
    {
        public FineTimer() { if (OperatingSystem.IsWindows()) timeBeginPeriod(1); }
        public void Dispose() { if (OperatingSystem.IsWindows()) timeEndPeriod(1); }

        [DllImport("winmm.dll")] private static extern uint timeBeginPeriod(uint ms);
        [DllImport("winmm.dll")] private static extern uint timeEndPeriod(uint ms);
    }
}
