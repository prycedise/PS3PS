using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;
using Ps3ps.Protocol;
using Ps3ps.StandIn;

namespace Ps3ps.Tests;

public class ProtocolTests
{
    private static readonly TimeSpan Timeout = TimeSpan.FromSeconds(5);

    private static readonly Scene TwoBodies = new(
        new SimulationSettings { Gravity = 1, Softening = 0.5f, TimeStep = 0.25f, StepsPerFrame = 2, TargetFps = 0, Workers = 3 },
        [new(1, 2, 3, 4, 5), new(-1, -2, -3, -4, 8)]);

    // Golden bytes: the PS3 code will be written against this layout, so it must not drift.
    [Fact]
    public void SceneLayoutIsAsDocumented()
    {
        Assert.Equal(
            "00000002" + "3F800000" + "3F000000" + "3E800000" + // N, G, softening, dt
            "00000002" + "00000000" + "00000003" + "00000000" + // steps, fps, workers, reserved
            "3F800000" + "40000000" + "40A00000" + "00000000" + // x, y, mass, reserved
            "BF800000" + "C0000000" + "41000000" + "00000000" +
            "40400000" + "40800000" + "C0400000" + "C0800000",  // vx, vy
            Convert.ToHexString(Wire.EncodeScene(TwoBodies)));
    }

    [Fact]
    public void HeaderAndFrameLayoutAreAsDocumented()
    {
        var header = new byte[Wire.HeaderSize];
        Wire.WriteHeader(header, new(MessageType.Frame, 7, 80));
        Assert.Equal("50533350" + "0001" + "0006" + "00000007" + "00000050", Convert.ToHexString(header));

        var frame = new Frame
        {
            Step = 1, Time = 2, Count = 2, Workers = 3, ComputeUs = 4, ForceUs = 5, IntegrateUs = 6, SendUs = 7,
            Positions = [1, 2, -1, -2, 99, 99], // a reused buffer may be longer than needed
        };
        for (var i = 0; i < 6; i++) frame.WorkerUs[i] = (uint)(0x10 + i);
        var bytes = new byte[Wire.FrameSize(2)];
        Array.Fill(bytes, (byte)0xEE);
        Assert.Equal(80, Wire.EncodeFrame(frame, bytes));
        Assert.Equal(
            "00000001" + "40000000" + "00000002" + "00000003" +
            "00000004" + "00000005" + "00000006" + "00000007" +
            "00000010" + "00000011" + "00000012" + "00000013" + "00000014" + "00000015" + "00000002" + "00000000" +
            "3F800000" + "40000000" + "BF800000" + "C0000000",
            Convert.ToHexString(bytes));

        var back = new Frame();
        Wire.DecodeFrame(bytes, 9, back);
        Assert.Equal((9u, 1u, 2f, 2, 3), (back.RunId, back.Step, back.Time, back.Count, back.Workers));
        Assert.Equal(frame.WorkerUs, back.WorkerUs);
        Assert.Equal([1, 2, -1, -2], back.Positions);
    }

    [Fact]
    public void SceneSurvivesRoundTrip()
    {
        var back = Wire.DecodeScene(Wire.EncodeScene(TwoBodies));
        Assert.Equal(TwoBodies.Settings, back.Settings);
        Assert.Equal(TwoBodies.Particles, back.Particles);
    }

    private static async Task<SolverClient> Connect(StandInServer server)
    {
        var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, Timeout);
        client.Start();
        return client;
    }

    private static async Task<Frame> NextFrame(SolverClient client, Func<Frame, bool>? wanted = null)
    {
        var frame = new Frame();
        var deadline = DateTime.UtcNow + Timeout;
        while (DateTime.UtcNow < deadline)
        {
            if (client.TryTakeFrame(ref frame) && (wanted is null || wanted(frame))) return frame;
            await Task.Delay(2);
        }
        throw new TimeoutException("No frame arrived.");
    }

    [Fact]
    public async Task StepsRunsPausesAndReloads()
    {
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using var client = await Connect(server);
        Assert.Equal(("Stand-in", 8192), (client.Info.Name, client.Info.MaxParticles));

        await client.LoadAsync(TwoBodies);
        await client.RunAsync(1);
        var frame = await NextFrame(client);
        Assert.Equal((2u, 0.5f, 2, 3), (frame.Step, frame.Time, frame.Count, frame.Workers));
        await Task.Delay(50);
        Assert.False(client.TryTakeFrame(ref frame)); // one frame was asked for, one frame came

        await client.RunAsync();
        await NextFrame(client, f => f.Step > 100);
        await client.PauseAsync();
        await Task.Delay(200);
        client.TryTakeFrame(ref frame);
        await Task.Delay(50);
        Assert.False(client.TryTakeFrame(ref frame));

        // Reload while running: no frame of the old run may be seen again.
        await client.RunAsync();
        await client.LoadAsync(TwoBodies);
        await client.RunAsync(1);
        Assert.Equal(2u, (await NextFrame(client)).Step);
    }

    [Fact]
    public async Task KeepsToTheTargetFrameRate()
    {
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using var client = await Connect(server);
        await client.LoadAsync(TwoBodies with { Settings = TwoBodies.Settings with { TargetFps = 60 } });
        await client.RunAsync();
        await NextFrame(client);
        client.TakeTimings();
        var clock = System.Diagnostics.Stopwatch.StartNew();
        await Task.Delay(1000);
        var fps = client.TakeTimings().Frames / clock.Elapsed.TotalSeconds;
        Assert.InRange(fps, 54, 66);
    }

    [Fact]
    public async Task BadSceneIsReportedAndConnectionSurvives()
    {
        using var server = new StandInServer(IPAddress.Loopback, 0, maxParticles: 1);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, Timeout);
        var errors = new BlockingCollection<string>();
        client.ErrorReceived += errors.Add;
        client.Start();

        await client.LoadAsync(TwoBodies);
        Assert.True(errors.TryTake(out var error, Timeout));
        Assert.Contains("at most 1", error);
        await client.LoadAsync(TwoBodies with { Particles = [new(0, 0, 0, 0, 1)] });
        await client.RunAsync(1);
        await NextFrame(client);
    }

    [Fact]
    public async Task SecondClientIsRefusedUntilTheFirstLeaves()
    {
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using (await Connect(server))
        {
            var refusal = await Assert.ThrowsAsync<ProtocolException>(() => Connect(server));
            Assert.Contains("busy", refusal.Message);
        }
        using var next = await Connect(server);
    }

    [Fact]
    public async Task GarbageIsRejectedAndServerSurvives()
    {
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using (var tcp = new TcpClient())
        {
            await tcp.ConnectAsync("127.0.0.1", server.Port);
            await tcp.GetStream().WriteAsync("GET / HTTP/1.1\r\n"u8.ToArray());
            tcp.ReceiveTimeout = 5000;
            Assert.Equal(MessageType.Error, new MessageStream(tcp.GetStream()).Receive(out _).Type);
        }
        using var client = await Connect(server);
    }

    [Fact]
    public async Task ClientHearsWhenTheSolverGoesAway()
    {
        var server = new StandInServer(IPAddress.Loopback, 0);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, Timeout);
        var gone = new TaskCompletionSource<string>();
        client.Disconnected += gone.SetResult;
        client.Start();
        server.Dispose();
        await gone.Task.WaitAsync(Timeout);
    }
}
