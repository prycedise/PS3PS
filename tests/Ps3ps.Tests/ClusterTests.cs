using System.Net;
using Ps3ps.Protocol;
using Ps3ps.StandIn;

namespace Ps3ps.Tests;

public class ClusterTests
{
    private static readonly TimeSpan Timeout = TimeSpan.FromSeconds(5);

    private static Scene RandomScene(int count, int steps = 5)
    {
        var random = new Random(count);
        float Next(float range) => (random.NextSingle() * 2 - 1) * range;
        return new(new() { StepsPerFrame = steps, TargetFps = 0 },
            [.. Enumerable.Range(0, count).Select(_ => new Particle(Next(100), Next(100), Next(5), Next(5), 1))]);
    }

    private static StandInServer Node() => new(IPAddress.Loopback, 0);

    private static void AssertSame(Scene scene, Frame frame, int frames)
    {
        using var alone = new GravitySolver(scene, 2);
        var expected = new Frame();
        for (var i = 0; i < frames; i++) alone.ComputeFrame(expected);
        Assert.Equal((expected.Step, expected.Count), (frame.Step, frame.Count));
        for (var i = 0; i < frame.Count * 2; i++) Assert.Equal(expected.Positions[i], frame.Positions[i], 0.001f);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(33)]
    [InlineData(700)]
    public async Task ClusterGivesTheSameResultAsOneMachine(int count)
    {
        using var first = Node();
        using var second = Node();
        using var a = await NodeClient.ConnectAsync($"127.0.0.1:{first.Port}", Timeout);
        using var b = await NodeClient.ConnectAsync($"127.0.0.1:{second.Port}", Timeout);
        var scene = RandomScene(count);
        using var cluster = new ClusterSolver(scene, 2, [a, b]);
        var frame = new Frame();
        for (var i = 0; i < 4; i++) cluster.ComputeFrame(frame); // the shares change as it goes
        AssertSame(scene, frame, 4);
        Assert.Equal(3, frame.Workers);
        Assert.Equal(1, cluster.Shares.Sum(), 1e-9);
    }

    [Fact]
    public async Task ClusterCarriesOnWithoutALostNode()
    {
        var node = Node();
        using var client = await NodeClient.ConnectAsync($"127.0.0.1:{node.Port}", Timeout);
        var scene = RandomScene(500);
        using var cluster = new ClusterSolver(scene, 2, [client]);
        var frame = new Frame();
        cluster.ComputeFrame(frame);
        Assert.Equal(2, cluster.Machines);
        node.Dispose();
        cluster.ComputeFrame(frame);
        cluster.ComputeFrame(frame);
        Assert.Equal((1, 1), (cluster.Machines, frame.Workers));
        AssertSame(scene, frame, 3);
    }

    [Fact]
    public async Task ClusterServesTheDesignerLikeAnyOtherSolver()
    {
        using var node = Node();
        using var server = new StandInServer(IPAddress.Loopback, 0, nodes: [$"127.0.0.1:{node.Port}"]);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, Timeout);
        client.Start();
        Assert.Equal("Cluster of 2", client.Info.Name);
        Assert.False(client.Info.Supports(WorldKind.Liquid));

        var scene = RandomScene(200);
        for (var run = 0; run < 2; run++) // the nodes are kept for the next run
        {
            await client.LoadAsync(scene);
            await client.RunAsync(1);
            var frame = new Frame();
            var deadline = DateTime.UtcNow + Timeout;
            while (!client.TryTakeFrame(ref frame))
            {
                Assert.True(DateTime.UtcNow < deadline);
                await Task.Delay(1);
            }
            Assert.Equal(2, frame.Workers);
            AssertSame(scene, frame, 1);
        }
    }

    [Fact]
    public async Task UnreachableNodeIsNamed()
    {
        int port;
        using (var gone = Node()) port = gone.Port;
        using var server = new StandInServer(IPAddress.Loopback, 0, nodes: [$"127.0.0.1:{port}"]);
        var e = await Assert.ThrowsAsync<ProtocolException>(() => SolverClient.ConnectAsync("127.0.0.1", server.Port, Timeout));
        Assert.Contains($"127.0.0.1:{port}", e.Message);
    }

    [Fact]
    public void NodeLayoutIsAsDocumented()
    {
        byte[] b = [];
        var mass = new float[32];
        mass[0] = 1;
        Assert.Equal(16 + 128, Wire.EncodeNodeLoad(2, 0.5f, mass, ref b));
        Assert.Equal("00000020" + "40000000" + "3F000000" + "00000000" + "3F800000" + "00000000", Convert.ToHexString(b.AsSpan(0, 24)));

        float[] x = new float[64], y = new float[64];
        (x[0], y[0]) = (1, -1);
        Assert.Equal(16 + 512, Wire.EncodeAccelerate(32, 64, 7, x, y, ref b));
        Assert.Equal("00000020" + "00000040" + "00000007" + "00000000" + "3F800000", Convert.ToHexString(b.AsSpan(0, 20)));
        Assert.Equal("BF800000", Convert.ToHexString(b.AsSpan(16 + 256, 4)));

        Assert.Equal(16 + 256, Wire.EncodeAccelerations(32, 64, 7, 9, x.AsSpan(0, 32), y.AsSpan(0, 32), ref b));
        Assert.Equal("00000020" + "00000040" + "00000007" + "00000009" + "3F800000", Convert.ToHexString(b.AsSpan(0, 20)));
        Assert.Equal("BF800000", Convert.ToHexString(b.AsSpan(16 + 128, 4)));
    }
}
