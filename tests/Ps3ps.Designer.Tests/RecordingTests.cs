using System.Net;
using System.Net.Http;
using Ps3ps.Protocol;
using Ps3ps.StandIn;

namespace Ps3ps.Designer.Tests;

public class RecordingTests
{
    private static Frame Picture(float x) => new() { Count = 1, Stride = 2, Positions = [x, 0, 99], Time = x };

    [Fact]
    public void KeepsCopiesUntilItHasEnough()
    {
        var recording = new Recording(3, 60, 1000);
        var frame = Picture(0);
        for (var i = 0; i < 5; i++)
        {
            frame.Positions[0] = i; // the reader uses its arrays again, too
            recording.Add(frame);
            Assert.Equal(i >= 2, recording.IsFull);
        }
        Assert.Equal(3, recording.Count);
        Assert.False(recording.OutOfMemory);
        Assert.Equal([0, 1, 2], Enumerable.Range(0, 3).Select(i => recording[i].Positions[0]));
        Assert.Equal(2, recording[0].Positions.Length);
    }

    [Fact]
    public void StopsWhenMemoryIsUsedUp()
    {
        var recording = new Recording(100, 60, 20); // two frames of 8 bytes, but not three
        for (var i = 0; i < 5; i++) recording.Add(Picture(i));
        Assert.Equal(2, recording.Count);
        Assert.True(recording.IsFull && recording.OutOfMemory);
        Assert.True(Recording.SensibleSize() > 1 << 20);
    }

    [Fact]
    public void PlaybackKeepsTimeAndLoops()
    {
        var recording = new Recording(10, 60, 1000);
        for (var i = 0; i < 10; i++) recording.Add(Picture(i));
        Assert.Equal(6, recording.Advance(3, 0.05, loop: false).Position, 6);
        Assert.Equal((9, true), recording.Advance(8, 1, loop: false));
        var (position, ended) = recording.Advance(9, 0.05, loop: true);
        Assert.Equal(2, position, 6);
        Assert.False(ended);
        Assert.InRange(recording.Advance(9, 1000, loop: true).Position, 0, 9.999999); // after the PC slept
    }

    [Fact]
    public async Task RecorderMissesNoFrame()
    {
        const int Frames = 300;
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, TimeSpan.FromSeconds(5));
        client.Start();
        var world = new World(WorldKind.Rigid, new() { TargetFps = 0 }, [new(0, 100, 0, 1, 1, 0, 0, 0, 1, 0.5f, 0)], []);
        for (var run = 0; run < 2; run++) // a new run starts from nothing
        {
            var recording = new Recording(Frames, 60, 1 << 20);
            await client.LoadAsync(world);
            client.Recorder = recording.Add;
            await client.RunAsync(Frames);
            for (var i = 0; i < 1000 && !recording.IsFull; i++) await Task.Delay(10);
            Assert.Equal(Frames, recording.Count);
            for (var i = 0; i < Frames; i++) Assert.Equal((i + 1) / 60f, recording[i].Time, 3);
        }
    }

    [Fact]
    public async Task StatusPageTellsWhetherSomeoneIsConnected()
    {
        using var server = new StandInServer(IPAddress.Loopback, 0);
        using var page = new StatusPage(IPAddress.Loopback, 0, server.Port, () => server.HasClient ? "busy <now>" : "ready");
        using var http = new HttpClient();
        var address = $"http://127.0.0.1:{page.Port}/";
        Assert.Contains("ready", await http.GetStringAsync(address));
        using var client = await SolverClient.ConnectAsync("127.0.0.1", server.Port, TimeSpan.FromSeconds(5));
        var text = await http.GetStringAsync(address);
        Assert.Contains("busy &lt;now&gt;", text);
        Assert.Contains($":{server.Port}", text);
    }
}