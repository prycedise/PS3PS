using System.Net;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using Ps3ps.Protocol;
using Ps3ps.StandIn;

var port = Wire.DefaultPort;
var address = IPAddress.Loopback;
string? compareWith = null;
var most = int.MaxValue;
string? only = null;
var nodes = new List<string>();
var unlimited = false;
int? statusPort = null;

for (var i = 0; i < args.Length; i++)
{
    if (args[i] == "--lan") address = IPAddress.Any;
    else if (args[i] == "--no-limits") unlimited = true;
    else if (args[i] == "--port" && i + 1 < args.Length && ushort.TryParse(args[i + 1], out var p)) { port = p; i++; }
    else if (args[i] == "--status" && i + 1 < args.Length && ushort.TryParse(args[i + 1], out var s)) { statusPort = s; i++; }
    else if (args[i] == "--compare" && i + 1 < args.Length) compareWith = args[++i];
    else if (args[i] == "--most" && i + 1 < args.Length && int.TryParse(args[i + 1], out var m) && m > 0) { most = m; i++; }
    else if (args[i] == "--only" && i + 1 < args.Length && Comparison.Parts.Contains(args[i + 1])) only = args[++i];
    else if (args[i] == "--node" && i + 1 < args.Length) nodes.Add(args[++i]);
    else
    {
        Console.Error.WriteLine("""
            Usage: Ps3ps.StandIn [--port N] [--lan] [--no-limits] [--status PORT] [--node ADDRESS]...
                   Ps3ps.StandIn --compare ADDRESS [--port N] [--most N] [--only PART]
              --port N           port to use (default 38300)
              --lan              accept connections from other machines, not only this PC
              --no-limits        accept as many particles and bodies as fit in memory
              --status PORT      also show a web page there that says how it is doing
              --node ADDRESS     share the work with the solver there, such as a PS3; repeat for more
              --compare ADDRESS  check another solver, such as the PS3, against this one
              --most N           check with at most this many particles or bodies
              --only PART        check only gravity, rigid, liquid, bodies, cluster or worlds
            """);
        return 1;
    }
}

if (compareWith is not null) return await Comparison.RunAsync(compareWith, port, Console.Out, most, only) ? 0 : 1;

try
{
    using var server = new StandInServer(address, port, log: Console.WriteLine, nodes: nodes.Count > 0 ? [.. nodes] : null,
        unlimited: unlimited);
    using var page = statusPort is { } at ? new StatusPage(address, at, server.Port, () =>
        (server.HasClient ? "Connected to a designer or cluster." : "Ready, waiting for a designer or cluster.") + $" {server.Workers} threads.") : null;
    Console.WriteLine($"Stand-in solver listening on {address}:{server.Port}. Press Ctrl+C to quit.");
    using var quit = new ManualResetEventSlim();
    Console.CancelKeyPress += (_, e) => { e.Cancel = true; quit.Set(); };
    using var stop = PosixSignalRegistration.Create(PosixSignal.SIGTERM, c => { c.Cancel = true; quit.Set(); }); // from Docker
    quit.Wait();
    return 0;
}
catch (SocketException e)
{
    Console.Error.WriteLine($"Cannot listen on {address}, port {port}{(statusPort is null ? "" : $" or {statusPort}")}: {e.Message}");
    return 1;
}
