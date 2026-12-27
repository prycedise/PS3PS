using System.Net.Sockets;
using System.Text;

namespace Ps3ps.Protocol;

/// <summary>
/// A cluster's end of a connection to one of its nodes. A node only computes accelerations; the
/// cluster does the rest. Everything here blocks, and belongs to one thread at a time.
/// </summary>
public sealed class NodeClient : IDisposable
{
    private readonly TcpClient tcp;
    private readonly MessageStream messages;
    private byte[] buffer = [];
    private uint sequence;

    public string Address { get; }
    public SolverInfo Info { get; }

    /// <summary>False once the node has been given up.</summary>
    public bool Connected { get; private set; } = true;

    private NodeClient(string address, TcpClient tcp, MessageStream messages, SolverInfo info) =>
        (Address, this.tcp, this.messages, Info) = (address, tcp, messages, info);

    /// <param name="address">Host or host:port.</param>
    public static async Task<NodeClient> ConnectAsync(string address, TimeSpan timeout)
    {
        var (host, port) = ParseAddress(address);
        var (tcp, messages, info) = await SolverClient.OpenAsync(host, port, timeout).ConfigureAwait(false);
        if (!info.IsNode)
        {
            tcp.Dispose();
            throw new ProtocolException($"{info.Name} cannot be part of a cluster yet.");
        }
        tcp.SendTimeout = tcp.ReceiveTimeout = 5000;
        return new(address, tcp, messages, info);
    }

    public static (string Host, int Port) ParseAddress(string text)
    {
        var parts = text.Trim().Split(':');
        if (parts[0].Length > 0)
        {
            if (parts.Length == 1) return (parts[0], Wire.DefaultPort);
            if (parts.Length == 2 && ushort.TryParse(parts[1], out var port) && port > 0) return (parts[0], port);
        }
        throw new FormatException("an address should look like 192.168.1.20 or 192.168.1.20:38300.");
    }

    /// <param name="mass">Padded with zeros to a multiple of <see cref="Wire.NodeChunk"/>.</param>
    public void Load(float gravity, float softening, ReadOnlySpan<float> mass)
    {
        var size = Wire.EncodeNodeLoad(gravity, softening, mass, ref buffer);
        messages.Send(MessageType.NodeLoad, 0, buffer.AsSpan(0, size));
    }

    /// <summary>
    /// Has the node work out the accelerations of particles from..to, which must be multiples of
    /// <see cref="Wire.NodeChunk"/>. Returns how long it computed, in microseconds.
    /// </summary>
    public uint Accelerate(int from, int to, ReadOnlySpan<float> x, ReadOnlySpan<float> y, Span<float> ax, Span<float> ay)
    {
        var size = Wire.EncodeAccelerate(from, to, ++sequence, x, y, ref buffer);
        messages.Send(MessageType.Accelerate, 0, buffer.AsSpan(0, size));
        var header = messages.Receive(out var payload);
        if (header.Type == MessageType.Error) throw new ProtocolException(Encoding.UTF8.GetString(payload));
        if (header.Type != MessageType.Accelerations) throw new ProtocolException($"Unexpected {header.Type} message.");
        return Wire.DecodeAccelerations(payload, from, to, sequence, ax, ay);
    }

    public void Dispose()
    {
        Connected = false;
        tcp.Dispose();
    }
}
