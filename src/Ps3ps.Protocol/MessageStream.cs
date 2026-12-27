namespace Ps3ps.Protocol;

/// <summary>
/// Sends and receives whole messages. Sending is thread-safe; reading is for one thread.
/// Never reads past the current message, so polling the socket between messages is reliable.
/// </summary>
public sealed class MessageStream(Stream stream)
{
    private readonly Lock sendLock = new();
    private byte[] sendBuffer = new byte[4096];
    private byte[] receiveBuffer = new byte[4096];

    /// <summary>The longest payload to accept.</summary>
    public int MaxPayload { get; set; } = Wire.MaxPayload;

    public void Send(MessageType type, uint runId = 0, ReadOnlySpan<byte> payload = default)
    {
        lock (sendLock)
        {
            var size = Wire.HeaderSize + payload.Length;
            if (sendBuffer.Length < size) sendBuffer = new byte[size];
            Wire.WriteHeader(sendBuffer, new(type, runId, payload.Length));
            payload.CopyTo(sendBuffer.AsSpan(Wire.HeaderSize));
            stream.Write(sendBuffer, 0, size);
        }
    }

    /// <summary>Blocks for the next message. The payload is valid until the next call.</summary>
    public MessageHeader Receive(out ReadOnlySpan<byte> payload)
    {
        stream.ReadExactly(receiveBuffer, 0, Wire.HeaderSize);
        var header = Wire.ReadHeader(receiveBuffer, MaxPayload);
        if (receiveBuffer.Length < header.Length) receiveBuffer = new byte[header.Length];
        stream.ReadExactly(receiveBuffer, 0, header.Length);
        payload = receiveBuffer.AsSpan(0, header.Length);
        return header;
    }
}
