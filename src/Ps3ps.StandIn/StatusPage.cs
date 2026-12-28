using System.Net;
using System.Net.Sockets;
using System.Text;

namespace Ps3ps.StandIn;

/// <summary>A small web page that says how the solver is doing, for servers without a screen.</summary>
public sealed class StatusPage : IDisposable
{
    private readonly TcpListener listener;
    private readonly Func<string> describe;
    private readonly int solverPort;
    private volatile bool stopping;

    public int Port => ((IPEndPoint)listener.LocalEndpoint).Port;

    /// <param name="describe">What the solver is doing now, as plain text.</param>
    public StatusPage(IPAddress address, int port, int solverPort, Func<string> describe)
    {
        (this.solverPort, this.describe) = (solverPort, describe);
        listener = new TcpListener(address, port);
        listener.Start();
        new Thread(Serve) { IsBackground = true, Name = "Status page" }.Start();
    }

    private void Serve()
    {
        while (!stopping)
        {
            try
            {
                using var client = listener.AcceptTcpClient();
                client.ReceiveTimeout = client.SendTimeout = 2000;
                using var stream = client.GetStream();
                // Every request gets the same answer, so its end is all that matters. Read it whole:
                // closing with unread data would discard the answer.
                var (request, buffer) = (new StringBuilder(), new byte[1024]);
                while (request.Length < 65536 && !request.ToString().Contains("\r\n\r\n"))
                {
                    var got = stream.Read(buffer);
                    if (got == 0) break;
                    request.Append(Encoding.ASCII.GetString(buffer, 0, got));
                }
                var page = Encoding.UTF8.GetBytes(Page());
                stream.Write(Encoding.ASCII.GetBytes("HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n" +
                    $"Content-Length: {page.Length}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n"));
                stream.Write(page);
            }
            catch (Exception e) when (e is IOException or SocketException or ObjectDisposedException or InvalidOperationException) { }
        }
    }

    private string Page() => $$"""
        <!DOCTYPE html>
        <html lang="en">
        <head>
        <meta charset="utf-8">
        <meta name="viewport" content="width=device-width, initial-scale=1">
        <meta http-equiv="refresh" content="5">
        <title>PS3PS solver</title>
        <style>
          body { background: #0b0e14; color: #e8eef7; font: 17px/1.6 system-ui, sans-serif; max-width: 34em; margin: 12vh auto; padding: 0 1.2em }
          code { background: #1c2432; border-radius: 6px; padding: .15em .5em }
          .state { color: #5cf29a }
        </style>
        </head>
        <body>
        <h1>PS3PS solver</h1>
        <p class="state">{{WebUtility.HtmlEncode(describe())}}</p>
        <p>To share the work with this machine, choose <b>Cluster</b> as the solver in the PS3PS designer and enter
        <code id="address">this machine's address:{{solverPort}}</code>. Separate several addresses with commas.</p>
        <p>Anyone on your network can use this solver, so do not open its port to the internet.</p>
        <script>document.getElementById("address").textContent = location.hostname + "{{(solverPort == Protocol.Wire.DefaultPort ? "" : $":{solverPort}")}}"</script>
        </body>
        </html>
        """;

    public void Dispose()
    {
        stopping = true;
        listener.Stop();
    }
}
