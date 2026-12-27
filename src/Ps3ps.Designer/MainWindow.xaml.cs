using System.ComponentModel;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Threading;
using Microsoft.Win32;
using Ps3ps.Protocol;
using Ps3ps.StandIn;
using Frame = Ps3ps.Protocol.Frame;

namespace Ps3ps.Designer;

public partial class MainWindow : Window
{
    private enum State { Design, Starting, Running, Paused }

    private enum Solver { StandIn, Ps3, Cluster } // in the order of SolverBox

    /// <summary>Where the addresses for each kind of solver are remembered.</summary>
    private static string HostFile(Solver solver) => Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "PS3PS",
        solver == Solver.Cluster ? "cluster-addresses.txt" : "ps3-address.txt");

    private sealed class Tab(SceneKind kind, string name)
    {
        public readonly string Name = name;
        public readonly SceneDocument Document = new();
        public readonly Options Options = new(kind);
        public string? FilePath;
        public View? View; // null until it has been on screen
        public Tool Tool = kind switch { SceneKind.Gravity => Tool.Disk, SceneKind.Rigid => Tool.Box, _ => Tool.Fill };
        public RadioButton Button = null!;
    }

    private static readonly SceneKind[] Everywhere = [SceneKind.Gravity, SceneKind.Rigid, SceneKind.Liquid];
    private static readonly SceneKind[] WithBodies = [SceneKind.Rigid, SceneKind.Liquid];

    private static readonly (Tool Tool, Key Key, SceneKind[] Kinds, string Help)[] Tools =
    [
        (Tool.Select, Key.V, Everywhere, "Click or drag a box to select; drag to move; Delete removes"),
        (Tool.Particle, Key.P, [SceneKind.Gravity], "Click to place; drag to give it a velocity"),
        (Tool.Brush, Key.B, [SceneKind.Gravity], "Drag to spray particles"),
        (Tool.Disk, Key.D, [SceneKind.Gravity], "Drag out a disk of orbiting particles"),
        (Tool.Fill, Key.F, [SceneKind.Liquid], "Drag out a block of liquid"),
        (Tool.Box, Key.R, WithBodies, "Drag out a box"),
        (Tool.Circle, Key.C, WithBodies, "Drag from the centre of a circle to its edge"),
        (Tool.Wall, Key.W, WithBodies, "Drag a line to make a fixed wall or ramp"),
        (Tool.Rope, Key.O, [SceneKind.Liquid], "Drag a line to make a rope. An end inside something is tied to it"),
        (Tool.Pyramid, Key.T, WithBodies, "Drag along the base of a pyramid of blocks"),
        (Tool.Launch, Key.L, WithBodies, "Drag from a body to give it a starting speed; click it to stop it"),
        (Tool.Erase, Key.E, Everywhere, "Drag to remove what you touch"),
    ];

    private readonly Tab[] tabs =
        [new(SceneKind.Gravity, "Gravity"), new(SceneKind.Rigid, "Rigid bodies"), new(SceneKind.Liquid, "Liquid and soft")];
    private readonly Dictionary<Tool, RadioButton> toolButtons = [];
    private Tab tab;
    private SceneDocument document => tab.Document;
    private Options options => tab.Options;
    private State state = State.Design;

    private StandInServer? standIn, cluster;
    private string? clusterNodes; // the addresses that `cluster` was made for
    private Solver solverKind;    // what HostBox is showing the address of
    private SolverClient? client;
    private string? clientTarget; // what `client` is connected to
    private Frame frame = new();
    private int runParticles, runStepsPerFrame;
    private float shownTime; // simulated time of the frame on screen

    private readonly DispatcherTimer statsTimer = new() { Interval = TimeSpan.FromMilliseconds(500) };
    private readonly System.Diagnostics.Stopwatch statsClock = new();
    private readonly Dictionary<string, TextBlock> timingValues = [], timingLabels = [];
    private readonly List<(FrameworkElement Row, ProgressBar Bar, TextBlock Value)> workerBars = [];

    public MainWindow()
    {
        tab = tabs[0];
        InitializeComponent();
        Canvas.Message += text => StatusText.Text = text;
        Canvas.Poked += pointer =>
        {
            if (client is not { } target || state is not (State.Running or State.Paused)) return;
            try { target.SendPointer(pointer); }
            catch (Exception e) when (e is IOException or ObjectDisposedException) { EndRun(target, e.Message, lost: true); }
        };
        BuildTimingRows();
        BuildButtons();
        foreach (var t in tabs)
        {
            var (particles, bodies) = SceneDocument.Sample(t.Options);
            t.Document.Reset(particles, bodies);
            t.Document.Changed += UpdateDocumentStatus;
            t.Options.SettingsEdited += () => { t.Document.Dirty = true; UpdateTitle(); };
        }
        statsTimer.Tick += (_, _) => UpdateTimings();
        CompositionTarget.Rendering += (_, _) => ShowNewestFrame();

        SetState(State.Design);
        Loaded += async (_, _) =>
        {
            ShowTab(tabs[0]);
            Canvas.Focus();
            if (Environment.GetCommandLineArgs() is [_, var path, ..]) await OpenScene(path);
        };
    }

    // ---- Tabs ----

    private void BuildButtons()
    {
        foreach (var t in tabs)
        {
            t.Button = new RadioButton { Content = t.Name, Style = (Style)Resources["Tab"], IsChecked = t == tab };
            t.Button.Checked += async (_, _) => await SwitchTo(t);
            TabBar.Children.Add(t.Button);
        }
        foreach (var (tool, key, _, help) in Tools)
        {
            var button = new RadioButton { Content = tool.ToString(), Style = (Style)Resources["Tool"], ToolTip = $"{help} ({key})" };
            button.Checked += (_, _) => ChooseTool(tool);
            ToolBar.Children.Add(button);
            toolButtons[tool] = button;
        }
    }

    private async Task SwitchTo(Tab next)
    {
        if (next == tab) return;
        if (state is State.Running or State.Paused) await ToggleRun();
        ShowTab(next);
    }

    private void ShowTab(Tab next)
    {
        if (next != tab) tab.View = Canvas.View;
        tab = next;
        tab.Button.IsChecked = true;
        SidePanel.DataContext = options;
        Canvas.Attach(document, options);
        if (tab.View is { } view) Canvas.View = view;
        else Canvas.ZoomToFit();
        tab.View = Canvas.View;

        foreach (var (tool, _, kinds, _) in Tools)
            toolButtons[tool].Visibility = kinds.Contains(options.Kind) ? Visibility.Visible : Visibility.Collapsed;
        toolButtons[tab.Tool].IsChecked = true;
        ChooseTool(tab.Tool);

        void Show(UIElement field, params SceneKind[] kinds) =>
            field.Visibility = kinds.Contains(options.Kind) ? Visibility.Visible : Visibility.Collapsed;
        Show(GravityField, SceneKind.Gravity);
        Show(SofteningField, SceneKind.Gravity);
        Show(WorldGravityField, WithBodies);
        Show(SubstepsField, WithBodies);
        Show(SpacingField, SceneKind.Liquid);
        Show(ViscosityField, SceneKind.Liquid);
        NameTimings();
        foreach (var value in timingValues.Values) value.Text = "–";
        foreach (var (row, bar, value) in workerBars) (row.Opacity, bar.Value, value.Text) = (0.4, 0, "");
        UpdateDocumentStatus();
    }

    private void NameTimings()
    {
        var (first, second) = options.Kind switch
        {
            // What a cluster's machines do at the same time can only be told apart from passing it around.
            not SceneKind.Gravity when solverKind == Solver.Cluster => ("Exchange", "Solving"),
            SceneKind.Gravity => ("Forces", "Integration"),
            SceneKind.Rigid => ("Collision", "Solving"),
            _ => ("Neighbours", "Solving"),
        };
        timingLabels["  Forces"].Text = "  " + first;
        timingLabels["  Integration"].Text = "  " + second;
    }

    // ---- Running ----

    private async Task StartRun(uint frames)
    {
        if (state != State.Design) return;
        if (HasInvalidInput())
        {
            StatusText.Text = "Fix the values outlined in red first.";
            return;
        }

        var design = CurrentDesign();
        var gravity = design.Kind == SceneKind.Gravity;
        SetState(State.Starting);
        try
        {
            var solver = await Connect();
            var check = gravity ? design.ToScene().Validate(solver.Info.GravityParticles) : design.ToWorld().Validate(solver.Info);
            if (check is { } problem)
            {
                SetState(State.Design);
                StatusText.Text = problem.Contains("at most") && solverKind != Solver.Ps3 && !Limits.Off ? $"{problem} Tick No limits to run it anyway." : problem;
                return;
            }
            runParticles = design.Particles.Length;
            runStepsPerFrame = options.StepsPerFrame;
            shownTime = 0;
            await (gravity ? solver.LoadAsync(design.ToScene()) : solver.LoadAsync(design.ToWorld()));
            await solver.RunAsync(frames);
            if (state != State.Starting) return; // the connection broke meanwhile
            StatusText.Text = (solverKind == Solver.Cluster
                ? $"Running on {clientTarget}" : $"Running on {solver.Info.Name} ({solver.Info.Workers} workers)") +
                (gravity ? "" : options.Kind == SceneKind.Rigid ? ". Grab things with the mouse." : ". Stir it, or grab things, with the mouse.");
            SetState(frames == 0 ? State.Running : State.Paused);
        }
        catch (Exception e) when (e is IOException or SocketException or TimeoutException or ProtocolException or ObjectDisposedException or FormatException or OutOfMemoryException)
        {
            DropClient();
            SetState(State.Design);
            StatusText.Text = $"Could not start: {e.Message}";
        }
    }

    /// <summary>Reuses the open connection if it goes to the chosen solver.</summary>
    private async Task<SolverClient> Connect()
    {
        string host;
        int port;
        var target = "";
        if (solverKind == Solver.Cluster)
        {
            var nodes = HostBox.Text.Split([',', ' ', ';'], StringSplitOptions.RemoveEmptyEntries);
            if (nodes.Length == 0) throw new FormatException("enter the address of a PS3 or other solver, or several with commas between.");
            foreach (var node in nodes) NodeClient.ParseAddress(node);
            RememberHost();
            var wanted = string.Join(", ", nodes);
            if (cluster is null || clusterNodes != wanted)
            {
                DropClient(); // it may be connected to one of the nodes, or to the old cluster
                cluster?.Dispose();
                (cluster, clusterNodes) = (new StandInServer(IPAddress.Loopback, 0, nodes: nodes, unlimited: Limits.Off), wanted);
            }
            (host, port) = ("127.0.0.1", cluster.Port);
            target = $"this PC and {wanted}";
        }
        else if (solverKind == Solver.StandIn)
        {
            // Port 0: any free one, so this never clashes with a separately started stand-in.
            standIn ??= new StandInServer(IPAddress.Loopback, 0, unlimited: Limits.Off);
            (host, port) = ("127.0.0.1", standIn.Port);
        }
        else
        {
            if (HostBox.Text.Trim().Length == 0) throw new FormatException("enter the PS3's IP address.");
            (host, port) = NodeClient.ParseAddress(HostBox.Text);
            RememberHost();
        }

        if (target.Length == 0) target = $"{host}:{port}";
        if (client is not null && clientTarget == target) return client;

        DropClient();
        StatusText.Text = $"Connecting to {target}…";
        var connected = await SolverClient.ConnectAsync(host, port, TimeSpan.FromSeconds(5));
        connected.ErrorReceived += text => Dispatcher.BeginInvoke(() => EndRun(connected, text, lost: false));
        connected.Disconnected += text => Dispatcher.BeginInvoke(() => EndRun(connected, text, lost: true));
        connected.Start();
        (client, clientTarget) = (connected, target);
        return connected;
    }

    private void RememberHost()
    {
        try
        {
            Directory.CreateDirectory(Path.GetDirectoryName(HostFile(solverKind))!);
            File.WriteAllText(HostFile(solverKind), HostBox.Text.Trim());
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException) { } // only a convenience
    }

    private void DropClient()
    {
        client?.Dispose();
        (client, clientTarget) = (null, null);
    }

    private void EndRun(SolverClient from, string text, bool lost)
    {
        if (from != client) return; // about a connection we already gave up
        if (lost) DropClient();
        var wasRunning = state != State.Design;
        SetState(State.Design);
        if (wasRunning) StatusText.Text = lost ? $"Connection lost: {text}" : $"Solver error: {text}";
    }

    private async Task Send(Func<SolverClient, Task> command)
    {
        if (client is not { } target) return;
        try { await command(target); }
        catch (Exception e) when (e is IOException or ObjectDisposedException) { EndRun(target, e.Message, lost: true); }
    }

    private async Task ToggleRun()
    {
        if (state == State.Design) await StartRun(0);
        else if (state is State.Running or State.Paused)
        {
            SetState(State.Design);
            UpdateDocumentStatus();
            await Send(c => c.PauseAsync());
        }
    }

    private async Task TogglePause()
    {
        if (state == State.Running)
        {
            SetState(State.Paused);
            await Send(c => c.PauseAsync());
        }
        else if (state == State.Paused)
        {
            SetState(State.Running);
            await Send(c => c.RunAsync());
        }
    }

    private async Task StepOnce()
    {
        if (state == State.Design) await StartRun(1);
        else if (state == State.Paused) await Send(c => c.RunAsync(1));
    }

    private void SetState(State next)
    {
        state = next;
        var design = next == State.Design;
        RunButton.Content = next is State.Running or State.Paused ? "Stop" : "Run";
        RunButton.IsEnabled = next != State.Starting;
        PauseButton.Content = next == State.Paused ? "Resume" : "Pause";
        PauseButton.IsEnabled = next is State.Running or State.Paused;
        StepButton.IsEnabled = next is State.Design or State.Paused;
        EditPanel.IsEnabled = ToolBar.IsEnabled = SolverBox.IsEnabled = HostBox.IsEnabled = NoLimitsBox.IsEnabled = design;
        TabBar.IsEnabled = next != State.Starting;

        if (design) Canvas.ShowDesign();
        // While paused, keep the last timings of the run on screen.
        if (next == State.Running)
        {
            client?.TakeTimings();
            statsClock.Restart();
            statsTimer.Start();
        }
        else
        {
            statsTimer.Stop();
        }
    }

    private void ShowNewestFrame()
    {
        if (state is not (State.Running or State.Paused) || client is null || !client.TryTakeFrame(ref frame)) return;
        Canvas.ShowPlayback(frame.Positions, frame.Count, frame.Stride, frame.Time - shownTime);
        shownTime = frame.Time;
        timingValues["Simulated time"].Text = $"{frame.Time:0.00} s";
        if (state != State.Paused) return;

        // Single steps are too rare to average: show the frame itself.
        var one = client.TakeTimings();
        if (one.Frames > 0) ShowTimings(one, seconds: null);
    }

    // ---- Timings ----

    private void BuildTimingRows()
    {
        string[] names =
        [
            "Simulated time", "Frames received", "Steps", "Compute per frame", "  Forces", "  Integration",
            "Send per frame", "Interactions", "Network",
        ];
        foreach (var name in names)
        {
            var row = TimingGrid.RowDefinitions.Count;
            TimingGrid.RowDefinitions.Add(new() { Height = GridLength.Auto });
            var label = new TextBlock { Text = name, Style = (Style)Resources["Label"] };
            var value = new TextBlock { Text = "–", Style = (Style)Resources["Value"] };
            SetName(value, name.Trim());
            Grid.SetRow(label, row);
            Grid.SetRow(value, row);
            Grid.SetColumn(value, 1);
            TimingGrid.Children.Add(label);
            TimingGrid.Children.Add(value);
            timingValues[name] = value;
            timingLabels[name] = label;
        }

        for (var i = 0; i < Wire.MaxWorkers; i++)
        {
            var label = new TextBlock { Text = $"{i + 1}", Width = 18, Style = (Style)Resources["Label"] };
            var value = new TextBlock { Width = 44, TextAlignment = TextAlignment.Right, Style = (Style)Resources["Value"] };
            var bar = new ProgressBar { Maximum = 1, VerticalAlignment = VerticalAlignment.Center };
            SetName(bar, $"Worker {i + 1} load");
            DockPanel.SetDock(label, Dock.Left);
            DockPanel.SetDock(value, Dock.Right);
            var row = new DockPanel { Children = { label, value, bar }, Opacity = 0.4 };
            WorkerBars.Children.Add(row);
            workerBars.Add((row, bar, value));
        }

        static void SetName(DependencyObject element, string name) =>
            System.Windows.Automation.AutomationProperties.SetName(element, name);
    }

    private void UpdateTimings()
    {
        if (client is null) return;
        var totals = client.TakeTimings();
        var seconds = statsClock.Elapsed.TotalSeconds;
        statsClock.Restart();
        if (totals.Frames > 0) ShowTimings(totals, seconds);
        else timingValues["Frames received"].Text = "waiting…"; // a frame can take longer than one tick
    }

    /// <param name="seconds">How long the frames took to arrive, or null if that means nothing.</param>
    private void ShowTimings(TimingTotals t, double? seconds)
    {
        string PerFrame(long us) => $"{us / 1000.0 / t.Frames:0.000} ms";
        string Rate(double amount, string format, string unit) =>
            seconds is { } s ? (amount / s).ToString(format) + unit : "–";

        var steps = (double)t.Frames * runStepsPerFrame;
        timingValues["Frames received"].Text = Rate(t.Frames, "0.0", " /s");
        timingValues["Steps"].Text = Rate(steps, "0", " /s");
        timingValues["Compute per frame"].Text = PerFrame(t.ComputeUs);
        timingValues["  Forces"].Text = PerFrame(t.ForceUs);
        timingValues["  Integration"].Text = PerFrame(t.IntegrateUs);
        timingValues["Send per frame"].Text = PerFrame(t.SendUs);
        timingValues["Network"].Text = Rate(t.Bytes / 1e6, "0.00", " MB/s");
        // Per second of force calculation, not of wall time, so pacing does not hide the speed.
        timingValues["Interactions"].Text = t.ForceUs == 0 || options.Kind != SceneKind.Gravity ? "–"
            : $"{steps * runParticles * runParticles / t.ForceUs / 1000:0.00} G/s";

        for (var i = 0; i < workerBars.Count; i++)
        {
            var (row, bar, value) = workerBars[i];
            var load = t.ComputeUs == 0 ? 0 : Math.Min(1, (double)t.WorkerUs[i] / t.ComputeUs);
            row.Opacity = i < frame.Workers ? 1 : 0.4;
            bar.Value = load;
            value.Text = i < frame.Workers ? $"{load:P0}" : "";
        }
    }

    // ---- Tools and keys ----

    private void ChooseTool(Tool tool)
    {
        tab.Tool = tool;
        Canvas.Tool = tool;

        void Show(UIElement field, params Tool[] tools) =>
            field.Visibility = tools.Contains(tool) ? Visibility.Visible : Visibility.Collapsed;
        ToolHeading.Text = $"{tool} tool";
        ToolPanel.Visibility = tool is Tool.Select or Tool.Fill or Tool.Launch ? Visibility.Collapsed : Visibility.Visible;
        Show(MassField, Tool.Particle, Tool.Brush, Tool.Disk);
        Show(RadiusField, Tool.Brush, Tool.Erase);
        Show(BrushCountField, Tool.Brush);
        Show(DiskCountField, Tool.Disk);
        Show(CentreMassField, Tool.Disk);
        Show(BlockSizeField, Tool.Pyramid);
        Show(ThicknessField, Tool.Wall);
        // Nothing in the gravity tab uses these tools.
        Tool[] shapes = [Tool.Box, Tool.Circle, Tool.Pyramid];
        var rigid = options.Kind == SceneKind.Rigid;
        Show(MaterialField, rigid ? [] : shapes);
        Show(SoftnessField, rigid ? [] : shapes);
        Show(DensityField, [.. shapes, Tool.Rope]);
        Show(FrictionField, [.. shapes, Tool.Rope, Tool.Wall]);
        Show(BounceField, rigid ? [.. shapes, Tool.Wall] : []);
        Show(FixedField, rigid ? shapes : []);
    }

    protected override void OnPreviewKeyDown(KeyEventArgs e)
    {
        base.OnPreviewKeyDown(e);
        var typing = Keyboard.FocusedElement is TextBox;
        var control = Keyboard.Modifiers == ModifierKeys.Control;
        var design = state == State.Design;

        Action? action = (e.Key == Key.System ? e.SystemKey : e.Key) switch
        {
            Key.F5 => async () => await ToggleRun(),
            Key.F10 => async () => await StepOnce(),
            Key.N when control => () => New_Click(this, e),
            Key.O when control => () => Open_Click(this, e),
            Key.S when control => () => Save_Click(this, e),
            _ when typing => null,
            Key.Space => async () => await TogglePause(),
            Key.Home => Canvas.ZoomToFit,
            Key.Escape => Canvas.CancelDrag,
            _ when !design => null,
            Key.Z when control => () => { Canvas.CancelDrag(); document.Undo(); },
            Key.Y when control => () => { Canvas.CancelDrag(); document.Redo(); },
            Key.A when control => () => { toolButtons[Tool.Select].IsChecked = true; document.SelectAll(options.Kind); },
            Key.Delete => () => { Canvas.CancelDrag(); document.DeleteSelected(options.Kind); },
            _ when Keyboard.Modifiers != ModifierKeys.None => null,
            var key => Array.Find(Tools, t => t.Key == key && t.Kinds.Contains(options.Kind)) is { Kinds: not null } found
                ? () => toolButtons[found.Tool].IsChecked = true
                : null,
        };
        if (action is null) return;
        e.Handled = true;
        if (!e.IsRepeat || e.Key is Key.F10 or Key.Z or Key.Y || e.SystemKey == Key.F10) action();
    }

    private async void Run_Click(object sender, RoutedEventArgs e) => await ToggleRun();
    private async void Pause_Click(object sender, RoutedEventArgs e) => await TogglePause();
    private async void Step_Click(object sender, RoutedEventArgs e) => await StepOnce();

    private void SolverBox_SelectionChanged(object sender, SelectionChangedEventArgs e)
    {
        if (HostBox is null) return; // the window is still loading
        solverKind = (Solver)SolverBox.SelectedIndex;
        HostBox.Visibility = solverKind == Solver.StandIn ? Visibility.Collapsed : Visibility.Visible;
        HostBox.Width = solverKind == Solver.Cluster ? 230 : 150;
        HostBox.ToolTip = solverKind == Solver.Cluster
            ? "The other solvers' IP addresses, each optionally with :port, with commas between"
            : "The PS3's IP address, optionally with :port";
        LoadHeading.Text = solverKind == Solver.Cluster ? "Load of each machine (1 = this PC)" : "Worker load";
        NameTimings();
        // The PS3 is the most likely first node.
        HostBox.Text = ReadHost(solverKind) ?? ReadHost(Solver.Ps3) ?? "";

        static string? ReadHost(Solver solver)
        {
            try { return File.ReadAllText(HostFile(solver)).Trim(); }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException) { return null; }
        }
    }

    private void NoLimitsBox_Changed(object sender, RoutedEventArgs e)
    {
        Limits.Off = NoLimitsBox.IsChecked == true;
        // Both are made anew for the next run, with or without limits.
        DropClient();
        standIn?.Dispose();
        cluster?.Dispose();
        (standIn, cluster) = (null, null);
        StatusText.Text = Limits.Off
            ? "No limits: scenes can grow as far as this PC's memory goes. Save before you push it."
            : $"Scenes can hold {Wire.ParticleLimit} particles and {Wire.BodyLimit} bodies again.";
    }

    private bool HasInvalidInput()
    {
        static bool Invalid(DependencyObject parent)
        {
            for (var i = 0; i < VisualTreeHelper.GetChildrenCount(parent); i++)
            {
                var child = VisualTreeHelper.GetChild(parent, i);
                if (child is UIElement { IsVisible: true } && (Validation.GetHasError(child) || Invalid(child))) return true;
            }
            return false;
        }
        return Invalid(EditPanel);
    }

    // ---- Files ----

    private const string FileFilter = "PS3PS scene (*.ps3ps)|*.ps3ps|All files (*.*)|*.*";

    private void UpdateDocumentStatus()
    {
        var contents = options.Kind switch
        {
            SceneKind.Gravity => $"{document.Particles.Count} particles",
            SceneKind.Rigid => $"{document.Bodies.Count} bodies",
            _ => $"{document.Particles.Count} particles, {document.Bodies.Count} bodies",
        };
        StatusText.Text = document.Selected.Count == 0 ? contents : $"{contents}, {document.Selected.Count} selected";
        UpdateTitle();
    }

    private void UpdateTitle() =>
        Title = $"{(document.Dirty ? "*" : "")}{(tab.FilePath is null ? "Untitled" : Path.GetFileNameWithoutExtension(tab.FilePath))} - {tab.Name} - PS3PS";

    private Design CurrentDesign() =>
        new(options.Kind, options.Settings, options.World, [.. document.Particles], [.. document.Bodies]);

    /// <summary>True if it is fine to throw the current design away.</summary>
    private bool ConfirmDiscard()
    {
        if (!document.Dirty) return true;
        return MessageBox.Show(this, $"Save changes to the {tab.Name.ToLowerInvariant()} scene?", "PS3PS", MessageBoxButton.YesNoCancel, MessageBoxImage.Question) switch
        {
            MessageBoxResult.Yes => Save(),
            MessageBoxResult.No => true,
            _ => false,
        };
    }

    private async void New_Click(object sender, RoutedEventArgs e)
    {
        if (state == State.Starting || !ConfirmDiscard()) return;
        if (state != State.Design) await ToggleRun();
        Canvas.CancelDrag();
        tab.FilePath = null;
        options.Settings = new();
        options.World = new();
        document.Reset([], []);
        Canvas.ZoomToFit();
    }

    private async void Open_Click(object sender, RoutedEventArgs e)
    {
        if (state == State.Starting) return;
        var dialog = new OpenFileDialog { Filter = FileFilter };
        if (dialog.ShowDialog(this) == true) await OpenScene(dialog.FileName);
    }

    private async Task OpenScene(string path)
    {
        try
        {
            var design = SceneDocument.Load(path);
            if (state != State.Design) await ToggleRun();
            ShowTab(tabs.First(t => t.Options.Kind == design.Kind));
            if (!ConfirmDiscard()) return;
            tab.FilePath = path;
            options.Settings = design.Settings;
            options.World = design.World;
            document.Reset(design.Particles, design.Bodies);
            Canvas.ZoomToFit();
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or InvalidDataException)
        {
            MessageBox.Show(this, ex.Message, "Could not open the scene", MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void Save_Click(object sender, RoutedEventArgs e) => Save();

    private bool Save()
    {
        var path = tab.FilePath;
        if (path is null)
        {
            var dialog = new SaveFileDialog { Filter = FileFilter, DefaultExt = ".ps3ps", FileName = "Untitled" };
            if (dialog.ShowDialog(this) != true) return false;
            path = dialog.FileName;
        }
        try
        {
            SceneDocument.Save(path, CurrentDesign());
            tab.FilePath = path;
            document.Dirty = false;
            UpdateTitle();
            return true;
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            MessageBox.Show(this, e.Message, "Could not save the scene", MessageBoxButton.OK, MessageBoxImage.Error);
            return false;
        }
    }

    protected override void OnClosing(CancelEventArgs e)
    {
        base.OnClosing(e);
        // Each tab with unsaved changes comes to the front to ask about it.
        foreach (var t in tabs.Where(t => t.Document.Dirty))
        {
            if (state == State.Starting) SetState(State.Design);
            else if (state != State.Design) _ = ToggleRun(); // stops playback at once, and tells the solver
            ShowTab(t);
            if (ConfirmDiscard()) continue;
            e.Cancel = true;
            return;
        }
    }

    protected override void OnClosed(EventArgs e)
    {
        base.OnClosed(e);
        DropClient();
        standIn?.Dispose();
        cluster?.Dispose();
    }
}
