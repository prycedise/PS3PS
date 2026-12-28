using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using Ps3ps.Protocol;

namespace Ps3ps.Designer;

public enum Tool { Select, Particle, Brush, Disk, Box, Circle, Wall, Rope, Pyramid, Launch, Fill, Erase }

/// <summary>Which world point is in the middle, and how many device-independent pixels a unit takes.</summary>
public readonly record struct View(double X, double Y, double Zoom);

/// <summary>Draws the scene (or live playback of it) and turns mouse input into edits.</summary>
public sealed class SceneCanvas : FrameworkElement
{
    private static readonly Brush Background = Frozen(new SolidColorBrush(Color.FromRgb(0x0B, 0x0E, 0x14)));
    private static readonly Pen GridPen = FrozenPen(Color.FromRgb(0x18, 0x1E, 0x29), 1);
    private static readonly Pen AxisPen = FrozenPen(Color.FromRgb(0x2B, 0x35, 0x46), 1);
    private static readonly Pen ToolPen = FrozenPen(Color.FromRgb(0xE8, 0xEE, 0xF7), 1.5);
    private static readonly Pen LaunchPen = FrozenPen(Color.FromRgb(0xFF, 0xE0, 0x8A), 2);
    private static readonly Brush MarqueeFill = Frozen(new SolidColorBrush(Color.FromArgb(0x30, 0x6C, 0xB4, 0xFF)));

    // Particle colours as light to add up, so dense regions glow. Light, heavy, selected.
    private static readonly (int R, int G, int B) LightColour = (0x5A, 0x9C, 0xE8);
    private static readonly (int R, int G, int B) HeavyColour = (0xFF, 0xC4, 0x66);
    private static readonly (int R, int G, int B) SelectedColour = (0x5C, 0xF2, 0x9A);

    // Bodies: fixed ones, selected ones, then a few colours to tell neighbours apart.
    private static readonly Brush[] BodyFills =
    [
        .. new[] { 0x3A4557, 0x5CF29A, 0x5A9CE8, 0xE88A5A, 0xB48CF0, 0xE8C95A, 0x5AC8C0, 0xE86A8A }.Select(c =>
            Frozen(new SolidColorBrush(Color.FromRgb((byte)(c >> 16), (byte)(c >> 8), (byte)c)))),
    ];
    private static readonly Pen BodyPen = FrozenPen(Color.FromRgb(0x0B, 0x0E, 0x14), 1);

    private SceneDocument document = new();
    private Options options = new();
    private Tool tool = Tool.Select;

    private double centreX, centreY, zoom = 1.5;

    private float[]? playback;
    private int playbackCount, playbackStride = 2;
    private readonly Dictionary<int, (int First, int Count, int Edge, bool IsLine)> moving = []; // bodies among liquid, in the playback
    private float[] earlier = [];       // the frame before, for the speed of the liquid
    private float[] speeds = [];

    private WriteableBitmap? bitmap;
    private int[] pixels = [];
    private Dot[] dots = [];
    private Shape[] shapes = [];

    /// <summary>From this many on, bodies are drawn into the bitmap.</summary>
    internal const int ManyBodies = 1000;
    private bool bodiesArePainted;
    private double dpiScale = 1;
    private bool pixelsStale = true;

    private enum Drag { None, Pan, Place, Brush, Erase, Shape, Move, Marquee, Launch, Poke }
    private Drag drag;
    private Point dragStart, mouse;
    private bool mouseInside;
    private int launched; // the body that Drag.Launch started on
    private bool edited; // whether this drag has made its undo step yet

    /// <summary>
    /// The speed that each unit of a launch arrow stands for: the arrow shows how far the body would
    /// go in a quarter of a second.
    /// </summary>
    internal const float LaunchScale = 4;

    /// <summary>Solvers do not let bodies go faster.</summary>
    private const float FastestLaunch = 200;

    /// <summary>The tools add a particle too many, for example.</summary>
    public event Action<string>? Message;

    /// <summary>The mouse is used on a running world.</summary>
    public event Action<PointerState>? Poked;

    public SceneCanvas()
    {
        Focusable = true;
        FocusVisualStyle = null;
        ClipToBounds = true;
        SizeChanged += (_, _) => Redraw();
    }

    private bool IsGravity => options.Kind == SceneKind.Gravity;

    public void Attach(SceneDocument next, Options nextOptions)
    {
        CancelDrag();
        document.Changed -= Redraw;
        (document, options) = (next, nextOptions);
        document.Changed += Redraw;
        Redraw();
    }

    public View View
    {
        get => new(centreX, centreY, zoom);
        set
        {
            (centreX, centreY, zoom) = (value.X, value.Y, value.Zoom);
            Redraw();
        }
    }

    public Tool Tool
    {
        get => tool;
        set
        {
            CancelDrag();
            tool = value;
            Cursor = value == Tool.Select ? Cursors.Arrow : Cursors.Cross;
            InvalidateVisual();
        }
    }

    public bool IsPlaying => playback is not null;

    /// <summary>Shows these positions instead of the design, which cannot be edited meanwhile.</summary>
    public void ShowPlayback(float[] positions, int count, int stride = 2, double seconds = 0)
    {
        if (drag is not (Drag.None or Drag.Pan or Drag.Poke)) CancelDrag();
        var starting = playback is null;
        playback = positions;
        playbackStride = stride;
        playbackCount = Math.Min(count, options.Kind == SceneKind.Rigid ? document.Bodies.Count : document.Particles.Count);
        if (options.Kind == SceneKind.Liquid)
        {
            if (starting) FindMovingBodies(count);
            MeasureSpeeds(starting, seconds);
        }
        Redraw();
    }

    /// <summary>The particles of the bodies come after the liquid, in the order that BodyParticles puts them.</summary>
    private void FindMovingBodies(int count)
    {
        moving.Clear();
        var next = document.Particles.Count;
        for (var i = 0; i < document.Bodies.Count; i++)
        {
            if (document.Bodies[i].IsFixed) continue;
            var (points, edge, isLine) = BodyParticles.Fill(document.Bodies[i], options.Spacing);
            if (next + points.Count > count) return;
            moving[i] = (next, points.Count, edge, isLine);
            next += points.Count;
        }
    }

    private void MeasureSpeeds(bool starting, double seconds)
    {
        var size = playbackCount * 2;
        if (earlier.Length != size) (earlier, speeds, starting) = (new float[size], new float[playbackCount], true);
        for (var i = 0; i < playbackCount; i++)
        {
            float dx = playback![i * 2] - earlier[i * 2], dy = playback[i * 2 + 1] - earlier[i * 2 + 1];
            speeds[i] = starting || seconds == 0 ? 0 : MathF.Sqrt(dx * dx + dy * dy) / MathF.Abs((float)seconds);
        }
        Array.Copy(playback!, earlier, size);
    }

    public void ShowDesign()
    {
        playback = null;
        if (drag == Drag.Poke) CancelDrag();
        Redraw();
    }

    public void ZoomToFit()
    {
        var points = Enumerable.Range(0, ParticleCount).Select(PositionOf)
            .Concat(Enumerable.Range(0, document.Bodies.Count).Select(BodyAt).SelectMany(b =>
            {
                var reach = b.IsCircle ? b.HalfWidth : 0;
                var (sin, cos) = MathF.SinCos(b.Angle);
                var x = reach + MathF.Abs(cos) * (b.HalfWidth - reach) + MathF.Abs(sin) * b.HalfHeight;
                var y = reach + MathF.Abs(sin) * (b.HalfWidth - reach) + MathF.Abs(cos) * b.HalfHeight;
                return new[] { (X: b.X - x, Y: b.Y - y), (X: b.X + x, Y: b.Y + y) };
            }))
            .Where(p => float.IsFinite(p.X) && float.IsFinite(p.Y)).ToArray();
        var smallest = IsGravity ? 10 : 1;
        if (points.Length == 0 || ActualWidth <= 0 || ActualHeight <= 0)
        {
            (centreX, centreY, zoom) = IsGravity ? (0, 0, 1.5) : (0, 5, 40);
        }
        else
        {
            double left = points.Min(p => p.X), right = points.Max(p => p.X);
            double bottom = points.Min(p => p.Y), top = points.Max(p => p.Y);
            (centreX, centreY) = ((left + right) / 2, (bottom + top) / 2);
            zoom = ClampZoom(0.9 * Math.Min(ActualWidth / Math.Max(right - left, smallest), ActualHeight / Math.Max(top - bottom, smallest)));
        }
        Redraw();
    }

    private static double ClampZoom(double z) => Math.Clamp(z, 1e-4, 1e4);

    private int ParticleCount => playback is null || options.Kind == SceneKind.Rigid ? document.Particles.Count : playbackCount;

    private Body BodyAt(int i)
    {
        var b = document.Bodies[i];
        if (playback is not null && moving.TryGetValue(i, out var at) && options.Kind == SceneKind.Liquid) return Fit(b, at.First, at.Count);
        if (playback is null || playbackStride != 4 || i >= playbackCount) return b;
        return b with { X = playback[i * 4], Y = playback[i * 4 + 1], Angle = playback[i * 4 + 2] };
    }

    /// <summary>Where a solid body is, going by its particles.</summary>
    private Body Fit(Body b, int first, int count)
    {
        var points = BodyParticles.Fill(b, options.Spacing).Points;
        float x = 0, y = 0, u = 0, v = 0, along = 0, across = 0;
        for (var i = 0; i < count; i++)
        {
            (x, y) = (x + playback![(first + i) * 2] / count, y + playback[(first + i) * 2 + 1] / count);
            (u, v) = (u + points[i].U / count, v + points[i].V / count);
        }
        for (var i = 0; i < count; i++)
        {
            float px = playback![(first + i) * 2] - x, py = playback[(first + i) * 2 + 1] - y, pu = points[i].U - u, pv = points[i].V - v;
            along += pu * px + pv * py;
            across += pu * py - pv * px;
        }
        return b with { X = x, Y = y, Angle = MathF.Atan2(across, along) };
    }

    private (float X, float Y) PositionOf(int i)
    {
        if (playback is not null) return (playback[i * 2], playback[i * 2 + 1]);
        var p = document.Particles[i];
        return (p.X, p.Y);
    }

    internal Point ToScreen(double x, double y) =>
        new(ActualWidth / 2 + (x - centreX) * zoom, ActualHeight / 2 - (y - centreY) * zoom);

    internal Point ToWorld(Point s) =>
        new(centreX + (s.X - ActualWidth / 2) / zoom, centreY - (s.Y - ActualHeight / 2) / zoom);

    private static double RadiusOnScreen(float mass) => Math.Clamp(0.6 + 0.6 * Math.Cbrt(Math.Abs(mass)), 1, 9);

    // ---- Drawing ----

    private void Redraw()
    {
        pixelsStale = true;
        InvalidateVisual();
    }

    protected override void OnDpiChanged(DpiScale oldDpi, DpiScale newDpi)
    {
        base.OnDpiChanged(oldDpi, newDpi);
        Redraw();
    }

    protected override void OnRender(DrawingContext dc)
    {
        var area = new Rect(0, 0, ActualWidth, ActualHeight);
        dc.DrawRectangle(Background, null, area); // also makes the whole area clickable
        if (area.Width < 1 || area.Height < 1) return;

        DrawGrid(dc);
        if (pixelsStale) DrawParticles();
        dc.DrawImage(bitmap, area);
        DrawBodies(dc);
        DrawLaunches(dc);
        DrawTool(dc);
    }

    private void DrawGrid(DrawingContext dc)
    {
        // The finest 1-2-5 spacing that keeps lines at least 50 pixels apart.
        var decade = Math.Pow(10, Math.Floor(Math.Log10(50 / zoom)));
        var spacing = new[] { 1, 2, 5, 10 }.Select(m => m * decade).First(d => d * zoom >= 50 || d >= 10 * decade);

        var topLeft = ToWorld(new(0, 0));
        var bottomRight = ToWorld(new(ActualWidth, ActualHeight));
        for (var i = Math.Ceiling(topLeft.X / spacing); i * spacing <= bottomRight.X; i++)
        {
            var x = Math.Round(ToScreen(i * spacing, 0).X) + 0.5;
            dc.DrawLine(i == 0 ? AxisPen : GridPen, new(x, 0), new(x, ActualHeight));
        }
        for (var i = Math.Ceiling(bottomRight.Y / spacing); i * spacing <= topLeft.Y; i++)
        {
            var y = Math.Round(ToScreen(0, i * spacing).Y) + 0.5;
            dc.DrawLine(i == 0 ? AxisPen : GridPen, new(0, y), new(ActualWidth, y));
        }
    }

    /// <summary>All bodies of one colour go into one geometry, which WPF draws far faster than thousands of shapes.</summary>
    private void DrawBodies(DrawingContext dc)
    {
        if (document.Bodies.Count == 0) return;
        var geometries = new StreamGeometry[BodyFills.Length];
        var pens = new StreamGeometryContext[BodyFills.Length];
        for (var i = 0; i < geometries.Length; i++)
        {
            geometries[i] = new StreamGeometry { FillRule = FillRule.Nonzero };
            pens[i] = geometries[i].Open();
        }
        for (var i = 0; i < document.Bodies.Count; i++)
        {
            if (document.Bodies[i] is { IsFixed: false, Material: not Material.Solid })
            {
                DrawSoft(dc, i);
                continue;
            }
            if (bodiesArePainted && !document.Bodies[i].IsFixed) continue;
            var b = BodyAt(i);
            if (!float.IsFinite(b.X + b.Y + b.Angle)) continue;
            var colour = playback is null && document.Selected.Contains(i) ? 1 : b.IsFixed ? 0 : ColourOf(i);
            Outline(pens[colour], b);
        }
        var pen = HasOutlines() ? BodyPen : null;
        for (var i = 0; i < geometries.Length; i++)
        {
            pens[i].Close();
            geometries[i].Freeze();
            dc.DrawGeometry(BodyFills[i], pen, geometries[i]);
        }
    }

    /// <summary>Outlines would leave nothing of bodies that are only a few pixels large.</summary>
    private bool HasOutlines() =>
        document.Bodies.Where(b => !b.IsFixed).Select(b => b.HalfWidth).DefaultIfEmpty(1).Average() * zoom >= 4;

    /// <summary>
    /// Soft bodies and ropes, along the middles of their outermost particles. A round pen as wide as a
    /// particle makes up for the rest.
    /// </summary>
    private void DrawSoft(DrawingContext dc, int index)
    {
        var b = document.Bodies[index];
        Point[] outline;
        bool isLine;
        if (playback is not null && moving.TryGetValue(index, out var at))
        {
            outline = [.. Enumerable.Range(at.First, at.Edge).Select(i => ToScreen(playback[i * 2], playback[i * 2 + 1]))];
            isLine = at.IsLine;
        }
        else
        {
            // Only the outline matters, so a coarse filling will do when a body has very many particles.
            var spacing = b.Material == Material.Rope ? options.Spacing : Math.Max(options.Spacing, Math.Max(b.HalfWidth, b.HalfHeight) / 100);
            (var points, var edge, isLine) = BodyParticles.Fill(b, spacing);
            var (sin, cos) = MathF.SinCos(b.Angle);
            outline = [.. points.Take(edge).Select(p => ToScreen(b.X + cos * p.U - sin * p.V, b.Y + sin * p.U + cos * p.V))];
        }
        if (!Array.TrueForAll(outline, p => double.IsFinite(p.X) && double.IsFinite(p.Y))) return;

        var shape = new StreamGeometry();
        using (var pen = shape.Open())
        {
            pen.BeginFigure(outline[0], isFilled: !isLine, isClosed: !isLine);
            pen.PolyLineTo(outline.Length > 1 ? outline[1..] : [outline[0] + new Vector(0.01, 0)], true, true);
        }
        shape.Freeze();
        var fill = BodyFills[playback is null && document.Selected.Contains(index) ? 1 : ColourOf(index)];
        var width = Math.Max(2, (isLine && b.Material != Material.Rope && !b.IsCircle ? 2 * Math.Min(b.HalfWidth, b.HalfHeight) : options.Spacing) * zoom);
        dc.DrawGeometry(null, RoundPen(BodyPen.Brush, width + 2), shape);
        dc.DrawGeometry(isLine ? null : fill, RoundPen(fill, width), shape);
    }

    private static Pen RoundPen(Brush brush, double width) => Frozen(new Pen(brush, width)
        { LineJoin = PenLineJoin.Round, StartLineCap = PenLineCap.Round, EndLineCap = PenLineCap.Round });

    /// <summary>An arrow on every body that starts with a speed.</summary>
    private void DrawLaunches(DrawingContext dc)
    {
        if (IsPlaying || IsGravity) return;
        for (var i = 0; i < document.Bodies.Count; i++)
        {
            var b = document.Bodies[i];
            if (b.IsFixed || (b.Vx == 0 && b.Vy == 0) || (drag == Drag.Launch && LaunchesWith(i))) continue;
            DrawArrow(dc, LaunchPen, ToScreen(b.X, b.Y), ToScreen(b.X + b.Vx / LaunchScale, b.Y + b.Vy / LaunchScale));
        }
    }

    /// <summary>One of a few, but nothing as blue as the water in it.</summary>
    private int ColourOf(int body)
    {
        var first = options.Kind == SceneKind.Liquid ? 3 : 2;
        return first + body % (BodyFills.Length - first);
    }

    private void Outline(StreamGeometryContext pen, Body b)
    {
        var (sin, cos) = Math.SinCos(b.Angle);
        Point At(double u, double v) => ToScreen(b.X + cos * u - sin * v, b.Y + sin * u + cos * v);
        if (!b.IsCircle)
        {
            pen.BeginFigure(At(-b.HalfWidth, -b.HalfHeight), isFilled: true, isClosed: true);
            pen.LineTo(At(b.HalfWidth, -b.HalfHeight), true, false);
            pen.LineTo(At(b.HalfWidth, b.HalfHeight), true, false);
            pen.LineTo(At(-b.HalfWidth, b.HalfHeight), true, false);
            return;
        }
        var size = new Size(b.HalfWidth * zoom, b.HalfWidth * zoom);
        pen.BeginFigure(At(b.HalfWidth, 0), isFilled: true, isClosed: true);
        pen.ArcTo(At(-b.HalfWidth, 0), size, 0, false, SweepDirection.Clockwise, true, false);
        pen.ArcTo(At(b.HalfWidth, 0), size, 0, false, SweepDirection.Clockwise, true, false);
        if (b.IsFixed) return;
        pen.BeginFigure(At(0, 0), isFilled: false, isClosed: false); // a spoke, to see it roll
        pen.LineTo(At(b.HalfWidth, 0), true, false);
    }

    private void DrawParticles()
    {
        dpiScale = VisualTreeHelper.GetDpi(this).DpiScaleX;
        var width = (int)Math.Ceiling(ActualWidth * dpiScale);
        var height = (int)Math.Ceiling(ActualHeight * dpiScale);
        if (bitmap is null || bitmap.PixelWidth != width || bitmap.PixelHeight != height)
        {
            bitmap = new(width, height, 96, 96, PixelFormats.Pbgra32, null);
            pixels = new int[width * height];
        }
        else
        {
            Array.Clear(pixels);
        }

        // Off this thread, neither the size of this element nor anything else of WPF's can be asked for.
        var (scale, middleX, middleY) = (zoom * dpiScale, ActualWidth / 2 * dpiScale, ActualHeight / 2 * dpiScale);
        PaintParticles(width, height, scale, middleX, middleY);
        PaintBodies(width, height, scale, middleX, middleY);
        bitmap.WritePixels(new(0, 0, width, height), pixels, width * 4, 0);
        pixelsStale = false;
    }

    private readonly record struct Dot(double X, double Y, double Radius, int Colour);

    private readonly record struct Shape(double X, double Y, double Sin, double Cos, double HalfWidth, double HalfHeight, int Colour);

    /// <summary>
    /// Works out what to draw for each item, and then draws them all. Every thread draws all items, in
    /// order, but only in its own rows, so the picture is the same as from one thread.
    /// </summary>
    private static void Paint<T>(int count, int height, ref T[] items, Func<int, T> prepare, Action<T, int, int> draw)
    {
        if (items.Length < count) items = new T[count + count / 4];
        var all = items;
        var parts = count < 1000 ? 1 : Math.Min(8, Environment.ProcessorCount);
        Parallel.For(0, parts, part =>
        {
            for (var i = (int)((long)count * part / parts); i < (long)count * (part + 1) / parts; i++) all[i] = prepare(i);
        });
        Parallel.For(0, parts, part =>
        {
            int top = height * part / parts, bottom = height * (part + 1) / parts - 1;
            for (var i = 0; i < count; i++) draw(all[i], top, bottom);
        });
    }

    private void PaintParticles(int width, int height, double scale, double middleX, double middleY)
    {
        var particles = document.Particles;
        var gravity = IsGravity;
        var liquidRadius = Math.Max(1, 0.75 * options.Spacing * scale);
        Paint(ParticleCount, height, ref dots, i =>
        {
            var (x, y) = PositionOf(i);
            var (sx, sy) = (middleX + (x - centreX) * scale, middleY - (y - centreY) * scale);
            if (!gravity) return new(sx, sy, liquidRadius, LiquidColour(playback is null ? 0 : speeds[i]));
            var mass = particles[i].Mass;
            var (r, g, b) = playback is null && document.Selected.Contains(i) ? SelectedColour : mass >= 20 ? HeavyColour : LightColour;
            return new Dot(sx, sy, RadiusOnScreen(mass) * dpiScale, r << 16 | g << 8 | b);
        }, (dot, top, bottom) =>
        {
            if (gravity) DrawDisc(width, top, bottom, dot);
            else DrawDrop(width, top, bottom, dot);
        });
    }

    /// <summary>
    /// Thousands of bodies are too much for WPF's own shapes to keep up with, so these are drawn like the particles. Only
    /// those that move: there are few others, and soft ones have their own way.
    /// </summary>
    private void PaintBodies(int width, int height, double scale, double middleX, double middleY)
    {
        bodiesArePainted = false;
        if (options.Kind != SceneKind.Rigid || document.Bodies.Count < ManyBodies) return;
        bodiesArePainted = true;
        var outlined = HasOutlines();
        Paint(document.Bodies.Count, height, ref shapes, i =>
        {
            var b = BodyAt(i);
            if (b.IsFixed) return default;
            var (sin, cos) = Math.SinCos(b.Angle);
            var colour = ((SolidColorBrush)BodyFills[playback is null && document.Selected.Contains(i) ? 1 : ColourOf(i)]).Color;
            return new Shape(middleX + (b.X - centreX) * scale, middleY - (b.Y - centreY) * scale, sin, cos,
                b.HalfWidth * scale, b.HalfHeight * scale, colour.R << 16 | colour.G << 8 | colour.B);
        }, (shape, top, bottom) => DrawShape(width, top, bottom, shape, outlined));
    }

    /// <summary>A box, or a circle if it has no height, with soft edges.</summary>
    private void DrawShape(int width, int top, int bottom, in Shape s, bool outlined)
    {
        if (s.HalfWidth == 0) return;
        var round = s.HalfHeight == 0;
        var reachX = 1 + (round ? s.HalfWidth : Math.Abs(s.Cos) * s.HalfWidth + Math.Abs(s.Sin) * s.HalfHeight);
        var reachY = 1 + (round ? s.HalfWidth : Math.Abs(s.Sin) * s.HalfWidth + Math.Abs(s.Cos) * s.HalfHeight);
        if (!(s.X > -reachX && s.X < width + reachX && s.Y > top - reachY && s.Y < bottom + 1 + reachY)) return;
        int left = Math.Max(0, (int)(s.X - reachX)), right = Math.Min(width - 1, (int)(s.X + reachX));
        (top, bottom) = (Math.Max(top, (int)(s.Y - reachY)), Math.Min(bottom, (int)(s.Y + reachY)));
        for (var py = top; py <= bottom; py++)
        {
            for (var px = left; px <= right; px++)
            {
                double dx = px + 0.5 - s.X, dy = s.Y - py - 0.5;
                double u = s.Cos * dx + s.Sin * dy, v = s.Cos * dy - s.Sin * dx;
                var inside = round ? s.HalfWidth - Math.Sqrt(dx * dx + dy * dy) : Math.Min(s.HalfWidth - Math.Abs(u), s.HalfHeight - Math.Abs(v));
                if (inside <= -0.5) continue;
                var part = (int)(256 * Math.Min(1, inside + 0.5));
                var isLine = outlined && (inside < 0.7 || (round && u > 0 && Math.Abs(v) < 0.5)); // the spoke shows it roll
                var colour = isLine ? 0x0B0E14 : s.Colour;
                ref var pixel = ref pixels[py * width + px];
                int Mix(int old, int shift) => ((old >> shift & 255) * (256 - part) + (shift == 24 ? 255 : colour >> shift & 255) * part) >> 8;
                var under = pixel;
                pixel = Mix(under, 24) << 24 | Mix(under, 16) << 16 | Mix(under, 8) << 8 | Mix(under, 0);
            }
        }
    }

    private static int LiquidColour(float speed)
    {
        var foam = Math.Clamp(speed / 9, 0, 1);
        return 255 << 24 | (int)(0x1E + foam * 0xC0) << 16 | (int)(0x78 + foam * 0x78) << 8 | (int)(0xD8 + foam * 0x24);
    }
    /// <summary>An opaque disc, deep blue at rest and foam white at speed.</summary>
    private void DrawDrop(int width, int firstRow, int lastRow, in Dot dot)
    {
        var (cx, cy, radius, colour) = dot;
        if (!(cx > -radius && cx < width + radius && cy > firstRow - radius && cy < lastRow + 1 + radius)) return;
        var left = Math.Max(0, (int)Math.Ceiling(cx - radius - 0.5));
        var right = Math.Min(width - 1, (int)(cx + radius - 0.5));
        var top = Math.Max(firstRow, (int)Math.Ceiling(cy - radius - 0.5));
        var bottom = Math.Min(lastRow, (int)Math.Floor(cy + radius - 0.5));
        for (var py = top; py <= bottom; py++)
        {
            for (var px = left; px <= right; px++)
            {
                double dx = px + 0.5 - cx, dy = py + 0.5 - cy;
                if (dx * dx + dy * dy <= radius * radius) pixels[py * width + px] = colour;
            }
        }
    }

    private void DrawDisc(int width, int firstRow, int lastRow, in Dot dot)
    {
        var (cx, cy, radius, colour) = dot;
        // Written so that NaN is rejected as well: a scene can blow up.
        if (!(cx > -radius - 1 && cx < width + radius + 1 && cy > firstRow - radius - 1 && cy < lastRow + radius + 2)) return;

        var left = Math.Max(0, (int)(cx - radius - 0.5));
        var right = Math.Min(width - 1, (int)(cx + radius + 0.5));
        var top = Math.Max(firstRow, (int)(cy - radius - 0.5));
        var bottom = Math.Min(lastRow, (int)(cy + radius + 0.5));
        for (var py = top; py <= bottom; py++)
        {
            for (var px = left; px <= right; px++)
            {
                double dx = px + 0.5 - cx, dy = py + 0.5 - cy;
                var coverage = Math.Min(1, radius + 0.5 - Math.Sqrt(dx * dx + dy * dy));
                if (coverage <= 0) continue;

                ref var pixel = ref pixels[py * width + px];
                var r = Math.Min(255, ((pixel >> 16) & 255) + (int)((colour >> 16 & 255) * coverage));
                var g = Math.Min(255, ((pixel >> 8) & 255) + (int)((colour >> 8 & 255) * coverage));
                var b = Math.Min(255, (pixel & 255) + (int)((colour & 255) * coverage));
                var a = Math.Max(r, Math.Max(g, b)); // premultiplied: alpha may not be below any colour
                pixel = a << 24 | r << 16 | g << 8 | b;
            }
        }
    }

    private void DrawTool(DrawingContext dc)
    {
        switch (drag)
        {
            case Drag.Place:
                dc.DrawEllipse(null, ToolPen, dragStart, 4, 4);
                DrawArrow(dc, ToolPen, dragStart, mouse);
                return;
            case Drag.Launch when (mouse - dragStart).Length >= 4:
                var v = LaunchVelocity();
                for (var i = 0; i < document.Bodies.Count; i++)
                {
                    if (!LaunchesWith(i)) continue;
                    var b = document.Bodies[i];
                    DrawArrow(dc, LaunchPen, ToScreen(b.X, b.Y), ToScreen(b.X + v.X / LaunchScale, b.Y + v.Y / LaunchScale));
                }
                var label = new FormattedText($"speed {v.Length:0.0}", System.Globalization.CultureInfo.CurrentCulture,
                    FlowDirection.LeftToRight, new Typeface("Segoe UI"), 13, LaunchPen.Brush, VisualTreeHelper.GetDpi(this).PixelsPerDip);
                dc.DrawText(label, mouse + new Vector(14, 10));
                return;
            case Drag.Shape when tool is Tool.Box or Tool.Fill:
                dc.DrawRectangle(MarqueeFill, ToolPen, new(dragStart, mouse));
                return;
            case Drag.Shape when tool is Tool.Wall or Tool.Rope or Tool.Pyramid:
                dc.DrawLine(ToolPen, dragStart, mouse);
                return;
            case Drag.Shape:
                var radius = (mouse - dragStart).Length;
                dc.DrawEllipse(null, ToolPen, dragStart, radius, radius);
                return;
            case Drag.Marquee:
                dc.DrawRectangle(MarqueeFill, ToolPen, new(dragStart, mouse));
                return;
        }
        if (mouseInside && !IsPlaying && tool is (Tool.Brush or Tool.Erase))
            dc.DrawEllipse(null, ToolPen, mouse, options.BrushRadius * zoom, options.BrushRadius * zoom);
    }

    private static void DrawArrow(DrawingContext dc, Pen pen, Point from, Point to)
    {
        var along = to - from;
        if (along.Length < 4) return;
        dc.DrawLine(pen, from, to);
        along.Normalize();
        var across = new Vector(-along.Y, along.X);
        dc.DrawLine(pen, to, to - along * 9 + across * 5);
        dc.DrawLine(pen, to, to - along * 9 - across * 5);
    }

    // ---- Mouse ----

    protected override void OnMouseDown(MouseButtonEventArgs e)
    {
        base.OnMouseDown(e);
        Focus();
        e.Handled = true;
        PointerDown(e.GetPosition(this), e.ChangedButton);
        if (drag != Drag.None) CaptureMouse();
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        base.OnMouseMove(e);
        mouseInside = true;
        PointerMove(e.GetPosition(this));
    }

    protected override void OnMouseUp(MouseButtonEventArgs e)
    {
        base.OnMouseUp(e);
        PointerUp(e.GetPosition(this), e.ChangedButton);
        if (drag == Drag.None) ReleaseMouseCapture();
    }

    // The tools themselves, apart from WPF's mouse events so that tests can drive them.

    internal void PointerDown(Point at, MouseButton button)
    {
        if (drag != Drag.None) return;
        mouse = dragStart = at;
        if (button is MouseButton.Middle or MouseButton.Right) drag = Drag.Pan;
        else if (button == MouseButton.Left && !IsPlaying) drag = BeginEdit();
        else if (button == MouseButton.Left && !IsGravity)
        {
            drag = Drag.Poke;
            Poke(true);
        }
        InvalidateVisual();
    }

    private void Poke(bool down)
    {
        var at = ToWorld(mouse);
        Poked?.Invoke(new(down, (float)at.X, (float)at.Y));
    }

    private Drag BeginEdit()
    {
        switch (tool)
        {
            case Tool.Particle:
                return Drag.Place;
            case Tool.Disk or Tool.Box or Tool.Circle or Tool.Wall or Tool.Rope or Tool.Pyramid or Tool.Fill:
                return Drag.Shape;
            case Tool.Brush:
                document.Checkpoint();
                Spray();
                return Drag.Brush;
            case Tool.Erase:
                edited = false;
                Erase();
                return Drag.Erase;
            case Tool.Launch:
                launched = HitBody(mouse);
                if (launched >= 0 && !document.Bodies[launched].IsFixed) return Drag.Launch;
                Message?.Invoke(launched < 0 ? "Press on a box or circle and drag to launch it."
                    : "This one is fixed in place, so it cannot be launched.");
                return Drag.None;
        }

        var extend = Keyboard.Modifiers.HasFlag(ModifierKeys.Shift) || Keyboard.Modifiers.HasFlag(ModifierKeys.Control);
        var hit = IsGravity ? HitParticle(mouse) : HitBody(mouse);
        if (hit < 0)
        {
            if (!extend) document.Selected.Clear();
            document.NotifyChanged();
            return Drag.Marquee;
        }
        if (extend && document.Selected.Remove(hit))
        {
            document.NotifyChanged();
            return Drag.None;
        }
        if (!extend && !document.Selected.Contains(hit)) document.Selected.Clear();
        document.Selected.Add(hit);
        document.NotifyChanged();
        edited = false;
        return Drag.Move;
    }

    internal void PointerMove(Point at)
    {
        var previous = mouse;
        mouse = at;
        switch (drag)
        {
            case Drag.Pan:
                centreX -= (mouse.X - previous.X) / zoom;
                centreY += (mouse.Y - previous.Y) / zoom;
                Redraw();
                break;
            case Drag.Brush when (mouse - dragStart).Length >= Math.Max(3, options.BrushRadius * zoom / 3):
                dragStart = mouse; // one dab per this much travel
                Spray();
                break;
            case Drag.Erase:
                Erase();
                break;
            case Drag.Move:
                MoveSelection((mouse - previous) / zoom);
                break;
            case Drag.Poke:
                Poke(true);
                break;
        }
        if (drag != Drag.None || tool is Tool.Brush or Tool.Erase) InvalidateVisual();
    }

    internal void PointerUp(Point at, MouseButton button)
    {
        var expected = drag == Drag.Pan ? button is MouseButton.Middle or MouseButton.Right : button == MouseButton.Left;
        if (drag == Drag.None || !expected) return;
        mouse = at;
        var finished = drag;
        drag = Drag.None;

        var from = ToWorld(dragStart);
        var to = ToWorld(mouse);
        var distance = (mouse - dragStart).Length;
        switch (finished)
        {
            case Drag.Place:
                // Drag to throw: the arrow's length in world units is the speed.
                var velocity = distance < 4 ? default : to - from;
                document.Checkpoint();
                Add([new((float)from.X, (float)from.Y, (float)velocity.X, (float)velocity.Y, options.Mass)]);
                break;
            case Drag.Shape when distance >= 4:
                FinishShape(from, to);
                break;
            case Drag.Launch:
                Launch(distance < 4 ? default : LaunchVelocity()); // a click stops it
                break;
            case Drag.Poke:
                Poke(false);
                break;
            case Drag.Marquee:
                var box = new Rect(from, to);
                for (var i = 0; i < (IsGravity ? document.Particles.Count : document.Bodies.Count); i++)
                {
                    var (x, y) = IsGravity ? PositionOf(i) : (document.Bodies[i].X, document.Bodies[i].Y);
                    if (box.Contains(x, y)) document.Selected.Add(i);
                }
                document.NotifyChanged();
                break;
        }
        InvalidateVisual();
    }

    private void FinishShape(Point from, Point to)
    {
        var across = to - from;
        double left = Math.Min(from.X, to.X), bottom = Math.Min(from.Y, to.Y);
        double width = Math.Abs(across.X), height = Math.Abs(across.Y);
        var centre = from + across / 2;
        const double least = 0.02;
        if (tool == Tool.Disk)
        {
            document.Checkpoint();
            Add(SceneDocument.Disk((float)from.X, (float)from.Y, (float)across.Length, options));
            return;
        }
        if (tool == Tool.Fill)
        {
            // Nothing inside a body: it would be shot out when the run starts.
            var drops = SceneDocument.Fill(left, bottom, left + width, bottom + height, options.Spacing)
                .Where(p => document.Bodies.TrueForAll(b => b.Distance(p.X, p.Y) > options.Spacing / 2)).ToArray();
            if (drops.Length == 0) return;
            document.Checkpoint();
            Add(drops);
            return;
        }

        Body[] bodies = tool switch
        {
            Tool.Circle => [options.Body(from.X, from.Y, Math.Max(least, across.Length), 0)],
            Tool.Wall => [options.Body(centre.X, centre.Y, across.Length / 2 + options.Thickness / 2, options.Thickness / 2,
                Math.Atan2(across.Y, across.X), isFixed: true)],
            Tool.Rope => [options.Rope(centre.X, centre.Y, Math.Max(options.Spacing / 2, across.Length / 2), Math.Atan2(across.Y, across.X))],
            Tool.Pyramid => SceneDocument.Pyramid(left,
                (int)Math.Clamp((width / options.BlockSize - 1) / 1.05 + 1, 1, Limits.PyramidRows), from.Y, options),
            _ => [options.Body(centre.X, centre.Y, Math.Max(least, width / 2), Math.Max(least, height / 2))],
        };
        document.Checkpoint();
        // Liquid inside a body would be shot out when the run starts.
        if (options.Kind == SceneKind.Liquid)
            document.Particles.RemoveAll(p => Array.Exists(bodies, b => b.Distance(p.X, p.Y) <= options.Spacing / 2));
        if (!document.Add(bodies)) Message?.Invoke($"A scene can hold at most {Limits.Bodies} bodies.{Hint}");
    }

    protected override void OnMouseWheel(MouseWheelEventArgs e)
    {
        base.OnMouseWheel(e);
        e.Handled = true;
        ZoomAt(e.GetPosition(this), Math.Pow(1.2, e.Delta / 120.0));
    }

    /// <summary>Zooms while keeping the world point under the cursor where it is.</summary>
    internal void ZoomAt(Point at, double factor)
    {
        var before = ToWorld(at);
        zoom = ClampZoom(zoom * factor);
        var after = ToWorld(at);
        centreX += before.X - after.X;
        centreY += before.Y - after.Y;
        Redraw();
    }

    protected override void OnMouseLeave(MouseEventArgs e)
    {
        base.OnMouseLeave(e);
        mouseInside = false;
        InvalidateVisual();
    }

    protected override void OnLostMouseCapture(MouseEventArgs e)
    {
        base.OnLostMouseCapture(e);
        if (drag != Drag.None) CancelDrag();
    }

    public void CancelDrag()
    {
        if (drag == Drag.None) return;
        if (drag == Drag.Poke) Poke(false);
        drag = Drag.None;
        ReleaseMouseCapture();
        InvalidateVisual();
    }

    // ---- Edits ----

    private static string Hint => Limits.Off ? "" : " Tick No limits to add more.";

    private void Add(Particle[] particles)
    {
        if (!document.Add(particles)) Message?.Invoke($"A scene can hold at most {Limits.Particles} particles.{Hint}");
    }

    private void Spray()
    {
        var at = ToWorld(mouse);
        var dab = new Particle[options.BrushCount];
        for (var i = 0; i < dab.Length; i++)
        {
            var r = options.BrushRadius * MathF.Sqrt(Random.Shared.NextSingle());
            var (sin, cos) = MathF.SinCos(Random.Shared.NextSingle() * MathF.Tau);
            dab[i] = new((float)at.X + r * cos, (float)at.Y + r * sin, 0, 0, options.Mass);
        }
        Add(dab);
    }

    private void Erase()
    {
        var at = ToWorld(mouse);
        var r2 = (double)options.BrushRadius * options.BrushRadius;
        bool Hit(Particle p) => (p.X - at.X) * (p.X - at.X) + (p.Y - at.Y) * (p.Y - at.Y) <= r2;
        bool Touches(Body b) => b.Distance((float)at.X, (float)at.Y) <= options.BrushRadius;
        if (!document.Particles.Exists(Hit) && !document.Bodies.Exists(Touches)) return;
        CheckpointOnce();
        document.RemoveWhere(Hit, Touches);
    }

    private void CheckpointOnce()
    {
        if (!edited) document.Checkpoint();
        edited = true;
    }

    private void MoveSelection(Vector by)
    {
        if (by.Length == 0) return;
        CheckpointOnce();
        foreach (var i in document.Selected)
        {
            if (!IsGravity)
            {
                var b = document.Bodies[i];
                document.Bodies[i] = b with { X = b.X + (float)by.X, Y = b.Y - (float)by.Y };
                continue;
            }
            var p = document.Particles[i];
            document.Particles[i] = p with { X = p.X + (float)by.X, Y = p.Y - (float)by.Y };
        }
        document.NotifyChanged();
    }

    /// <summary>Launching a selected body launches the whole selection.</summary>
    private bool LaunchesWith(int i) =>
        i == launched || (document.Selected.Contains(launched) && document.Selected.Contains(i) && !document.Bodies[i].IsFixed);

    /// <summary>The arrow goes from the middle of the body to the mouse.</summary>
    private Vector LaunchVelocity()
    {
        var b = document.Bodies[launched];
        var velocity = (ToWorld(mouse) - new Point(b.X, b.Y)) * LaunchScale;
        return velocity.Length > FastestLaunch ? velocity * (FastestLaunch / velocity.Length) : velocity;
    }

    private void Launch(Vector velocity)
    {
        var (vx, vy) = ((float)velocity.X, (float)velocity.Y);
        var changed = Enumerable.Range(0, document.Bodies.Count)
            .Where(i => LaunchesWith(i) && (document.Bodies[i].Vx, document.Bodies[i].Vy) != (vx, vy)).ToArray();
        if (changed.Length == 0) return;
        document.Checkpoint();
        foreach (var i in changed) document.Bodies[i] = document.Bodies[i] with { Vx = vx, Vy = vy };
        document.NotifyChanged();
    }

    private int HitBody(Point at)
    {
        var world = ToWorld(at);
        // The last one is drawn on top.
        return document.Bodies.FindLastIndex(b => b.Distance((float)world.X, (float)world.Y) <= 3 / zoom);
    }

    private int HitParticle(Point at)
    {
        var best = -1;
        var bestDistance = double.MaxValue;
        for (var i = 0; i < document.Particles.Count; i++)
        {
            var p = document.Particles[i];
            var distance = (ToScreen(p.X, p.Y) - at).Length;
            if (distance > RadiusOnScreen(p.Mass) + 4 || distance >= bestDistance) continue;
            (best, bestDistance) = (i, distance);
        }
        return best;
    }

    private static T Frozen<T>(T value) where T : Freezable
    {
        value.Freeze();
        return value;
    }

    private static Pen FrozenPen(Color colour, double width) => Frozen(new Pen(new SolidColorBrush(colour), width));
}
