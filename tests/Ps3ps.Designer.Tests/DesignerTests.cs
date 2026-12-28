using System.IO;
using System.Runtime.ExceptionServices;
using System.Windows;
using System.Windows.Input;
using Ps3ps.Protocol;

namespace Ps3ps.Designer.Tests;

public class DesignerTests
{
    /// <summary>A canvas of 600 x 400 at the default view, in which 1 unit is 1.5 pixels and (0, 0) is the middle.</summary>
    private static void WithCanvas(Action<SceneCanvas, SceneDocument, Options> test, SceneKind kind = SceneKind.Gravity)
    {
        ExceptionDispatchInfo? failure = null;
        var thread = new Thread(() =>
        {
            try
            {
                var (canvas, document, options) = (new SceneCanvas(), new SceneDocument(), new Options(kind));
                canvas.Attach(document, options);
                canvas.Measure(new(600, 400));
                canvas.Arrange(new(0, 0, 600, 400));
                test(canvas, document, options);
            }
            catch (Exception e) { failure = ExceptionDispatchInfo.Capture(e); }
        });
        thread.SetApartmentState(ApartmentState.STA); // WPF insists
        thread.Start();
        thread.Join();
        failure?.Throw();
    }

    private static void Drag(SceneCanvas canvas, Point from, Point to, MouseButton button = MouseButton.Left)
    {
        canvas.PointerDown(from, button);
        canvas.PointerMove(from + (to - from) / 2);
        canvas.PointerMove(to);
        canvas.PointerUp(to, button);
    }

    [Fact]
    public void WithoutLimitsScenesCanGrow()
    {
        var document = new SceneDocument();
        Assert.Equal(Wire.ParticleLimit, SceneDocument.Fill(0, 0, 40, 40, 0.1f).Length);
        Particle[] liquid;
        try
        {
            Limits.Off = true;
            liquid = SceneDocument.Fill(0, 0, 40, 40, 0.1f);
            Assert.InRange(liquid.Length, 159_000, 160_000);
            Assert.True(document.Add(liquid));
        }
        finally { Limits.Off = false; }
        Assert.False(document.Add([new Particle(0, 0, 0, 0, 1)])); // but nothing is taken away
        Assert.Equal(liquid.Length, document.Particles.Count);
    }

    /// <summary>One body too few to be painted into the bitmap, and then enough: it must look the same.</summary>
    [Fact]
    public void CrowdsLookLikeFewBodies() => WithCanvas((canvas, document, _) =>
    {
        Body[] shown =
        [
            new(-60, 20, 0.5f, 40, 20, 0, 0, 0, 1, 0, 0), new(60, 20, 1, 30, 0, 0, 0, 0, 1, 0, 0),
            new(0, -80, 0, 120, 10, 0, 0, 0, 0, 0, 0), new(10, 70, -0.3f, 25, 25, 0, 0, 0, 1, 0, 0),
        ];
        int[] Picture(int others)
        {
            document.Reset([], [.. shown, .. Enumerable.Repeat(new Body(1e5f, 0, 0, 25, 25, 0, 0, 0, 1, 0, 0), others)]); // out of sight
            canvas.UpdateLayout();
            var target = new System.Windows.Media.Imaging.RenderTargetBitmap(600, 400, 96, 96, System.Windows.Media.PixelFormats.Pbgra32);
            target.Render(canvas);
            var pixels = new int[600 * 400];
            target.CopyPixels(pixels, 600 * 4, 0);
            return pixels;
        }
        var few = Picture(0);
        var many = Picture(SceneCanvas.ManyBodies);
        static int Difference(int a, int b) => new[] { 0, 8, 16 }.Max(s => Math.Abs((a >> s & 255) - (b >> s & 255)));
        var different = few.Zip(many, Difference).Count(d => d > 60);
        Assert.True(few.Distinct().Count() > 20); // something was drawn
        Assert.InRange(different, 0, 900); // of the 240000: only along the edges, where the softness differs
    }, SceneKind.Rigid);

    [Fact]
    public void ParticleToolPlacesAndThrows() => WithCanvas((canvas, document, options) =>
    {
        canvas.Tool = Tool.Particle;
        options.Mass = 7;
        Drag(canvas, new(300, 200), new(300, 200));
        Drag(canvas, new(330, 200), new(330, 170)); // up on screen is +y in the world
        Assert.Equal([new(0, 0, 0, 0, 7), new(20, 0, 0, 20, 7)], document.Particles);

        document.Undo();
        Assert.Single(document.Particles);
        document.Redo();
        Assert.Equal(2, document.Particles.Count);
    });

    [Fact]
    public void SelectToolSelectsMovesAndDeletes() => WithCanvas((canvas, document, _) =>
    {
        document.Reset([new(0, 0, 1, 2, 1), new(20, 0, 0, 0, 1), new(100, 100, 0, 0, 1)], []);
        canvas.Tool = Tool.Select;
        Drag(canvas, new(290, 190), new(340, 210));
        Assert.Equal([0, 1], document.Selected.Order());

        Drag(canvas, new(300, 200), new(315, 185)); // dragging one moves both
        Assert.Equal([new(10, 10, 1, 2, 1), new(30, 10, 0, 0, 1), new(100, 100, 0, 0, 1)], document.Particles);
        document.Undo();
        Assert.Equal(new(0, 0, 1, 2, 1), document.Particles[0]);

        Drag(canvas, new(330, 200), new(330, 200)); // click the second
        document.DeleteSelected(SceneKind.Gravity);
        Assert.Equal([new(0, 0, 1, 2, 1), new(100, 100, 0, 0, 1)], document.Particles);
    });

    [Fact]
    public void BrushAndEraserAreOneUndoStepPerStroke() => WithCanvas((canvas, document, options) =>
    {
        canvas.Tool = Tool.Brush;
        Drag(canvas, new(200, 200), new(400, 200));
        Assert.Equal(3 * options.BrushCount, document.Particles.Count);
        Assert.All(document.Particles, p => Assert.InRange(Math.Abs(p.Y), 0, options.BrushRadius));

        canvas.Tool = Tool.Erase;
        Drag(canvas, new(200, 200), new(400, 200));
        Assert.Empty(document.Particles);
        document.Undo();
        Assert.Equal(3 * options.BrushCount, document.Particles.Count);
        document.Undo();
        Assert.Empty(document.Particles);
    });

    [Fact]
    public void DiskToolMakesCircularOrbits() => WithCanvas((canvas, document, options) =>
    {
        canvas.Tool = Tool.Disk;
        (options.Mass, options.CentreMass, options.DiskCount) = (0, 1000, 50);
        Drag(canvas, new(300, 200), new(450, 200));
        Assert.Equal(51, document.Particles.Count);
        Assert.Equal(new(0, 0, 0, 0, 1000), document.Particles[0]);
        foreach (var p in document.Particles.Skip(1))
        {
            var r = MathF.Sqrt(p.X * p.X + p.Y * p.Y);
            Assert.InRange(r, 5, 100.01f);
            // Centripetal: v^2 / r equals the softened pull of the centre. And v is at right angles to r.
            var pull = 100 * 1000 * r / Math.Pow(r * r + 4, 1.5);
            Assert.Equal(1, (p.Vx * p.Vx + p.Vy * p.Vy) / r / pull, 0.001);
            Assert.Equal(0, (p.X * p.Vx + p.Y * p.Vy) / (r * r), 0.001);
        }
    });

    [Fact]
    public void PanAndZoomKeepThePointUnderTheCursor() => WithCanvas((canvas, _, _) =>
    {
        var cursor = new Point(450, 100);
        var before = canvas.ToWorld(cursor);
        canvas.ZoomAt(cursor, 3);
        Assert.Equal(0, (canvas.ToWorld(cursor) - before).Length, 1e-9);
        Drag(canvas, cursor, new(100, 300), MouseButton.Right);
        Assert.Equal(0, (canvas.ToWorld(new(100, 300)) - before).Length, 1e-9);
        Assert.Equal(0, (canvas.ToScreen(before.X, before.Y) - new Point(100, 300)).Length, 1e-9);
    });

    // In the tests below, 1 unit is 1.5 pixels too, so the shapes are large.

    [Fact]
    public void BodyToolsMakeWhatWasDragged() => WithCanvas((canvas, document, options) =>
    {
        canvas.Tool = Tool.Box;
        Drag(canvas, new(300, 200), new(330, 185));
        canvas.Tool = Tool.Circle;
        Drag(canvas, new(300, 200), new(330, 200));
        canvas.Tool = Tool.Wall;
        options.Thickness = 2;
        Drag(canvas, new(300, 200), new(300, 170));
        Assert.Equal((10, 5, 10, 5, false), Key(document.Bodies[0]));
        Assert.Equal((0, 0, 20, 0, false), Key(document.Bodies[1]));
        Assert.Equal((0, 10, 11, 1, true), Key(document.Bodies[2]));
        Assert.Equal(Math.PI / 2, document.Bodies[2].Angle, 1e-5);

        canvas.Tool = Tool.Pyramid;
        options.BlockSize = 10;
        Drag(canvas, new(300, 200), new(348, 200)); // 32 units: three blocks and their gaps
        Assert.Equal(3 + 6, document.Bodies.Count);
        document.Undo();
        Assert.Equal(3, document.Bodies.Count);

        static (float, float, float, float, bool) Key(Body b) => (b.X, b.Y, b.HalfWidth, b.HalfHeight, b.IsFixed);
    }, SceneKind.Rigid);

    [Fact]
    public void BodiesCanBeSelectedMovedErasedAndDeleted() => WithCanvas((canvas, document, options) =>
    {
        document.Reset([], [options.Body(0, 0, 10, 10), options.Body(60, 0, 10, 0)]);
        canvas.Tool = Tool.Select;
        Drag(canvas, new(310, 205), new(325, 190)); // grabbed off-centre
        Assert.Equal((10, 10), (document.Bodies[0].X, document.Bodies[0].Y));
        document.DeleteSelected(SceneKind.Rigid);
        Assert.Equal(60, Assert.Single(document.Bodies).X);
        canvas.Tool = Tool.Erase;
        Drag(canvas, new(300, 200), new(390, 200));
        Assert.Empty(document.Bodies);
    }, SceneKind.Rigid);

    [Fact]
    public void LaunchToolSetsStartingSpeeds() => WithCanvas((canvas, document, options) =>
    {
        document.Reset([], [options.Body(0, 0, 10, 10), options.Body(60, 0, 10, 0), options.Body(-60, 0, 10, 10, isFixed: true)]);
        canvas.Tool = Tool.Launch;
        Drag(canvas, new(306, 200), new(315, 185)); // grabbed off-centre: the arrow still starts in the middle
        Assert.Equal([(40, 40), (0, 0), (0, 0)], Speeds());
        Assert.Equal((0, 0), (document.Bodies[0].X, document.Bodies[0].Y));

        Drag(canvas, new(210, 200), new(240, 200)); // fixed
        Drag(canvas, new(300, 300), new(340, 300)); // nothing there
        canvas.PointerDown(new(390, 200), MouseButton.Left);
        canvas.PointerMove(new(420, 200));
        canvas.CancelDrag();
        Assert.Equal([(40, 40), (0, 0), (0, 0)], Speeds());

        document.SelectAll(SceneKind.Rigid); // now they go together, but not the fixed one
        Drag(canvas, new(390, 200), new(390, 185));
        Assert.Equal([(0, 40), (0, 40), (0, 0)], Speeds());
        document.Undo(); // which also clears the selection
        Assert.Equal([(40, 40), (0, 0), (0, 0)], Speeds());

        Drag(canvas, new(300, 200), new(300, 200)); // a click stops it
        Assert.Equal([(0, 0), (0, 0), (0, 0)], Speeds());
        Drag(canvas, new(300, 200), new(600, 200)); // 200 units would be 800
        Assert.Equal((200, 0), Speeds()[0]);

        (float, float)[] Speeds() => [.. document.Bodies.Select(b => (MathF.Round(b.Vx, 2), MathF.Round(b.Vy, 2)))];
    }, SceneKind.Rigid);

    [Fact]
    public void ExampleScenesFitOnAPs3()
    {
        var files = Directory.GetFiles(Path.Combine(AppContext.BaseDirectory, "scenes"), "*.ps3ps");
        Assert.True(files.Length >= 3);
        foreach (var file in files)
        {
            var design = SceneDocument.Load(file);
            Assert.Null(design.Kind == SceneKind.Gravity ? design.ToScene().Validate(8192) : design.ToWorld().Validate(2000, 8192));
        }
    }

    [Fact]
    public void LiquidFillsAroundBodies() => WithCanvas((canvas, document, options) =>
    {
        options.Spacing = 2;
        document.Reset([], [options.Body(10, 10, 5, 0)]);
        canvas.Tool = Tool.Fill;
        Drag(canvas, new(300, 200), new(330.01, 169.99)); // 20 x 20 units
        Assert.InRange(document.Particles.Count, 60, 90); // 100 cells, less a circle of radius 6
        Assert.All(document.Particles, p => Assert.True(document.Bodies[0].Distance(p.X, p.Y) > 1));

        var before = document.Particles.Count;
        canvas.Tool = Tool.Box; // and a body makes room for itself
        Drag(canvas, new(300, 200), new(307.5, 192.5));
        Assert.InRange(document.Particles.Count, before - 16, before - 6);
        Assert.All(document.Particles, p => Assert.True(document.Bodies[1].Distance(p.X, p.Y) > 1));
        document.Undo();
        Assert.Equal((before, 1), (document.Particles.Count, document.Bodies.Count));
    }, SceneKind.Liquid);

    [Fact]
    public void MaterialsAndRopes() => WithCanvas((canvas, document, options) =>
    {
        options.Spacing = 2;
        (options.Density, options.Softness) = (0.5f, 0.7f);
        canvas.Tool = Tool.Box;
        for (options.MaterialChoice = 0; options.MaterialChoice < 3; options.MaterialChoice++)
            Drag(canvas, new(300 + 60 * options.MaterialChoice, 200), new(330 + 60 * options.MaterialChoice, 170));
        canvas.Tool = Tool.Rope;
        Drag(canvas, new(300, 300), new(330, 300));
        canvas.Tool = Tool.Launch;
        Drag(canvas, new(435, 185), new(435, 155));
        var b = document.Bodies;
        Assert.Equal([(0f, Material.Solid), (0.5f, Material.Solid), (0.5f, Material.Soft), (0.5f, Material.Rope)], b.Select(x => (x.Density, x.Material)));
        Assert.Equal((0.7f, 80f), (b[2].Softness, MathF.Round(b[2].Vy, 3)));
        Assert.Equal((10, 0, 1), (b[3].HalfWidth, b[3].Angle, b[3].HalfHeight));

        // Playback moves the solid body and draws the others without trouble.
        var world = new Design(SceneKind.Liquid, new(), options.World, [], [.. b]).ToWorld();
        Assert.Null(world.Validate(100, 8192));
        Assert.Equal(3, world.Groups.Length);
        var positions = world.Particles.SelectMany(p => new[] { p.X + 7, p.Y - 3 }).ToArray();
        var image = new System.Windows.Media.Imaging.RenderTargetBitmap(600, 400, 96, 96, System.Windows.Media.PixelFormats.Pbgra32);
        canvas.ShowDesign();
        canvas.UpdateLayout();
        image.Render(canvas);
        canvas.ShowPlayback(positions, world.Particles.Length);
        canvas.UpdateLayout();
        image.Render(canvas);
        var pixel = new byte[4];
        var middle = canvas.ToScreen(b[2].X + 7, b[2].Y - 3);
        image.CopyPixels(new((int)middle.X, (int)middle.Y, 1, 1), pixel, 4, 0);
        Assert.True(pixel[0] + pixel[1] + pixel[2] > 300); // the jelly is there, not the background
    }, SceneKind.Liquid);

    [Fact]
    public void DraggingARunningWorldPokesIt() => WithCanvas((canvas, document, options) =>
    {
        document.Reset([], [options.Body(0, 0, 10, 10)]);
        var poked = new List<PointerState>();
        canvas.Poked += poked.Add;
        canvas.ShowPlayback([5, 5, 0, 0], 1, 4);
        canvas.PointerDown(new(300, 200), MouseButton.Left);
        canvas.ShowPlayback([6, 5, 0, 0], 1, 4); // new frames do not interrupt the drag
        canvas.PointerMove(new(315, 200));
        canvas.ShowDesign(); // stopping lets go
        Assert.Equal([new(true, 0, 0), new(true, 10, 0), new(false, 10, 0)], poked);
    }, SceneKind.Rigid);

    [Fact]
    public void SamplesCanRun()
    {
        foreach (var kind in Enum.GetValues<SceneKind>())
        {
            var options = new Options(kind);
            var (particles, bodies) = SceneDocument.Sample(options);
            var design = new Design(kind, options.Settings, options.World, particles, bodies);
            Assert.Null(kind == SceneKind.Gravity ? design.ToScene().Validate(8192) : design.ToWorld().Validate(4096, 8192));
        }
    }

    [Fact]
    public void DesignCannotBeEditedDuringPlayback() => WithCanvas((canvas, document, _) =>
    {
        canvas.Tool = Tool.Particle;
        canvas.ShowPlayback([], 0);
        Drag(canvas, new(300, 200), new(300, 200));
        Assert.Empty(document.Particles);
        canvas.ShowDesign();
        Drag(canvas, new(300, 200), new(300, 200));
        Assert.Single(document.Particles);
    });

    [Fact]
    public void FilesRoundTripAndBadOnesAreRejected()
    {
        var path = Path.GetTempFileName();
        try
        {
            foreach (var design in new Design[]
            {
                new(SceneKind.Gravity, new() { Gravity = 0.1f, Workers = 3 }, new(), [new(0.1f, -2, 3e-7f, 4e9f, 5)], []),
                new(SceneKind.Rigid, new(), new() { Gravity = 0.1f }, [], [new(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 0.5f)]),
                new(SceneKind.Liquid, new(), new() { Spacing = 0.1f }, [new(1, 2, 3, 4, 1)], [new(1, 2, 3, 4, 0, 0, 0, 0, 0, 1, 0), new(1, 2, 3, 0.4f, 0.5f, 6, 7, 8, 9, 1, 0, Material.Soft, 0.3f)]),
            })
            {
                SceneDocument.Save(path, design);
                var back = SceneDocument.Load(path);
                Assert.Equal((design.Kind, design.Settings, design.World), (back.Kind, back.Settings, back.World));
                Assert.Equal(design.Particles, back.Particles);
                Assert.Equal(design.Bodies, back.Bodies);
            }

            foreach (var bad in new[]
            {
                "", "nonsense", "null", "{}",
                """{"version":1,"settings":{},"particles":[[1,2,3]]}""",
                """{"version":2,"settings":{},"particles":[]}""",
                """{"version":2,"kind":"Gravity","world":{},"bodies":[],"particles":[]}""",
                """{"version":2,"kind":"Rigid","world":{},"bodies":[[1]],"particles":[]}""",
                """{"version":3,"settings":{},"particles":[]}""",
                """{"version":1,"settings":{"timeStep":-1},"particles":[[0,0,0,0,1]]}""",
            })
            {
                File.WriteAllText(path, bad);
                Assert.Throws<InvalidDataException>(() => SceneDocument.Load(path));
            }
        }
        finally { File.Delete(path); }
    }
}
