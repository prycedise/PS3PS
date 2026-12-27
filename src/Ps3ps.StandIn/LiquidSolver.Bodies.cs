using System.Diagnostics;
using Ps3ps.Protocol;

namespace Ps3ps.StandIn;

public sealed partial class LiquidSolver
{
    private MovingBodies? bodies; // null if there is only liquid

    /// <summary>
    /// Liquid together with solid bodies, soft ones and ropes, all made of particles, after "Unified
    /// Particle Physics for Real-Time Applications" (Macklin and others, 2014). Particles of different
    /// bodies push each other apart; liquid presses on all of them; and after every pass each body puts its
    /// own particles back into shape. As with the liquid, a phase only reads what the one before
    /// wrote, and bodies do not depend on each other within one, so workers can share them freely.
    /// </summary>
    private sealed class MovingBodies
    {
        /// <summary>
        /// The end of a rope that is tied to a solid or soft body, at (U, V) from one of its particles at rest.
        /// Tied to the particle itself, a taut rope would start out too long or too short, and jerk.
        /// </summary>
        private readonly record struct Knot(int RopeEnd, int Particle, float U, float V);

        private const int RopeSweeps = 6, ObstacleSweeps = 4;

        private readonly LiquidSolver s;
        private readonly Group[] groups;
        private readonly int[] ropes, shapes;       // indices of groups: ropes, and the rest
        private readonly Knot[] knots;
        private readonly float spacing, h, radius;

        // By place in the scene, which never changes
        private readonly int[] groupOf, where;      // the group (-1 for liquid), and the place in cell order
        private readonly float[] restX, restY;      // relative to the middle of the body
        private readonly float[] depth, outX, outY; // how far inside its body, and the way out of it, at rest
        private readonly int[] linkStart, links;    // the particles next to each one of a soft body
        private readonly float[] strainX, strainY;
        private readonly bool[] pinned;
        private readonly int[][] tiedTo;            // per group: the bodies that a rope is tied to
        private readonly float[] reach;             // per group: mean square distance from the middle
        private readonly float[] pullX, pullY;      // per knot
        private readonly float[] middleX, middleY, turnSin, turnCos; // per group, at the start of the pass
        private readonly int[] crowd;               // per solid: how many pairs of particles touch

        // In cell order
        private readonly int[] group;
        private readonly float[] weight, volume;    // 1 / mass
        private readonly float[] contactX, contactY; // solids: an impulse; others: a shift
        private readonly int[] touching;            // how many particles of other bodies

        private readonly Action<int> predict, label, pressure, shift, apply, holdRopes, holdShapes, gather, velocity, smooth, calm;
        private int nextGroup;
        private int grabbed = -1; // place in the scene
        private bool wasDown;

        public int Count => groups.Length;
        public (int[][], bool[]) Ties => (tiedTo, pinned);

        public MovingBodies(LiquidSolver solver, World world)
        {
            s = solver;
            groups = world.Groups;
            (spacing, h, radius) = (s.settings.Spacing, s.h, s.radius);
            var count = s.count;
            groupOf = new int[count];
            Array.Fill(groupOf, -1);
            where = [.. Enumerable.Range(0, count)];
            (restX, restY, pinned) = (new float[count], new float[count], new bool[count]);
            (group, weight, volume) = (new int[count], new float[count], new float[count]);
            (contactX, contactY, touching) = (new float[count], new float[count], new int[count]);
            (middleX, middleY, crowd) = (new float[groups.Length], new float[groups.Length], new int[groups.Length]);
            reach = new float[groups.Length];
            for (var g = 0; g < groups.Length; g++)
            {
                var (first, end) = (groups[g].First, groups[g].First + groups[g].Count);
                double middleX = 0, middleY = 0, squares = 0;
                for (var id = first; id < end; id++) (middleX, middleY) = (middleX + world.Particles[id].X, middleY + world.Particles[id].Y);
                (middleX, middleY) = (middleX / groups[g].Count, middleY / groups[g].Count);
                for (var id = first; id < end; id++)
                {
                    groupOf[id] = g;
                    restX[id] = (float)(world.Particles[id].X - middleX);
                    restY[id] = (float)(world.Particles[id].Y - middleY);
                    squares += restX[id] * restX[id] + restY[id] * restY[id];
                    if (groups[g].Material == Material.Rope)
                        pinned[id] = Array.Exists(world.Bodies, b => b.Distance(world.Particles[id].X, world.Particles[id].Y) < 0);
                }
                reach[g] = (float)(squares / groups[g].Count) + spacing * spacing / 8; // the particles are not points
            }
            (depth, outX, outY) = (new float[count], new float[count], new float[count]);
            (strainX, strainY, linkStart) = (new float[count], new float[count], new int[count + 1]);
            (turnSin, turnCos) = (new float[groups.Length], new float[groups.Length]);
            foreach (var g in groups) MeasureDepth(g);
            links = FindLinks();
            ropes = [.. Enumerable.Range(0, groups.Length).Where(g => groups[g].Material == Material.Rope)];
            shapes = [.. Enumerable.Range(0, groups.Length).Where(g => groups[g].Material != Material.Rope)];
            knots = [.. TieKnots(world)];
            tiedTo = [.. Enumerable.Range(0, groups.Length).Select(g =>
                knots.Where(k => groupOf[k.RopeEnd] == g).Select(k => groupOf[k.Particle]).ToArray())];
            (pullX, pullY) = (new float[knots.Length], new float[knots.Length]);

            predict = w => s.Each(w, Predict);
            label = w => s.Each(w, Label);
            gather = _ => EachOf(shapes, Gather);
            pressure = w => s.Each(w, ComputePressure);
            shift = w => s.Each(w, ComputeShift);
            apply = w => s.Each(w, ApplyShift);
            holdRopes = _ => EachOf(ropes, HoldRope);
            holdShapes = _ => EachOf(shapes, HoldShape);
            velocity = w => s.Each(w, s.UpdateVelocity);
            smooth = w => s.Each(w, SmoothVelocity);
            calm = _ => EachOf(shapes, Calm);
            Label(0, count);
        }

        private void MeasureDepth(Group g)
        {
            for (var id = g.First + g.Edge; id < g.First + g.Count; id++)
            {
                var nearest = float.MaxValue;
                for (var k = 0; k < g.Edge; k++)
                {
                    // The nearest point of the line between two particles of the edge
                    int a = g.First + k, b = g.First + (k + 1) % g.Edge;
                    float ex = restX[b] - restX[a], ey = restY[b] - restY[a], px = restX[id] - restX[a], py = restY[id] - restY[a];
                    var t = Math.Clamp((px * ex + py * ey) / MathF.Max(ex * ex + ey * ey, 1e-12f), 0, 1);
                    float dx = t * ex - px, dy = t * ey - py, d = MathF.Sqrt(dx * dx + dy * dy);
                    if (d >= nearest || d < 1e-6f) continue;
                    nearest = d;
                    (depth[id], outX[id], outY[id]) = (d, dx / d, dy / d);
                }
            }
        }

        private int[] FindLinks()
        {
            var found = new List<int>();
            for (var id = 0; id < s.count; id++)
            {
                linkStart[id] = found.Count;
                if (groupOf[id] < 0 || groups[groupOf[id]] is not { Material: Material.Soft } g) continue;
                for (var other = g.First; other < g.First + g.Count; other++)
                {
                    float dx = restX[id] - restX[other], dy = restY[id] - restY[other];
                    if (other != id && dx * dx + dy * dy < 1.6f * spacing * (1.6f * spacing)) found.Add(other);
                }
            }
            linkStart[s.count] = found.Count;
            return [.. found];
        }

        private IEnumerable<Knot> TieKnots(World world)
        {
            var p = world.Particles;
            foreach (var g in ropes)
            {
                foreach (var end in new[] { groups[g].First, groups[g].First + groups[g].Count - 1 }.Distinct())
                {
                    if (pinned[end]) continue;
                    var (best, nearest) = (-1, 1.01f * spacing * spacing);
                    foreach (var other in shapes)
                    {
                        for (var id = groups[other].First; id < groups[other].First + groups[other].Count; id++)
                        {
                            float dx = p[id].X - p[end].X, dy = p[id].Y - p[end].Y;
                            if (dx * dx + dy * dy < nearest) (best, nearest) = (id, dx * dx + dy * dy);
                        }
                    }
                    if (best >= 0) yield return new(end, best, p[end].X - p[best].X, p[end].Y - p[best].Y);
                }
            }
        }

        private void EachOf(int[] list, Action<int> work)
        {
            for (int i; (i = Interlocked.Increment(ref nextGroup) - 1) < list.Length;) work(list[i]);
        }

        private void RunEach(Action<int> phase)
        {
            nextGroup = 0;
            s.pool.Run(phase);
        }

        /// <summary>Returns how long finding neighbours took.</summary>
        public long Substep()
        {
            Grab();
            s.pool.Run(predict);
            var start = Stopwatch.GetTimestamp();
            s.SortIntoCells();
            s.pool.Run(label);
            s.pool.Run(s.findNeighbours);
            var ticks = Stopwatch.GetTimestamp() - start;
            for (var pass = 0; pass < Passes; pass++)
            {
                s.pool.Run(pressure);
                RunEach(gather);
                s.pool.Run(shift);
                s.pool.Run(apply);
                if (ropes.Length > 0)
                {
                    FollowKnots();
                    RunEach(holdRopes);
                    PullKnots();
                }
                RunEach(holdShapes);
            }
            s.pool.Run(velocity);
            RunEach(calm);
            s.pool.Run(smooth);
            var now = s.now;
            Array.Copy(s.shiftX, now.Vx, s.count);
            Array.Copy(s.shiftY, now.Vy, s.count);
            Array.Copy(now.X, now.FromX, s.count);
            Array.Copy(now.Y, now.FromY, s.count);
            return ticks;
        }

        private void Label(int from, int to)
        {
            for (var i = from; i < to; i++)
            {
                var id = s.now.Id[i];
                where[id] = i;
                var g = group[i] = groupOf[id];
                if (g < 0)
                {
                    (weight[i], volume[i]) = (1, 1);
                    continue;
                }
                volume[i] = groups[g].Volume;
                weight[i] = pinned[id] ? 0 : 1 / groups[g].Mass;
            }
        }

        // ---- The mouse ----

        /// <summary>For a part of a cluster, which is told what is held. The particles are in the order of their ids.</summary>
        public void Hold(int particle)
        {
            Label(0, s.count);
            (grabbed, wasDown) = (particle, s.pointer.Down);
        }

        /// <summary>Holds on to the body that was under the pointer when the button went down.</summary>
        private void Grab()
        {
            var (now, p) = (s.now, s.pointer);
            if (p.Down && !wasDown)
            {
                var nearest = 1.5f * spacing * (1.5f * spacing);
                for (var id = groups[0].First; id < s.count; id++)
                {
                    float x = now.FromX[where[id]] - p.X, y = now.FromY[where[id]] - p.Y;
                    if (!pinned[id] && x * x + y * y < nearest) (grabbed, nearest) = (id, x * x + y * y);
                }
            }
            wasDown = p.Down;
            if (!p.Down) grabbed = -1;
            if (grabbed < 0) return;

            var at = where[grabbed];
            var g = groups[groupOf[grabbed]];
            var grip = MathF.Min(1, 15 * h);
            float jx = ((p.X - now.FromX[at]) * 10 - now.Vx[at]) * grip, jy = ((p.Y - now.FromY[at]) * 10 - now.Vy[at]) * grip;
            if (g.Material == Material.Rope)
            {
                for (var id = Math.Max(g.First, grabbed - 1); id <= Math.Min(g.First + g.Count - 1, grabbed + 1); id++)
                    (now.Vx[where[id]], now.Vy[where[id]]) = (now.Vx[where[id]] + jx, now.Vy[where[id]] + jy);
                return;
            }

            // An impulse at the grabbed point, which turns the body as well.
            var (cx, cy) = Middle(g, now.FromX, now.FromY);
            float rx = now.FromX[at] - cx, ry = now.FromY[at] - cy, size = MathF.Sqrt(jx * jx + jy * jy);
            if (size < 1e-9f) return;
            var arm = (rx * jy - ry * jx) / size;
            var give = 1 / (1 + arm * arm / reach[groupOf[grabbed]]);
            var spin = arm * size * give / reach[groupOf[grabbed]];
            for (var id = g.First; id < g.First + g.Count; id++)
            {
                var i = where[id];
                now.Vx[i] += jx * give - spin * (now.FromY[i] - cy);
                now.Vy[i] += jy * give + spin * (now.FromX[i] - cx);
            }
        }

        private (float X, float Y) Middle(Group g, float[] x, float[] y)
        {
            // Relative to one of them, so that nothing is lost far from the origin
            float baseX = x[where[g.First]], baseY = y[where[g.First]], sumX = 0, sumY = 0;
            for (var id = g.First; id < g.First + g.Count; id++)
            {
                sumX += x[where[id]] - baseX;
                sumY += y[where[id]] - baseY;
            }
            return (baseX + sumX / g.Count, baseY + sumY / g.Count);
        }

        // ---- Particles ----

        private void Predict(int from, int to)
        {
            var now = s.now;
            var pointerRange = 10 * spacing;
            var stir = s.pointer.Down && grabbed < 0;
            for (var i = from; i < to; i++)
            {
                if (weight[i] == 0)
                {
                    (now.X[i], now.Y[i]) = (now.FromX[i], now.FromY[i]);
                    continue;
                }
                float vx = now.Vx[i], vy = now.Vy[i] + h * s.settings.Gravity;
                if (stir && group[i] < 0)
                {
                    float dx = s.pointer.X - now.FromX[i], dy = s.pointer.Y - now.FromY[i];
                    if (dx * dx + dy * dy < pointerRange * pointerRange)
                    {
                        var grip = MathF.Min(1, 15 * h);
                        vx += (dx * 10 - vx) * grip;
                        vy += (dy * 10 - vy) * grip;
                    }
                }
                // Bodies must not jump over each other's particles.
                var fastest = (group[i] < 0 ? 0.9f * s.range : 0.8f * spacing) / h;
                var speed = MathF.Sqrt(vx * vx + vy * vy);
                if (speed > fastest) (vx, vy) = (vx * fastest / speed, vy * fastest / speed);
                now.X[i] = now.FromX[i] + h * vx;
                now.Y[i] = now.FromY[i] + h * vy;
                if (group[i] < 0) s.PushOut(ref now.X[i], ref now.Y[i]);
            }
        }

        /// <summary>
        /// For liquid as without bodies, but their particles count by volume, and light ones give way more.
        /// For bodies, counts what they touch.
        /// </summary>
        private void ComputePressure(int from, int to)
        {
            var (x, y) = (s.now.X, s.now.Y);
            for (var i = from; i < to; i++)
            {
                s.pressure[i] = 0;
                if (group[i] >= 0)
                {
                    touching[i] = 0;
                    foreach (var j in s.NeighboursOf(i))
                    {
                        float ex = x[i] - x[j], ey = y[i] - y[j];
                        if (Touches(i, j, ex * ex + ey * ey, out _)) touching[i]++;
                    }
                    continue;
                }
                float density = s.densityScale, sumX = 0, sumY = 0, sumSquares = 0;
                foreach (var j in s.NeighboursOf(i))
                {
                    float dx = x[i] - x[j], dy = y[i] - y[j];
                    var r2 = dx * dx + dy * dy;
                    density += volume[j] * s.Density(r2);
                    var g = volume[j] * s.Gradient(r2);
                    sumX += g * dx;
                    sumY += g * dy;
                    sumSquares += weight[j] * g * g * r2;
                }
                s.pressure[i] = MathF.Max(0, density - 1) / (sumSquares + sumX * sumX + sumY * sumY + s.softness);
            }
        }

        private void Gather(int index)
        {
            var g = groups[index];
            var pose = Best(index, out _);
            (middleX[index], middleY[index], turnSin[index], turnCos[index]) = (pose.X, pose.Y, pose.Sin, pose.Cos);
            crowd[index] = 0;
            for (var id = g.First; id < g.First + g.Count; id++) crowd[index] += touching[where[id]];
        }

        /// <summary>How easily a push at particle i moves it: 1 / mass, or for a solid what the whole does there.</summary>
        private float Give(int i, float nx, float ny)
        {
            var g = group[i];
            if (groups[g].Material != Material.Solid) return weight[i];
            var turn = (s.now.X[i] - middleX[g]) * ny - (s.now.Y[i] - middleY[g]) * nx;
            return weight[i] / groups[g].Count * (1 + turn * turn / reach[g]);
        }

        private void ComputeShift(int from, int to)
        {
            var now = s.now;
            var (x, y) = (now.X, now.Y);
            var most = 0.2f * spacing;
            for (var i = from; i < to; i++)
            {
                float sumX = 0, sumY = 0, hitX = 0, hitY = 0;
                foreach (var j in s.NeighboursOf(i))
                {
                    float dx = x[i] - x[j], dy = y[i] - y[j];
                    var r2 = dx * dx + dy * dy;
                    if (group[i] < 0 || group[j] < 0)
                    {
                        var press = (s.pressure[i] * volume[j] + s.pressure[j] * volume[i]) * s.Gradient(r2);
                        sumX += press * dx;
                        sumY += press * dy;
                        continue;
                    }
                    if (!Touches(i, j, r2, out var friction)) continue;

                    var (nx, ny, overlap) = WayOut(i, j, dx, dy, r2);
                    float slideX = x[i] - now.FromX[i] - x[j] + now.FromX[j], slideY = y[i] - now.FromY[i] - y[j] + now.FromY[j];
                    overlap = MathF.Min(overlap, Gently(slideX * nx + slideY * ny));
                    // Many contacts at once share the work: each gets its part of the mass. Both sides get
                    // the same impulse, so momentum is conserved.
                    var impulse = overlap / (Crowd(i) * Give(i, nx, ny) + Crowd(j) * Give(j, nx, ny));
                    hitX += nx * impulse;
                    hitY += ny * impulse;
                    // Friction takes back sliding, up to its share of the push.
                    var along = slideX * -ny + slideY * nx;
                    var hold = along / (Crowd(i) * Give(i, -ny, nx) + Crowd(j) * Give(j, -ny, nx));
                    hold = Math.Clamp(hold, -friction * impulse, friction * impulse);
                    hitX += ny * hold;
                    hitY -= nx * hold;
                }
                s.shiftX[i] = Math.Clamp(weight[i] * sumX, -most, most);
                s.shiftY[i] = Math.Clamp(weight[i] * sumY, -most, most);
                (contactX[i], contactY[i]) = (hitX, hitY);
            }
        }

        /// <summary>
        /// The furthest to push two things apart that have already moved apart by this much in this substep.
        /// Enough to stop anything, but things that started out overlapping should not explode.
        /// </summary>
        private float Gently(float apart) => MathF.Max(0, 25 * spacing * h - apart);

        /// <summary>
        /// Which way particle j pushes i, and how far. At the surface that is straight apart. Deeper
        /// inside, such pushes would cancel out and leave the bodies stuck in each other, so there it
        /// is the shortest way out of the body that the deeper of the two belongs to. If both are deep
        /// inside, all pairs have to agree on a way: straight away from the middle of the other body.
        /// </summary>
        private (float X, float Y, float Overlap) WayOut(int i, int j, float dx, float dy, float r2)
        {
            int a = s.now.Id[i], b = s.now.Id[j];
            if (group[i] == group[j] || (depth[a] == 0 && depth[b] == 0))
            {
                var r = MathF.Sqrt(r2);
                return r > 1e-6f ? (dx / r, dy / r, spacing - r) : (0, a > b ? 1 : -1, spacing);
            }
            if (depth[a] > 0 && depth[b] > 0)
            {
                float mx = middleX[group[i]] - middleX[group[j]], my = middleY[group[i]] - middleY[group[j]], m = MathF.Sqrt(mx * mx + my * my);
                (mx, my) = m > 1e-6f ? (mx / m, my / m) : (0, a > b ? 1 : -1);
                return (mx, my, Math.Clamp(spacing - dx * mx - dy * my, 0, spacing));
            }
            var fromJ = depth[b] > depth[a] || (depth[b] == depth[a] && b > a);
            var (id, g) = fromJ ? (b, group[j]) : (a, group[i]);
            var sign = fromJ ? 1 : -1; // i leaves the body of j, or j leaves that of i
            float nx = sign * (turnCos[g] * outX[id] - turnSin[g] * outY[id]), ny = sign * (turnSin[g] * outX[id] + turnCos[g] * outY[id]);
            return (nx, ny, Math.Clamp(spacing + depth[id] - dx * nx - dy * ny, 0, spacing));
        }

        private int Crowd(int i) => groups[group[i]].Material == Material.Solid ? crowd[group[i]] : touching[i];

        private bool Touches(int i, int j, float r2, out float friction)
        {
            var (a, b) = (group[i], group[j]);
            friction = 0;
            if (r2 >= spacing * spacing || a < 0 || b < 0 || weight[i] + weight[j] == 0) return false;
            if (a == b)
            {
                // Within a body only squashing counts, not the way it was made.
                if (groups[a].Material == Material.Solid || r2 >= 0.9f * spacing * spacing) return false;
                return groups[a].Material == Material.Soft || Math.Abs(s.now.Id[i] - s.now.Id[j]) > 2;
            }
            if (Array.IndexOf(tiedTo[a], b) >= 0 || Array.IndexOf(tiedTo[b], a) >= 0) return false;
            friction = MathF.Sqrt(groups[a].Friction * groups[b].Friction);
            return true;
        }

        private void ApplyShift(int from, int to)
        {
            var now = s.now;
            for (var i = from; i < to; i++)
            {
                if (weight[i] == 0) continue;
                now.X[i] += s.shiftX[i];
                now.Y[i] += s.shiftY[i];
                if (group[i] < 0) s.PushOut(ref now.X[i], ref now.Y[i]);
                else if (groups[group[i]].Material != Material.Solid) // solids move as a whole, in HoldShape
                {
                    (now.X[i], now.Y[i]) = (now.X[i] + weight[i] * contactX[i], now.Y[i] + weight[i] * contactY[i]);
                    KeepOut(i);
                }
            }
        }

        /// <summary>Out of the obstacles, with friction.</summary>
        private void KeepOut(int i)
        {
            var now = s.now;
            var (px, py) = PushOutWithFriction(now.X[i], now.Y[i], now.FromX[i], now.FromY[i], groups[group[i]].Friction);
            (now.X[i], now.Y[i]) = (now.X[i] + px, now.Y[i] + py);
        }

        private (float X, float Y) PushOutWithFriction(float x, float y, float fromX, float fromY, float friction)
        {
            float startX = x, startY = y;
            foreach (ref readonly var o in s.obstacles.AsSpan())
            {
                float dx = x - o.X, dy = y - o.Y, reach = o.Bound + radius;
                if (dx * dx + dy * dy >= reach * reach) continue;
                float beforeX = x, beforeY = y;
                s.PushOut(in o, ref x, ref y);
                float nx = x - beforeX, ny = y - beforeY, depth = MathF.Sqrt(nx * nx + ny * ny);
                if (depth < 1e-9f) continue;
                (nx, ny) = (nx / depth, ny / depth);
                depth = MathF.Min(depth, Gently((beforeX - fromX) * nx + (beforeY - fromY) * ny));
                (x, y) = (beforeX + nx * depth, beforeY + ny * depth);
                var most = MathF.Sqrt(friction * o.Friction) * depth;
                var hold = Math.Clamp((x - fromX) * -ny + (y - fromY) * nx, -most, most);
                (x, y) = (x + ny * hold, y - nx * hold);
            }
            return (x - startX, y - startY);
        }

        // ---- Ropes ----

        /// <summary>From the particle to the knot, turned along with the body.</summary>
        private (float X, float Y) Offset(in Knot k)
        {
            var g = groupOf[k.Particle];
            return (turnCos[g] * k.U - turnSin[g] * k.V, turnSin[g] * k.U + turnCos[g] * k.V);
        }

        /// <summary>The end of a rope goes where its body went.</summary>
        private void FollowKnots()
        {
            var now = s.now;
            foreach (var k in knots)
            {
                var (u, v) = Offset(k);
                (now.X[where[k.RopeEnd]], now.Y[where[k.RopeEnd]]) = (now.X[where[k.Particle]] + u, now.Y[where[k.Particle]] + v);
            }
        }

        private void PullKnots()
        {
            var now = s.now;
            for (var i = 0; i < knots.Length; i++)
            {
                var (u, v) = Offset(knots[i]);
                pullX[i] = now.X[where[knots[i].RopeEnd]] - now.X[where[knots[i].Particle]] - u;
                pullY[i] = now.Y[where[knots[i].RopeEnd]] - now.Y[where[knots[i].Particle]] - v;
            }
        }

        private void HoldRope(int index)
        {
            var g = groups[index];
            var (first, last) = (g.First, g.First + g.Count - 1);
            float restDx = restX[last] - restX[first], restDy = restY[last] - restY[first];
            var link = MathF.Sqrt(restDx * restDx + restDy * restDy) / Math.Max(1, g.Count - 1);
            var (startWeight, endWeight) = (EndWeight(first), EndWeight(last));
            float WeightOf(int id) => id == first ? startWeight : id == last ? endWeight : weight[where[id]];

            for (var sweep = 0; sweep < RopeSweeps; sweep++)
            {
                if (sweep % 2 == 0) for (var id = first; id < last; id++) Link(id);
                else for (var id = last - 1; id >= first; id--) Link(id);
            }
            // Passing the pull along link by link takes many sweeps. A rope that is fixed somewhere cannot
            // reach further than its length, which holds even the heaviest load at once.
            for (var anchor = first; anchor <= last; anchor++)
            {
                if (!pinned[anchor]) continue;
                for (var id = anchor - 1; id >= first && !pinned[id]; id--) Tether(anchor, id);
                for (var id = anchor + 1; id <= last && !pinned[id]; id++) Tether(anchor, id);
            }
            for (var id = first; id <= last; id++) if (!pinned[id] && !IsTied(id)) KeepOut(where[id]);

            void Link(int id)
            {
                var now = s.now;
                int a = where[id], b = where[id + 1];
                float wa = WeightOf(id), wb = WeightOf(id + 1);
                if (wa + wb == 0) return;
                float dx = now.X[b] - now.X[a], dy = now.Y[b] - now.Y[a], d = MathF.Sqrt(dx * dx + dy * dy);
                if (d < 1e-9f) return;
                var pull = (d - link) / (d * (wa + wb));
                (now.X[a], now.Y[a]) = (now.X[a] + wa * pull * dx, now.Y[a] + wa * pull * dy);
                (now.X[b], now.Y[b]) = (now.X[b] - wb * pull * dx, now.Y[b] - wb * pull * dy);
            }

            void Tether(int anchor, int id)
            {
                var now = s.now;
                int a = where[anchor], b = where[id];
                float dx = now.X[b] - now.X[a], dy = now.Y[b] - now.Y[a], d = MathF.Sqrt(dx * dx + dy * dy);
                var most = Math.Abs(id - anchor) * link;
                if (d > most) (now.X[b], now.Y[b]) = (now.X[a] + dx * most / d, now.Y[a] + dy * most / d);
            }
        }

        private bool IsTied(int id) => Array.Exists(knots, k => k.RopeEnd == id);

        /// <summary>An end that is tied to a body is as heavy as all of it.</summary>
        private float EndWeight(int id)
        {
            foreach (var k in knots)
                if (k.RopeEnd == id) return 1 / (groups[groupOf[k.Particle]].Mass * groups[groupOf[k.Particle]].Count);
            return weight[where[id]];
        }

        // ---- Solid and soft bodies ----

        /// <summary>A position and rotation that can be nudged at a point.</summary>
        private struct Pose(float x, float y, float sin, float cos, float reach)
        {
            public float X = x, Y = y, Sin = sin, Cos = cos;

            public readonly (float X, float Y) Arm(float u, float v) => (Cos * u - Sin * v, Sin * u + Cos * v);

            /// <summary>What moving the point at this arm by (dx, dy) does to the whole.</summary>
            public readonly (float X, float Y, float Angle) Response(float armX, float armY, float dx, float dy)
            {
                var size2 = dx * dx + dy * dy;
                if (size2 < 1e-18f) return default;
                var turn = armX * dy - armY * dx;
                var give = 1 / (1 + turn * turn / (size2 * reach));
                return (dx * give, dy * give, turn * give / reach);
            }

            public void Move((float X, float Y, float Angle) by)
            {
                (X, Y) = (X + by.X, Y + by.Y);
                var (sin, cos) = MathF.SinCos(by.Angle);
                (Sin, Cos) = (Sin * cos + Cos * sin, Cos * cos - Sin * sin);
            }
        }

        /// <summary>The rotation, and for soft bodies the stretch, that best fit where the particles are now.</summary>
        private Pose Best(int index, out (float XU, float XV, float YU, float YV) stretch)
        {
            var g = groups[index];
            var now = s.now;
            var (cx, cy) = Middle(g, now.X, now.Y);
            float xu = 0, xv = 0, yu = 0, yv = 0;
            for (var id = g.First; id < g.First + g.Count; id++)
            {
                float px = now.X[where[id]] - cx, py = now.Y[where[id]] - cy;
                xu += px * restX[id];
                xv += px * restY[id];
                yu += py * restX[id];
                yv += py * restY[id];
            }
            float c = xu + yv, sn = yu - xv, length = MathF.Sqrt(c * c + sn * sn);
            stretch = (xu, xv, yu, yv);
            return length > 1e-12f ? new Pose(cx, cy, sn / length, c / length, reach[index]) : new Pose(cx, cy, 0, 1, reach[index]);
        }

        private void HoldShape(int index)
        {
            var g = groups[index];
            var now = s.now;
            var (first, end) = (g.First, g.First + g.Count);
            var pose = Best(index, out var stretch);
            if (g.Material == Material.Soft)
            {
                HoldSoft(index, pose, stretch.XU, stretch.XV, stretch.YU, stretch.YV);
                return;
            }

            // Contacts with other bodies
            float moveX = 0, moveY = 0, turn = 0;
            for (var id = first; id < end; id++)
            {
                var i = where[id];
                if (touching[i] == 0) continue;
                var (armX, armY) = pose.Arm(restX[id], restY[id]);
                (moveX, moveY) = (moveX + contactX[i], moveY + contactY[i]);
                turn += armX * contactY[i] - armY * contactX[i];
            }
            var mass = g.Mass * g.Count;
            pose.Move((moveX / mass, moveY / mass, turn / (mass * reach[index])));
            for (var k = 0; k < knots.Length; k++)
            {
                var id = knots[k].Particle;
                if (groupOf[id] != index) continue;
                var (armX, armY) = pose.Arm(restX[id] + knots[k].U, restY[id] + knots[k].V);
                pose.Move(pose.Response(armX, armY, pullX[k], pullY[k]));
            }
            // Obstacles: every particle asks for its own way out, and the deepest have the most say. One
            // after the other would be quicker, but tips over a box that lands flat.
            for (var sweep = 0; sweep < ObstacleSweeps; sweep++)
            {
                float total = 0;
                (moveX, moveY, turn) = (0, 0, 0);
                for (var id = first; id < end; id++)
                {
                    var i = where[id];
                    var (armX, armY) = pose.Arm(restX[id], restY[id]);
                    var (dx, dy) = PushOutWithFriction(pose.X + armX, pose.Y + armY, now.FromX[i], now.FromY[i], g.Friction);
                    if (dx == 0 && dy == 0) continue;
                    var depth = MathF.Sqrt(dx * dx + dy * dy);
                    var by = pose.Response(armX, armY, dx, dy);
                    (moveX, moveY, turn, total) = (moveX + depth * by.X, moveY + depth * by.Y, turn + depth * by.Angle, total + depth);
                }
                if (total == 0) break;
                pose.Move((moveX / total, moveY / total, turn / total));
            }
            for (var id = first; id < end; id++)
            {
                var (armX, armY) = pose.Arm(restX[id], restY[id]);
                (now.X[where[id]], now.Y[where[id]]) = (pose.X + armX, pose.Y + armY);
            }
        }

        private void HoldSoft(int index, Pose pose, float xu, float xv, float yu, float yv)
        {
            var g = groups[index];
            var now = s.now;
            var (first, end) = (g.First, g.First + g.Count);
            for (var k = 0; k < knots.Length; k++)
            {
                var tied = knots[k].Particle;
                if (groupOf[tied] != index) continue;
                var (u, v) = Offset(knots[k]);
                float armX = now.X[where[tied]] + u - pose.X, armY = now.Y[where[tied]] + v - pose.Y;
                var (dx, dy, angle) = pose.Response(armX, armY, pullX[k], pullY[k]);
                for (var id = first; id < end; id++)
                {
                    var i = where[id];
                    float ax = now.X[i] - pose.X, ay = now.Y[i] - pose.Y;
                    (now.X[i], now.Y[i]) = (now.X[i] + dx - angle * ay, now.Y[i] + dy + angle * ax);
                }
                pose.Move((dx, dy, angle));
            }

            // Half of the shape to go back to is stretched the way the body is, but with its own area, so
            // that a jelly that is pressed flat bulges at the sides.
            float a = pose.Cos, b = -pose.Sin, c = pose.Sin, d = pose.Cos;
            float uu = 0, uv = 0, vv = 0;
            for (var id = first; id < end; id++)
                (uu, uv, vv) = (uu + restX[id] * restX[id], uv + restX[id] * restY[id], vv + restY[id] * restY[id]);
            var (fa, fb, fc, fd) = (a, b, c, d); // the stretch as it is, for the smoothing below
            var det = uu * vv - uv * uv;
            if (det > 1e-4f * (uu + vv) * (uu + vv))
            {
                float ta = (xu * vv - xv * uv) / det, tb = (xv * uu - xu * uv) / det;
                float tc = (yu * vv - yv * uv) / det, td = (yv * uu - yu * uv) / det;
                var area = ta * td - tb * tc;
                if (area > 0.1f)
                {
                    (fa, fb, fc, fd) = (ta, tb, tc, td);
                    var scale = 0.5f / MathF.Sqrt(area);
                    (a, b, c, d) = (a / 2 + ta * scale, b / 2 + tb * scale, c / 2 + tc * scale, d / 2 + td * scale);
                }
            }
            var part = 1 - MathF.Pow(1 - g.Stiffness, 1f / Passes);
            float GoalX(int id) => pose.X + a * restX[id] + b * restY[id];
            float GoalY(int id) => pose.Y + c * restX[id] + d * restY[id];

            // Neighbours share how far they are from where an even stretch would put them. That spreads a
            // dent out smoothly, without making it harder to squash the body as a whole.
            for (var round = 0; round < 3; round++)
            {
                for (var id = first; id < end; id++)
                {
                    strainX[id] = now.X[where[id]] - pose.X - fa * restX[id] - fb * restY[id];
                    strainY[id] = now.Y[where[id]] - pose.Y - fc * restX[id] - fd * restY[id];
                }
                for (var id = first; id < end; id++)
                {
                    float sumX = 0, sumY = 0;
                    foreach (var other in links.AsSpan(linkStart[id]..linkStart[id + 1]))
                        (sumX, sumY) = (sumX + strainX[other] - strainX[id], sumY + strainY[other] - strainY[id]);
                    (now.X[where[id]], now.Y[where[id]]) = (now.X[where[id]] + sumX / 10, now.Y[where[id]] + sumY / 10);
                }
            }
            for (var id = first; id < end; id++)
            {
                var i = where[id];
                now.X[i] += part * (GoalX(id) - now.X[i]);
                now.Y[i] += part * (GoalY(id) - now.Y[i]);
                KeepOut(i);
            }
        }

        // ---- Velocities ----

        /// <summary>
        /// Particles on a turning body go round, but their velocities so far are along straight lines, which
        /// would slow the spin. Give solids the velocities that turn them as far again.
        /// </summary>
        private void KeepSpinning(Group g)
        {
            var now = s.now;
            var (fromX, fromY) = Middle(g, now.FromX, now.FromY);
            var (cx, cy) = Middle(g, now.X, now.Y);
            float across = 0, along = 0;
            for (var id = g.First; id < g.First + g.Count; id++)
            {
                var i = where[id];
                float ax = now.FromX[i] - fromX, ay = now.FromY[i] - fromY, bx = now.X[i] - cx, by = now.Y[i] - cy;
                across += ax * by - ay * bx;
                along += ax * bx + ay * by;
            }
            var spin = along > 0 ? across / along / h : 0; // the tangent of the angle
            float vx = (cx - fromX) / h, vy = (cy - fromY) / h;
            for (var id = g.First; id < g.First + g.Count; id++)
            {
                var i = where[id];
                (now.Vx[i], now.Vy[i]) = (vx - spin * (now.Y[i] - cy), vy + spin * (now.X[i] - cx));
            }
        }

        /// <summary>Soft bodies lose some of their wobble, but none of the motion of the whole.</summary>
        private void Calm(int index)
        {
            var g = groups[index];
            if (g.Material == Material.Solid)
            {
                KeepSpinning(g);
                return;
            }
            var now = s.now;
            var (cx, cy) = Middle(g, now.X, now.Y);
            var (vx, vy) = Middle(g, now.Vx, now.Vy);
            float turn = 0, squares = 1e-12f;
            for (var id = g.First; id < g.First + g.Count; id++)
            {
                var i = where[id];
                float ax = now.X[i] - cx, ay = now.Y[i] - cy;
                turn += ax * (now.Vy[i] - vy) - ay * (now.Vx[i] - vx);
                squares += ax * ax + ay * ay;
            }
            var spin = turn / squares;
            var part = MathF.Min(1, 3 * h);
            for (var id = g.First; id < g.First + g.Count; id++)
            {
                var i = where[id];
                now.Vx[i] += part * (vx - spin * (now.Y[i] - cy) - now.Vx[i]);
                now.Vy[i] += part * (vy + spin * (now.X[i] - cx) - now.Vy[i]);
            }
        }

        /// <summary>Viscosity, which also drags on bodies. Writes to shiftX and shiftY, as without them.</summary>
        private void SmoothVelocity(int from, int to)
        {
            var now = s.now;
            var (x, y, vx, vy) = (now.X, now.Y, now.Vx, now.Vy);
            for (var i = from; i < to; i++)
            {
                float sumX = 0, sumY = 0;
                foreach (var j in s.NeighboursOf(i))
                {
                    if (group[i] >= 0 && group[j] >= 0) continue;
                    float dx = x[i] - x[j], dy = y[i] - y[j];
                    var w = volume[j] * s.Density(dx * dx + dy * dy);
                    sumX += w * (vx[j] - vx[i]);
                    sumY += w * (vy[j] - vy[i]);
                }
                var part = s.settings.Viscosity * (group[i] < 0 ? 1 : MathF.Min(1, weight[i] * volume[i]));
                s.shiftX[i] = vx[i] + part * sumX;
                s.shiftY[i] = vy[i] + part * sumY;
            }
        }
    }
}
