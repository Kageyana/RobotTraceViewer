using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Windows.Forms;

namespace RobotTraceViewer
{
    internal static class Palette
    {
        public static readonly Color Background = Color.FromArgb(16, 22, 30);
        public static readonly Color Surface = Color.FromArgb(23, 32, 43);
        public static readonly Color Inset = Color.FromArgb(12, 19, 27);
        public static readonly Color Grid = Color.FromArgb(49, 64, 81);
        public static readonly Color Text = Color.FromArgb(232, 239, 247);
        public static readonly Color Muted = Color.FromArgb(165, 184, 203);
        public static readonly Color Cyan = Color.FromArgb(78, 221, 224);
        public static readonly Color Primary = Color.FromArgb(205, 164, 255);
        public static readonly Color Plan = Color.FromArgb(255, 82, 82);
        public static readonly Color Orange = Color.FromArgb(255, 178, 103);
        public static readonly Color Cursor = Color.FromArgb(255, 113, 155);

        public static string Number(double n)
        {
            return n.ToString("G5", CultureInfo.InvariantCulture);
        }
    }

    internal abstract class CachedPlot : Control
    {
        private Bitmap underlay;
        private bool underlayDirty = true;
        protected int Index = -1;

        protected CachedPlot()
        {
            SetStyle(ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.AllPaintingInWmPaint, true);
            BackColor = Palette.Surface;
            ForeColor = Palette.Text;
            TabStop = false;
        }

        public void SetIndex(int index) { Index = index; Invalidate(); }

        public void Redraw()
        {
            underlayDirty = true;
            Invalidate();
        }

        protected override void OnSizeChanged(EventArgs e)
        {
            if (underlay != null) { underlay.Dispose(); underlay = null; }
            base.OnSizeChanged(e);
            Redraw();
        }
        protected override void OnFontChanged(EventArgs e) { base.OnFontChanged(e); Redraw(); }
        protected override void Dispose(bool disposing)
        {
            if (disposing && underlay != null) underlay.Dispose();
            base.Dispose(disposing);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            if (Width < 2 || Height < 2) return;
            if (underlay == null)
            {
                underlay = new Bitmap(Width, Height, System.Drawing.Imaging.PixelFormat.Format32bppPArgb);
                underlayDirty = true;
            }
            if (underlayDirty)
            {
                using (var g = Graphics.FromImage(underlay))
                {
                    g.Clear(BackColor);
                    g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
                    DrawBackground(g);
                }
                underlayDirty = false;
            }
            e.Graphics.DrawImageUnscaled(underlay, 0, 0);
            e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
            DrawSelection(e.Graphics);
        }

        protected void TextAt(Graphics g, string text, Color color, float x, float y)
        {
            using (var brush = new SolidBrush(color)) g.DrawString(text, Font, brush, x, y);
        }

        protected abstract void DrawBackground(Graphics g);
        protected abstract void DrawSelection(Graphics g);
    }

    internal sealed class CoursePlot : CachedPlot
    {
        private Course course;
        private PrimaryOverlay primary;
        private WhiteLine line;
        private WhiteLine.Vec[] linePoints;
        private const double ErrorZoom = 10; // 横ずれの矢印の倍率。ログ同士を同じ長さで比べるため固定する。
        private const float ArrowSpacing = 14; // 矢印の間隔[画素]
        private bool showLine, showPlan, showError;
        private double[] error, planArc;
        private double lapLength;
        private double[] planX, planY;
        private double[] shortcutX, shortcutY;
        private double[][] flags;
        private bool reverse;
        private float left, bottom;
        private double minX, minY, scale;
        private static readonly Color[] FlagColors = {Color.Salmon, Color.LightGreen, Color.CornflowerBlue};
        private static readonly Color[] SpeedColors = MakeColors();
        public event Action<int> RowSelected;
        public event Action<int> RowStepped;
        public event Action Expanded;

        public void SetData(Course data, double[] sx, double[] sy, double[][] markers, bool flip)
        {
            course = data; shortcutX = sx; shortcutY = sy; flags = markers; reverse = flip;
            Redraw();
        }

        public void SetPrimary(PrimaryOverlay overlay)
        {
            primary = overlay;
            Redraw();
        }

        public void SetLine(WhiteLine data, double rotation, bool visible)
        {
            line = data;
            linePoints = data == null || data.Error != null ? null : data.Rotated(rotation);
            ShowLine(visible);
        }

        public void ShowLine(bool visible)
        {
            showLine = visible && linePoints != null;
            Redraw();
        }

        // 計画経路からの横ずれ[mm]。進行方向の右が正。lap: 計画経路の1周の長さ[mm]（不明なら0）。
        public void SetError(double[] values, double lap, bool visible)
        {
            error = planX == null ? null : values;
            lapLength = lap;
            planArc = null;
            if (error != null)
            {
                planArc = new double[planX.Length];
                for (int i = 1; i < planArc.Length; i++)
                {
                    double dx = planX[i] - planX[i - 1], dy = planY[i] - planY[i - 1];
                    planArc[i] = planArc[i - 1] + Math.Sqrt(dx * dx + dy * dy);
                }
            }
            ShowError(visible);
        }

        public void ShowError(bool visible)
        {
            showError = visible && error != null;
            Redraw();
        }

        private void DrawPlan(Graphics g)
        {
            var points = new PointF[planX.Length];
            for (int i = 0; i < points.Length; i++) points[i] = PointAt(reverse ? -planX[i] : planX[i], planY[i]);
            using (var pen = new Pen(Palette.Plan, 1.4f))
            {
                pen.LineJoin = LineJoin.Round;
                g.SmoothingMode = SmoothingMode.AntiAlias;
                g.DrawLines(pen, points);
                g.SmoothingMode = SmoothingMode.None;
            }
        }

        private int LapAt(int i) { return lapLength > 0 ? (int)(planArc[i] / lapLength) : 0; }

        // 計画経路の接線に直角な向きへ、横ずれを拡大した矢印の先。向きが決まらない行はfalse。
        private bool ArrowTip(int i, out double x, out double y)
        {
            int a = Math.Max(0, i - 6), b = Math.Min(planX.Length - 1, i + 6);
            double tx = planX[b] - planX[a], ty = planY[b] - planY[a], norm = Math.Sqrt(tx * tx + ty * ty);
            double length = norm < 1 ? 0 : error[i] * ErrorZoom / norm;
            x = planX[i] + ty * length; y = planY[i] - tx * length;
            return norm >= 1;
        }

        // 選択中の行を含む周の横ずれを、計画経路から機体のある側へ向けた矢印で描く。
        private void DrawErrorArrows(Graphics g)
        {
            int lap = LapAt(Index);
            double spacing = ArrowSpacing / scale, next = double.NegativeInfinity;
            using (var pen = new Pen(Palette.Text, 1.5f))
            using (var brush = new SolidBrush(Palette.Text))
            {
                for (int i = 0; i < planX.Length; i++)
                {
                    if (LapAt(i) != lap || planArc[i] < next) continue;
                    double x, y;
                    if (!ArrowTip(i, out x, out y)) continue;
                    next = planArc[i] + spacing;
                    DrawArrow(g, pen, brush, PointAt(reverse ? -planX[i] : planX[i], planY[i]), PointAt(reverse ? -x : x, y));
                }
                // 矢印の長さの見本と、表示中の周。
                float sample = (float)(10 * ErrorZoom * scale), right = Width - 24, top = 24;
                int laps = LapAt(planX.Length - 1) + 1;
                string text = "横ずれ 10 mm" + (laps > 1 ? "　" + (lap + 1) + " / " + laps + " 周目" : "");
                float textX = right - g.MeasureString(text, Font).Width;
                TextAt(g, text, Palette.Text, textX, top - Font.Height / 2f);
                DrawArrow(g, pen, brush, new PointF(textX - sample - 4, top), new PointF(textX - 4, top));
            }
        }

        private static void DrawArrow(Graphics g, Pen pen, Brush brush, PointF from, PointF to)
        {
            float dx = to.X - from.X, dy = to.Y - from.Y, length = (float)Math.Sqrt(dx * dx + dy * dy);
            if (length < 1) return;
            dx /= length; dy /= length;
            float head = Math.Min(6, length * 0.6f), wide = head * 0.45f;
            var neck = new PointF(to.X - dx * head, to.Y - dy * head);
            g.DrawLine(pen, from, neck);
            g.FillPolygon(brush, new[] {to, new PointF(neck.X - dy * wide, neck.Y + dx * wide), new PointF(neck.X + dy * wide, neck.Y - dx * wide)});
        }

        public void SetPlan(double[] x, double[] y, bool visible)
        {
            planX = x; planY = y;
            ShowPlan(visible);
        }

        public void ShowPlan(bool visible)
        {
            showPlan = visible && planX != null;
            Redraw();
        }

        public void SetFlag(int index, double[] values)
        {
            if (flags == null) flags = new double[3][];
            flags[index] = values;
            Redraw();
        }

        private static Color[] MakeColors()
        {
            var colors = new Color[96];
            for (int i = 0; i < colors.Length; i++)
            {
                double t = (double)i / (colors.Length - 1);
                colors[i] = Color.FromArgb(
                    (int)(t < 0.5 ? 66 + 20 * t : 76 + 358 * (t - 0.5)),
                    (int)(t < 0.5 ? 122 + 212 * t : 228 - 38 * (t - 0.5)),
                    (int)(t < 0.5 ? 242 - 156 * t : 164 - 194 * (t - 0.5)));
            }
            return colors;
        }

        private static Color SpeedColor(double ratio)
        {
            int index = Course.Finite(ratio) ? (int)(ratio * (SpeedColors.Length - 1)) : 0;
            return SpeedColors[Math.Max(0, Math.Min(SpeedColors.Length - 1, index))];
        }

        private double X(int i) { return reverse ? -course.X[i] : course.X[i]; }
        private double PrimaryX(int i) { return reverse ? -primary.X[i] : primary.X[i]; }
        private PointF PointAt(double x, double y)
        {
            return new PointF(left + (float)((x - minX) * scale), bottom - (float)((y - minY) * scale));
        }

        protected override void DrawBackground(Graphics g)
        {
            if (course == null || Width < 160 || Height < 130)
            {
                TextAt(g, "ログを選ぶと走行軌跡を表示します", Palette.Muted, 16, 16);
                scale = 0;
                return;
            }
            double maxX = minX = X(0), maxY = minY = course.Y[0];
            double maxSpeed = course.Speed[0], minSpeed = maxSpeed;
            for (int i = 1; i < course.X.Length; i++)
            {
                double x = X(i), y = course.Y[i], speed = course.Speed[i];
                minX = Math.Min(minX, x); maxX = Math.Max(maxX, x);
                minY = Math.Min(minY, y); maxY = Math.Max(maxY, y);
                maxSpeed = Math.Max(maxSpeed, speed); minSpeed = Math.Min(minSpeed, speed);
            }
            if (primary != null)
                for (int i = 0; i < primary.X.Length; i++)
                {
                    double x = PrimaryX(i), y = primary.Y[i];
                    minX = Math.Min(minX, x); maxX = Math.Max(maxX, x);
                    minY = Math.Min(minY, y); maxY = Math.Max(maxY, y);
                }
            if (showLine)
                foreach (var p in linePoints)
                {
                    double x = reverse ? -p.X : p.X;
                    minX = Math.Min(minX, x); maxX = Math.Max(maxX, x);
                    minY = Math.Min(minY, p.Y); maxY = Math.Max(maxY, p.Y);
                }
            if (showPlan)
                for (int i = 0; i < planX.Length; i++)
                {
                    double x = reverse ? -planX[i] : planX[i];
                    minX = Math.Min(minX, x); maxX = Math.Max(maxX, x);
                    minY = Math.Min(minY, planY[i]); maxY = Math.Max(maxY, planY[i]);
                }
            if (showError)
                // 周を切り替えても縮尺が変わらないよう、全周の矢印の先を含める。余白は後で足す200 mmの半分から取る。
                for (int i = 0; i < planX.Length; i++)
                {
                    double x, y;
                    if (!ArrowTip(i, out x, out y)) continue;
                    if (reverse) x = -x;
                    minX = Math.Min(minX, x + 80); maxX = Math.Max(maxX, x - 80);
                    minY = Math.Min(minY, y + 80); maxY = Math.Max(maxY, y - 80);
                }
            double dx = Math.Max(200, maxX - minX + 200), dy = Math.Max(200, maxY - minY + 200);
            minX = minX / 2 + maxX / 2 - dx / 2;
            minY = minY / 2 + maxY / 2 - dy / 2;
            int legendY = Height - Font.Height - 18;
            int plotBottom = legendY - Font.Height - 7;
            var plot = new Rectangle(45, 12, Width - 64, plotBottom - 12);
            scale = Math.Min(plot.Width / dx, plot.Height / dy);
            if (!(scale > 0)) return;
            left = plot.Left + (plot.Width - (float)(dx * scale)) / 2;
            bottom = plot.Bottom - (plot.Height - (float)(dy * scale)) / 2;
            Grid(g, plot);

            if (primary != null)
            {
                // 短い区間ごとに破線の始点がリセットされないよう、一筆で描く。
                var points = new PointF[primary.X.Length];
                for (int i = 0; i < points.Length; i++) points[i] = PointAt(PrimaryX(i), primary.Y[i]);
                using (var pen = new Pen(Palette.Primary, 3.4f))
                {
                    pen.DashPattern = new[] {2.4f, 1.6f};
                    pen.LineJoin = LineJoin.Round;
                    g.SmoothingMode = SmoothingMode.AntiAlias;
                    g.DrawLines(pen, points);
                    g.SmoothingMode = SmoothingMode.None;
                }
            }

            using (var pen = new Pen(Palette.Cyan, 1.7f))
            {
                PointF prior = PointAt(X(0), course.Y[0]);
                if (course.X.Length <= 15000) g.SmoothingMode = SmoothingMode.AntiAlias;
                for (int i = 1; i < course.X.Length; i++)
                {
                    PointF next = PointAt(X(i), course.Y[i]);
                    double ratio = maxSpeed == minSpeed ? 0.5 : (course.Speed[i] - minSpeed) / (maxSpeed - minSpeed);
                    pen.Color = SpeedColor(ratio);
                    g.DrawLine(pen, prior, next);
                    prior = next;
                }
                if (shortcutX != null)
                {
                    pen.Color = Color.FromArgb(175, 202, 225); pen.DashStyle = DashStyle.Dash; pen.Width = 1;
                    prior = PointAt(reverse ? -shortcutX[0] : shortcutX[0], shortcutY[0]);
                    for (int i = 1; i < shortcutX.Length; i++)
                    {
                        PointF point = PointAt(reverse ? -shortcutX[i] : shortcutX[i], shortcutY[i]);
                        g.DrawLine(pen, prior, point);
                        prior = point;
                    }
                }
            }
            if (showLine)
            {
                var points = new List<PointF>();
                using (var pen = new Pen(Color.White, 1.6f))
                {
                    pen.DashPattern = new[] {4f, 2.5f};
                    pen.LineJoin = LineJoin.Round;
                    g.SmoothingMode = SmoothingMode.AntiAlias;
                    for (int i = 0; i < linePoints.Length; i++)
                    {
                        if (line.Samples[i].Break)
                        {
                            if (points.Count > 1) g.DrawLines(pen, points.ToArray());
                            points.Clear();
                        }
                        var p = linePoints[i];
                        points.Add(PointAt(reverse ? -p.X : p.X, p.Y));
                    }
                    if (points.Count > 1) g.DrawLines(pen, points.ToArray());
                    g.SmoothingMode = SmoothingMode.None;
                }
            }
            if (showPlan) DrawPlan(g);
            if (flags != null)
                for (int f = 0; f < flags.Length; f++)
                {
                    if (flags[f] == null) continue;
                    using (var brush = new SolidBrush(FlagColors[f]))
                        for (int i = 0; i < flags[f].Length; i++)
                            if (flags[f][i] > 0)
                            {
                                var point = PointAt(X(i), course.Y[i]);
                                g.FillEllipse(brush, point.X - 3, point.Y - 3, 6, 6);
                            }
                }
            var start = PointAt(X(0), course.Y[0]);
            using (var brush = new SolidBrush(Palette.Text)) g.FillRectangle(brush, start.X - 2, start.Y - 2, 4, 4);
            DrawSpeedLegend(g, legendY, minSpeed, maxSpeed);
        }

        private void DrawSpeedLegend(Graphics g, int y, double min, double max)
        {
            const string speedUnit = "速度 [m/s]";
            const int barHeight = 10, tickHeight = 4;
            int labelY = y + barHeight + tickHeight;
            float unitX = Width - 8 - g.MeasureString(speedUnit, Font).Width;
            TextAt(g, speedUnit, Palette.Muted, unitX, y - Math.Max(0, (Font.Height - barHeight) / 2));

            const int subdivisions = 4;
            double minMeters = min / 1000, maxMeters = max / 1000;
            var speeds = new double[subdivisions + 1];
            var labels = new string[subdivisions + 1];
            var widths = new float[labels.Length];
            float widest = 0;
            for (int i = 0; i < labels.Length; i++)
            {
                double fraction = (double)i / subdivisions;
                double speed = minMeters * (1 - fraction) + maxMeters * fraction;
                speeds[i] = Math.Round(speed, MidpointRounding.AwayFromZero);
                labels[i] = speeds[i].ToString("F0", CultureInfo.InvariantCulture);
                widths[i] = g.MeasureString(labels[i], Font).Width;
                widest = Math.Max(widest, widths[i]);
            }

            int leftEdge = (int)Math.Ceiling(8 + widths[0] / 2);
            int rightEdge = (int)Math.Floor(unitX - 8 - widths[subdivisions] / 2);
            int span = rightEdge - leftEdge;
            if (span < 1) return;
            bool constant = min == max;
            using (var brush = new SolidBrush(SpeedColors[0]))
                for (int x = 0; x <= span; x++)
                {
                    brush.Color = SpeedColor(constant ? 0.5 : (double)x / span);
                    g.FillRectangle(brush, leftEdge + x, y, 1, barHeight);
                }
            bool singleLabel = labels[0] == labels[subdivisions];
            if (!singleLabel && span < (widths[0] + widths[subdivisions]) / 2 + 4) return;
            int step = subdivisions;
            if (!singleLabel && span >= 2 * (widest + 5)) step = subdivisions / 2;
            if (!singleLabel && span >= 4 * (widest + 5)) step = 1;
            double previousSpeed = double.NaN;
            float labelRight = float.NegativeInfinity;
            float finalLabelLeft = rightEdge - widths[subdivisions] / 2;
            using (var pen = new Pen(Palette.Muted))
                for (int i = singleLabel ? subdivisions / 2 : 0; i <= subdivisions; i += step)
                {
                    double fraction = (double)i / subdivisions;
                    bool interior = !singleLabel && i > 0 && i < subdivisions;
                    if (interior)
                    {
                        if (speeds[i] == previousSpeed || speeds[i] == speeds[subdivisions]) continue;
                        fraction = (speeds[i] - minMeters) / (maxMeters - minMeters);
                    }
                    int x = leftEdge + (int)Math.Round(span * fraction);
                    float labelLeft = x - widths[i] / 2;
                    if (interior && (labelLeft < labelRight + 5 || x + widths[i] / 2 + 5 > finalLabelLeft)) continue;
                    g.DrawLine(pen, x, y + barHeight, x, labelY - 1);
                    TextAt(g, labels[i], Palette.Text, labelLeft, labelY);
                    previousSpeed = speeds[i];
                    labelRight = x + widths[i] / 2;
                }
        }

        private void Grid(Graphics g, Rectangle plot)
        {
            double xmin = minX + (plot.Left - left) / scale;
            double xmax = minX + (plot.Right - left) / scale;
            double ymin = minY + (bottom - plot.Bottom) / scale;
            double ymax = minY + (bottom - plot.Top) / scale;
            double rough = 70 / scale;
            double step = Math.Pow(10, Math.Floor(Math.Log10(rough)));
            if (!(step > 0) || !Course.Finite(step)) return;
            double relative = rough / step;
            step *= relative <= 2 ? 2 : relative <= 5 ? 5 : 10;
            const string xUnit = "X [mm]";
            float unitX = Width - 8 - g.MeasureString(xUnit, Font).Width;
            using (var pen = new Pen(Palette.Grid))
            {
                double value = Math.Ceiling(xmin / step) * step;
                for (int i = 0; i < 100 && value <= xmax; i++, value += step)
                {
                    float x = PointAt(value, minY).X;
                    g.DrawLine(pen, x, plot.Top, x, plot.Bottom);
                    string label = Palette.Number(value);
                    if (x - 10 + g.MeasureString(label, Font).Width + 4 <= unitX)
                        TextAt(g, label, Palette.Muted, x - 10, plot.Bottom + 3);
                }
                value = Math.Ceiling(ymin / step) * step;
                for (int i = 0; i < 100 && value <= ymax; i++, value += step)
                {
                    float y = PointAt(minX, value).Y;
                    g.DrawLine(pen, plot.Left, y, plot.Right, y);
                    TextAt(g, Palette.Number(value), Palette.Muted, 1, y - Font.Height * 0.54f);
                }
                g.DrawRectangle(pen, plot);
            }
            TextAt(g, "Y [mm]", Palette.Muted, 1, 1);
            TextAt(g, xUnit, Palette.Muted, unitX, plot.Bottom + 3);
        }

        protected override void DrawSelection(Graphics g)
        {
            if (course == null || Index < 0 || Index >= course.Time.Length || !(scale > 0)) return;
            if (showError) DrawErrorArrows(g);
            var p = PointAt(X(Index), course.Y[Index]);
            using (var brush = new SolidBrush(Palette.Cursor)) g.FillEllipse(brush, p.X - 5, p.Y - 5, 10, 10);
            using (var pen = new Pen(Palette.Text)) g.DrawEllipse(pen, p.X - 5, p.Y - 5, 10, 10);
        }

        protected override void OnMouseDown(MouseEventArgs e)
        {
            base.OnMouseDown(e);
            if (course == null || !(scale > 0) || e.Button != MouseButtons.Left || RowSelected == null) return;
            double x = minX + (e.X - left) / scale, y = minY + (bottom - e.Y) / scale;
            int best = 0;
            double distance = double.PositiveInfinity;
            for (int i = 0; i < course.X.Length; i++)
            {
                double dx = X(i) - x, dy = course.Y[i] - y;
                double d = dx * dx + dy * dy;
                if (d < distance) { distance = d; best = i; }
            }
            RowSelected(best);
        }

        protected override void OnMouseDoubleClick(MouseEventArgs e)
        {
            base.OnMouseDoubleClick(e);
            if (e.Button == MouseButtons.Left && Expanded != null) Expanded();
        }
        protected override void OnMouseWheel(MouseEventArgs e)
        {
            if (RowStepped != null) RowStepped(-3 * Math.Sign(e.Delta));
        }
    }

    internal sealed class PlotSeries
    {
        public readonly double[] Time, Values;
        public readonly Color Color;
        public readonly string Name, Unit;
        public PlotSeries(double[] time, double[] values, Color color, string name, string unit = null)
        {
            Time = time;
            Values = values;
            Color = color;
            Name = name;
            Unit = unit;
        }
    }

    internal sealed class TimePlot : CachedPlot
    {
        private double[] time, cursorTime;
        private PlotSeries[] leftSeries = new PlotSeries[0];
        private PlotSeries rightSeries;
        private string leftName;
        private double windowStart, windowEnd;
        private bool match, dual;
        private Range fullLeft, fullRight;
        private Point? hoverPointer;
        private bool panning, verticalPinned;
        private Point panOrigin;
        private double panWindowStart, panSpan, panLeft, panRight, manualLeft, manualRight;
        public event Action<int> RowSelected;
        public event Action<int> RowStepped;
        public event Action<double, double> ZoomRequested;
        public event Action ResetRequested;
        public event Action PanStarted;
        public event Action<double> PanRequested;

        private Rectangle Plot
        {
            get
            {
                int top = dual ? 22 : 7;
                int verticalPadding = dual ? 47 : 27;
                return new Rectangle(52, top, Math.Max(1, Width - (dual ? 105 : 64)), Math.Max(1, Height - verticalPadding));
            }
        }

        public void SetSeries(double[] time, PlotSeries[] series)
        {
            SetComparison(time, time, series);
        }

        public void SetComparison(double[] time, double[] cursorTime, PlotSeries[] series)
        {
            SetData(time, cursorTime, series, null, null, false, false);
        }

        public void SetAnalysis(double[] time, double[] first, string name, double[] second, string other, bool match)
        {
            var series = first == null ? new PlotSeries[0] : new[] {new PlotSeries(time, first, Palette.Cyan, name)};
            var right = second == null ? null : new PlotSeries(time, second, Palette.Orange, other);
            SetData(time, time, series, name, right, match, true);
        }

        private void SetData(double[] time, double[] cursorTime, PlotSeries[] series, string name, PlotSeries right, bool match, bool dual)
        {
            EndPan();
            verticalPinned = false;
            this.time = time; this.cursorTime = cursorTime; leftSeries = series; rightSeries = right;
            leftName = name; this.match = match; this.dual = dual;
            fullLeft = SeriesBounds(series.Length == 0 ? null : series[0].Values);
            for (int i = 1; i < series.Length; i++)
                fullLeft = fullLeft.Union(SeriesBounds(series[i].Values));
            fullRight = SeriesBounds(right == null ? null : right.Values);
            if (match && series.Length > 0 && right != null)
                fullLeft = fullRight = fullLeft.Union(fullRight);
            Redraw();
        }
        public void SetRange(int start, int end)
        {
            EndPan();
            if (time != null)
            {
                if (start == 0 && end == time.Length - 1) verticalPinned = false;
                SetWindow(time[start], time[end]);
            }
            else SetWindow(0, 0);
        }

        private double FullTimeSpan { get { return time[time.Length - 1] - time[0]; } }
        private bool HasWindow { get { return time != null && windowEnd > windowStart; } }
        private bool CanDrawPlot { get { return HasWindow && Width >= 130 && Height >= 47; } }

        public void SetCursorTime(double[] timestamps)
        {
            cursorTime = timestamps;
            Invalidate();
        }

        public void ResetView()
        {
            if (time != null) SetRange(0, time.Length - 1);
        }

        public void SetWindow(double start, double end)
        {
            windowStart = start;
            windowEnd = end;
            Redraw();
        }

        protected override void DrawBackground(Graphics g)
        {
            if (!CanDrawPlot) return;
            var plot = Plot;
            Range a, b;
            GetDisplayRanges(out a, out b);
            using (var pen = new Pen(Palette.Grid))
            {
                int divisions = plot.Height >= 2 * Font.Height + 4 ? 2 : 1;
                for (int i = 0; i <= divisions; i++)
                {
                    double fraction = (double)i / divisions;
                    float y = plot.Top + (float)(plot.Height * fraction);
                    g.DrawLine(pen, plot.Left, y, plot.Right, y);
                    if (leftSeries.Length > 0) TextAt(g, Palette.Number(a.At(1 - fraction)), Palette.Muted, 1, y - Font.Height / 2f);
                    if (rightSeries != null) TextAt(g, Palette.Number(b.At(1 - fraction)), Palette.Orange, plot.Right + 3, y - Font.Height / 2f);
                }
                double rough = (windowEnd - windowStart) / 5;
                double step = Math.Pow(10, Math.Floor(Math.Log10(rough)));
                if (step > 0)
                {
                    double multiple = rough / step;
                    step *= multiple <= 2 ? 2 : multiple <= 5 ? 5 : 10;
                    double tick = Math.Ceiling(windowStart / step) * step;
                    for (int i = 0; i < 10 && tick <= windowEnd; i++, tick += step)
                    {
                        float x = TimePixel(plot, tick);
                        g.DrawLine(pen, x, plot.Top, x, plot.Bottom);
                        string label = Palette.Number(tick) + " s";
                        float textX = Math.Min(Width - g.MeasureString(label, Font).Width - 2, x - 10);
                        TextAt(g, label, Palette.Muted, textX, plot.Bottom + 3);
                    }
                }
                g.DrawRectangle(pen, plot);
            }
            if (dual) TextAt(g, (leftName ?? "") + (leftSeries.Length == 0 && rightSeries == null ? "  —" : ""), Palette.Cyan, plot.Left, 2);
            if (rightSeries != null)
            {
                float x = Math.Max(plot.Left, plot.Right - g.MeasureString(rightSeries.Name, Font).Width);
                TextAt(g, rightSeries.Name, Palette.Orange, x, 2);
            }
            GraphicsState state = g.Save();
            g.SetClip(plot);
            foreach (var series in leftSeries)
                DrawSeries(g, plot, series, a);
            if (rightSeries != null) DrawSeries(g, plot, rightSeries, b);
            g.Restore(state);
        }

        private void GetDisplayRanges(out Range left, out Range right)
        {
            left = fullLeft;
            right = fullRight;
            double span = windowEnd - windowStart;
            // Use the same fractional span on X and Y so the full-view shape is preserved.
            double ratio = span / FullTimeSpan;
            if (!(ratio > 0 && ratio < 1)) return;
            if (verticalPinned)
            {
                if (leftSeries.Length > 0) left = fullLeft.ZoomedAt(ratio, manualLeft);
                if (rightSeries != null) right = match && leftSeries.Length > 0 ? left : fullRight.ZoomedAt(ratio, manualRight);
                return;
            }
            double center = windowStart + span * 0.5;
            double low = double.PositiveInfinity, high = double.NegativeInfinity;
            foreach (var series in leftSeries)
            {
                if (center < series.Time[0] || center > series.Time[series.Time.Length - 1]) continue;
                double value = CenterValue(series.Time, series.Values, center);
                low = Math.Min(low, value); high = Math.Max(high, value);
            }
            if (low <= high) left = fullLeft.Zoomed(ratio, low * 0.5 + high * 0.5);
            if (rightSeries != null)
                right = match && leftSeries.Length > 0 ? left : fullRight.Zoomed(ratio, CenterValue(rightSeries.Time, rightSeries.Values, center));
        }

        public void PinVerticalRange()
        {
            if (verticalPinned || !HasWindow) return;
            GetVerticalCenters(out manualLeft, out manualRight);
            verticalPinned = true;
        }

        private void GetVerticalCenters(out double leftCenter, out double rightCenter)
        {
            Range left, right;
            GetDisplayRanges(out left, out right);
            leftCenter = fullLeft.Fraction(left.At(0.5));
            rightCenter = fullRight.Fraction(right.At(0.5));
        }

        private static double CenterValue(double[] timestamps, double[] values, double center)
        {
            int index = Array.BinarySearch(timestamps, center);
            return index >= 0 ? values[index] : Interpolate(timestamps, values, ~index - 1, center);
        }

        private void DrawSeries(Graphics g, Rectangle box, PlotSeries series, Range range)
        {
            var timestamps = series.Time;
            var values = series.Values;
            if (windowEnd <= timestamps[0] || windowStart >= timestamps[timestamps.Length - 1]) return;
            int left = Array.BinarySearch(timestamps, windowStart), right = Array.BinarySearch(timestamps, windowEnd);
            int from = left >= 0 ? left : Math.Max(0, ~left - 1);
            int to = right >= 0 ? right : Math.Min(timestamps.Length - 1, ~right);
            using (var pen = new Pen(series.Color, 1.25f))
            {
                int next = from;
                float previousX = 0;
                double previousY = 0;
                bool hasPrevious = false;
                // Aggregate each screen column into a min/max span so narrow peaks survive.
                while (next <= to)
                {
                    int x = Pixel(box, timestamps[next]);
                    double head = VisibleValue(timestamps, values, next), tail = head, low = head, high = head;
                    next++;
                    while (next <= to && Pixel(box, timestamps[next]) == x)
                    {
                        tail = VisibleValue(timestamps, values, next++);
                        low = Math.Min(low, tail); high = Math.Max(high, tail);
                    }
                    if (hasPrevious) DrawClippedLine(g, pen, box, previousX, previousY, x, range.Pixel(box, head));
                    if (low != high) DrawClippedLine(g, pen, box, x, range.Pixel(box, low), x, range.Pixel(box, high));
                    previousX = x; previousY = range.Pixel(box, tail);
                    hasPrevious = true;
                }
            }
        }

        private static void DrawClippedLine(Graphics g, Pen pen, Rectangle box, float x0, double y0, float x1, double y1)
        {
            double top = box.Top, bottom = box.Bottom - 1;
            if ((y0 < top && y1 < top) || (y0 > bottom && y1 > bottom)) return;
            if (y0 < top || y0 > bottom)
            {
                double edge = y0 < top ? top : bottom;
                x0 += (float)((x1 - x0) * ((edge - y0) / (y1 - y0)));
                y0 = edge;
            }
            if (y1 < top || y1 > bottom)
            {
                double edge = y1 < top ? top : bottom;
                x1 += (float)((x0 - x1) * ((edge - y1) / (y0 - y1)));
                y1 = edge;
            }
            g.DrawLine(pen, x0, (float)y0, x1, (float)y1);
        }

        private int Pixel(Rectangle box, double timestamp)
        {
            return (int)TimePixel(box, Math.Max(windowStart, Math.Min(windowEnd, timestamp)));
        }

        private float TimePixel(Rectangle box, double timestamp)
        {
            return box.Left + (float)((timestamp - windowStart) / (windowEnd - windowStart) * (box.Width - 1));
        }

        private double VisibleValue(double[] timestamps, double[] values, int index)
        {
            if (timestamps[index] < windowStart) return Interpolate(timestamps, values, index, windowStart);
            if (timestamps[index] > windowEnd) return Interpolate(timestamps, values, index - 1, windowEnd);
            return values[index];
        }

        private static double Interpolate(double[] timestamps, double[] values, int left, double timestamp)
        {
            double fraction = (timestamp - timestamps[left]) / (timestamps[left + 1] - timestamps[left]);
            return values[left] * (1 - fraction) + values[left + 1] * fraction;
        }

        private static Range SeriesBounds(double[] values)
        {
            if (values == null || values.Length == 0) return new Range(-1, 1);
            double min = values[0], max = min;
            for (int i = 1; i < values.Length; i++)
            {
                double value = values[i];
                min = Math.Min(min, value); max = Math.Max(max, value);
            }
            double pad = Math.Max(1e-9, Math.Max(Math.Abs(min), Math.Abs(max)) * 0.001);
            return new Range(Math.Max(-double.MaxValue, min - pad), Math.Min(double.MaxValue, max + pad));
        }

        private struct Range
        {
            public readonly double Min, Max;
            public Range(double min, double max) { Min = min; Max = max; }
            public Range Union(Range other) { return new Range(Math.Min(Min, other.Min), Math.Max(Max, other.Max)); }
            public double At(double fraction) { return Min * (1 - fraction) + Max * fraction; }
            public Range Zoomed(double ratio, double value)
            {
                return ZoomedAt(ratio, Fraction(value));
            }
            public Range ZoomedAt(double ratio, double position)
            {
                double half = ratio * 0.5;
                double center = Math.Max(half, Math.Min(1 - half, position));
                double min = At(center - half), max = At(center + half);
                return min < max ? new Range(min, max) : this;
            }
            public double Fraction(double value)
            {
                double width = Max - Min;
                return Course.Finite(width) ? (value - Min) / width
                    : (value * 0.5 - Min * 0.5) / (Max * 0.5 - Min * 0.5);
            }
            public double Pixel(Rectangle box, double value)
            {
                double fraction = Math.Max(-1e12, Math.Min(1e12, Fraction(value)));
                return box.Bottom - 1 - fraction * Math.Max(0, box.Height - 1);
            }
        }

        protected override void DrawSelection(Graphics g)
        {
            if (!CanDrawPlot) return;
            var box = Plot;
            if (cursorTime != null && Index >= 0 && Index < cursorTime.Length
                && cursorTime[Index] >= windowStart && cursorTime[Index] <= windowEnd)
            {
                float x = TimePixel(box, cursorTime[Index]);
                using (var pen = new Pen(Palette.Cursor))
                    g.DrawLine(pen, x, box.Top, x, box.Bottom);
            }
            if (hoverPointer.HasValue && box.Contains(hoverPointer.Value))
            {
                var pointer = hoverPointer.Value;
                var sample = FindHoverSample(box, pointer);
                if (sample.Series != null) DrawHoverSample(g, pointer, sample);
            }
        }

        private struct HoverSample
        {
            public PlotSeries Series;
            public int Index;
            public PointF Location;
            public double DistanceSquared;
        }

        private HoverSample FindHoverSample(Rectangle box, Point pointer)
        {
            const int radius = 12;
            var nearest = new HoverSample {DistanceSquared = radius * radius};
            double start = TimeAtX(pointer.X - radius);
            // Drawing rounds X down to a whole pixel, so include the rest of the last pixel column.
            double end = TimeAtX(pointer.X + radius + 1);
            Range left, right;
            GetDisplayRanges(out left, out right);
            foreach (var series in leftSeries)
                FindSeriesSample(series, left, box, pointer, start, end, ref nearest);
            if (rightSeries != null)
                FindSeriesSample(rightSeries, right, box, pointer, start, end, ref nearest);
            return nearest;
        }

        private void FindSeriesSample(PlotSeries series, Range range, Rectangle box, Point pointer,
            double start, double end, ref HoverSample nearest)
        {
            var timestamps = series.Time;
            if (windowEnd <= timestamps[0] || windowStart >= timestamps[timestamps.Length - 1]) return;
            int first = Array.BinarySearch(timestamps, start);
            if (first < 0) first = ~first;
            for (int i = first; i < timestamps.Length && timestamps[i] <= end; i++)
            {
                int x = Pixel(box, timestamps[i]);
                double dx = x - pointer.X;
                if (dx * dx >= nearest.DistanceSquared) continue;
                double y = range.Pixel(box, series.Values[i]);
                if (!(y >= box.Top && y <= box.Bottom - 1)) continue;
                double dy = y - pointer.Y;
                double distance = dx * dx + dy * dy;
                if (distance >= nearest.DistanceSquared) continue;
                nearest = new HoverSample {Series = series, Index = i, Location = new PointF(x, (float)y), DistanceSquared = distance};
                if (distance == 0) return;
            }
        }

        private void DrawHoverSample(Graphics g, Point pointer, HoverSample sample)
        {
            var series = sample.Series;
            using (var pen = new Pen(series.Color, 2))
            using (var brush = new SolidBrush(Palette.Inset))
            {
                var marker = new RectangleF(sample.Location.X - 4, sample.Location.Y - 4, 8, 8);
                g.FillEllipse(brush, marker);
                g.DrawEllipse(pen, marker);

                string value = string.Format(CultureInfo.InvariantCulture, "{0:G12} s    値 {1:G12}",
                    series.Time[sample.Index], series.Values[sample.Index]);
                if (series.Unit != null) value += " " + series.Unit;
                const int padding = 6, gap = 14;
                const TextFormatFlags flags = TextFormatFlags.SingleLine | TextFormatFlags.NoPrefix;
                var available = new Size(int.MaxValue, int.MaxValue);
                var nameSize = TextRenderer.MeasureText(g, series.Name, Font, available, flags);
                var valueSize = TextRenderer.MeasureText(g, value, Font, available, flags);
                int width = Math.Min(Width - 2, Math.Max(nameSize.Width, valueSize.Width) + padding * 2);
                int height = nameSize.Height + valueSize.Height + padding * 2;
                int x = pointer.X + gap, y = pointer.Y + gap;
                if (x + width >= Width) x = pointer.X - gap - width;
                if (y + height >= Height) y = pointer.Y - gap - height;
                x = Math.Max(0, Math.Min(Width - width - 1, x));
                y = Math.Max(0, Math.Min(Height - height - 1, y));
                g.FillRectangle(brush, x, y, width, height);
                g.DrawRectangle(pen, x, y, width, height);
                TextRenderer.DrawText(g, series.Name, Font,
                    new Rectangle(x + padding, y + padding, width - padding * 2, nameSize.Height), series.Color, flags | TextFormatFlags.EndEllipsis);
                TextRenderer.DrawText(g, value, Font,
                    new Rectangle(x + padding, y + padding + nameSize.Height, width - padding * 2, valueSize.Height), Palette.Text, flags | TextFormatFlags.EndEllipsis);
            }
        }

        private void SetHoverPointer(Point? pointer)
        {
            if (pointer == hoverPointer) return;
            hoverPointer = pointer;
            Invalidate();
        }

        private double TimeAtX(int x)
        {
            return windowStart + (windowEnd - windowStart) * HorizontalFraction(x, Plot);
        }

        private static double HorizontalFraction(int x, Rectangle box)
        {
            return Math.Max(0, Math.Min(1, (double)(x - box.Left) / Math.Max(1, box.Width - 1)));
        }

        public bool ZoomAtPointer(Point pointer, int delta)
        {
            var box = Plot;
            if (!HasWindow || panning || delta == 0 || !box.Contains(pointer) || ZoomRequested == null) return false;
            const double wheelDelta = 120;
            double span = windowEnd - windowStart;
            double full = FullTimeSpan;
            double newSpan = Math.Min(full, Math.Max(Math.Min(0.001, full), span * Math.Pow(0.65, delta / wheelDelta)));
            if (newSpan == span) return true;
            if (newSpan >= full * (1 - 1e-12))
            {
                if (ResetRequested != null) ResetRequested();
                return true;
            }

            double xFraction = HorizontalFraction(pointer.X, box);
            double yFraction = (box.Bottom - 1 - pointer.Y) / (double)Math.Max(1, box.Height - 1);
            double start = Math.Max(time[0], Math.Min(time[time.Length - 1] - newSpan,
                windowStart + (span - newSpan) * xFraction));
            Range left, right;
            GetDisplayRanges(out left, out right);
            double centerOffset = (0.5 - yFraction) * (newSpan / full);
            manualLeft = fullLeft.Fraction(left.At(yFraction)) + centerOffset;
            manualRight = fullRight.Fraction(right.At(yFraction)) + centerOffset;
            verticalPinned = true;
            ZoomRequested(start, newSpan);
            return true;
        }

        private void SelectX(int x)
        {
            if (cursorTime == null || RowSelected == null) return;
            double selected = TimeAtX(x);
            if (selected >= cursorTime[0] && selected <= cursorTime[cursorTime.Length - 1])
                RowSelected(Course.NearestTime(cursorTime, selected));
        }
        protected override void OnMouseDown(MouseEventArgs e)
        {
            base.OnMouseDown(e);
            SetHoverPointer(null);
            if (!HasWindow) return;
            if (e.Button == MouseButtons.Middle)
            {
                double span = windowEnd - windowStart;
                if (!Plot.Contains(e.Location) || span >= FullTimeSpan) return;
                if (PanStarted != null) PanStarted();
                panOrigin = e.Location;
                panWindowStart = windowStart;
                panSpan = span;
                GetVerticalCenters(out panLeft, out panRight);
                panning = true;
                Cursor = Cursors.SizeAll;
                Capture = true;
                return;
            }
            if (e.Button == MouseButtons.Right && ResetRequested != null) ResetRequested();
            else if (e.Button == MouseButtons.Left && Plot.Contains(e.Location)) SelectX(e.X);
        }
        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e);
            if (panning)
            {
                if ((e.Button & MouseButtons.Middle) == 0) { EndPan(); return; }
                var plot = Plot;
                double dx = (e.X - panOrigin.X) / (double)Math.Max(1, plot.Width - 1);
                double dy = (e.Y - panOrigin.Y) / (double)Math.Max(1, plot.Height - 1);
                double ratio = panSpan / FullTimeSpan;
                double half = ratio * 0.5;
                manualLeft = Math.Max(half, Math.Min(1 - half, panLeft + dy * ratio));
                manualRight = Math.Max(half, Math.Min(1 - half, panRight + dy * ratio));
                verticalPinned = true;
                if (PanRequested != null) PanRequested(panWindowStart - dx * panSpan);
                Redraw();
                return;
            }
            bool insidePlot = CanDrawPlot && Plot.Contains(e.Location);
            SetHoverPointer(e.Button == MouseButtons.None && insidePlot ? (Point?)e.Location : null);
            if (HasWindow && e.Button == MouseButtons.Left && Plot.Contains(e.Location)) SelectX(e.X);
        }
        protected override void OnMouseUp(MouseEventArgs e)
        {
            base.OnMouseUp(e);
            if (e.Button == MouseButtons.Middle) EndPan();
            if (!panning && CanDrawPlot && Plot.Contains(e.Location)) SetHoverPointer(e.Location);
        }
        protected override void OnMouseLeave(EventArgs e)
        {
            base.OnMouseLeave(e);
            SetHoverPointer(null);
        }
        protected override void OnVisibleChanged(EventArgs e)
        {
            base.OnVisibleChanged(e);
            if (!Visible) SetHoverPointer(null);
        }
        protected override void OnMouseCaptureChanged(EventArgs e)
        {
            base.OnMouseCaptureChanged(e);
            if (!Capture) EndPan();
        }
        private void EndPan()
        {
            if (!panning) return;
            panning = false;
            Cursor = Cursors.Default;
            if (Capture) Capture = false;
        }
        protected override void OnMouseWheel(MouseEventArgs e)
        {
            if (panning || !HasWindow) return;
            if ((ModifierKeys & Keys.Control) != 0) ZoomAtPointer(e.Location, e.Delta);
            else if (RowStepped != null) RowStepped(-3 * Math.Sign(e.Delta));
        }
    }

    internal sealed class SeekBar : Control
    {
        private const int PageStep = 5;
        private readonly Timer pageTimer = new Timer();
        private int maximum, value, dragOffset, pageDirection, wheelRemainder;
        private bool dragging;

        public event Action<int> RowSelected;

        public SeekBar()
        {
            SetStyle(ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.AllPaintingInWmPaint
                | ControlStyles.ResizeRedraw | ControlStyles.Selectable, true);
            BackColor = Palette.Background;
            TabStop = true;
            AccessibleRole = AccessibleRole.Slider;
            pageTimer.Tick += (s, e) => {
                if (Math.Sign(PointToClient(MousePosition).X - ThumbX) == pageDirection)
                    SelectValue(value + pageDirection * PageStep);
                pageTimer.Interval = 70;
            };
        }

        private int ThumbWidth { get { return Math.Max(8, Font.Height / 2); } }
        private int TrackLeft { get { return ThumbWidth / 2 + 4; } }
        private int TrackWidth { get { return Math.Max(1, Width - 2 * TrackLeft); } }
        private int ThumbX { get { return TrackLeft + (maximum == 0 ? 0 : (int)Math.Round(TrackWidth * (double)value / maximum)); } }

        public void SetPosition(int lastRow, int row)
        {
            row = Math.Max(0, Math.Min(lastRow, row));
            if (maximum == lastRow && value == row) return;
            maximum = lastRow;
            value = row;
            Invalidate();
            if (IsHandleCreated) AccessibilityNotifyClients(AccessibleEvents.ValueChange, -1);
        }

        public void MoveTo(int row) { SetPosition(maximum, row); }

        private void SelectValue(int row)
        {
            row = Math.Max(0, Math.Min(maximum, row));
            if (Enabled && row != value && RowSelected != null) RowSelected(row);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            int centerY = Height / 2;
            int thumbHeight = Math.Max(12, Font.Height - 3);
            using (var rail = new SolidBrush(Palette.Grid))
            using (var thumb = new SolidBrush(Enabled ? Palette.Cyan : Palette.Grid))
            {
                e.Graphics.FillRectangle(rail, TrackLeft, centerY - 2, TrackWidth, 4);
                e.Graphics.FillRectangle(thumb, ThumbX - ThumbWidth / 2, centerY - thumbHeight / 2, ThumbWidth, thumbHeight);
            }
            if (Focused && ShowFocusCues)
                ControlPaint.DrawFocusRectangle(e.Graphics, Rectangle.Inflate(ClientRectangle, -2, -2), Palette.Muted, BackColor);
        }

        protected override void OnGotFocus(EventArgs e) { base.OnGotFocus(e); Invalidate(); }
        protected override void OnLostFocus(EventArgs e) { base.OnLostFocus(e); Invalidate(); }

        protected override void OnMouseDown(MouseEventArgs e)
        {
            base.OnMouseDown(e);
            if (e.Button != MouseButtons.Left) return;
            Focus();
            Capture = true;
            dragOffset = e.X - ThumbX;
            dragging = Math.Abs(dragOffset) <= ThumbWidth / 2 + 2;
            if (dragging) return;
            pageDirection = Math.Sign(dragOffset);
            SelectValue(value + pageDirection * PageStep);
            pageTimer.Interval = 400;
            pageTimer.Start();
        }

        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e);
            if (!dragging || !Capture) return;
            double fraction = (double)(e.X - dragOffset - TrackLeft) / TrackWidth;
            SelectValue((int)Math.Round(Math.Max(0, Math.Min(1, fraction)) * maximum));
        }

        protected override void OnMouseUp(MouseEventArgs e)
        {
            base.OnMouseUp(e);
            if (e.Button == MouseButtons.Left) Capture = false;
        }

        protected override void OnMouseCaptureChanged(EventArgs e)
        {
            base.OnMouseCaptureChanged(e);
            if (Capture) return;
            dragging = false;
            pageTimer.Stop();
        }

        protected override void OnMouseWheel(MouseEventArgs e)
        {
            base.OnMouseWheel(e);
            wheelRemainder += e.Delta;
            int steps = wheelRemainder / SystemInformation.MouseWheelScrollDelta;
            wheelRemainder %= SystemInformation.MouseWheelScrollDelta;
            SelectValue(value + steps);
        }

        protected override bool IsInputKey(Keys keyData)
        {
            switch (keyData)
            {
                case Keys.Left: case Keys.Right: case Keys.Up: case Keys.Down:
                case Keys.PageUp: case Keys.PageDown: case Keys.Home: case Keys.End:
                    return true;
                default: return base.IsInputKey(keyData);
            }
        }

        protected override void OnKeyDown(KeyEventArgs e)
        {
            base.OnKeyDown(e);
            if (e.Handled || e.Modifiers != Keys.None) return;
            switch (e.KeyCode)
            {
                case Keys.Left: case Keys.Up: SelectValue(value - 1); break;
                case Keys.Right: case Keys.Down: SelectValue(value + 1); break;
                case Keys.PageUp: SelectValue(value - PageStep); break;
                case Keys.PageDown: SelectValue(value + PageStep); break;
                case Keys.Home: SelectValue(0); break;
                case Keys.End: SelectValue(maximum); break;
                default: return;
            }
            e.Handled = true;
        }

        protected override AccessibleObject CreateAccessibilityInstance() { return new SeekAccessibleObject(this); }

        private sealed class SeekAccessibleObject : ControlAccessibleObject
        {
            private readonly SeekBar owner;
            public SeekAccessibleObject(SeekBar owner) : base(owner) { this.owner = owner; }
            public override string Value
            {
                get { return owner.Enabled ? (owner.value + 1).ToString(CultureInfo.InvariantCulture) : ""; }
                set
                {
                    int row;
                    if (int.TryParse(value, out row) && row > 0) owner.SelectValue(row - 1);
                }
            }
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing) pageTimer.Dispose();
            base.Dispose(disposing);
        }
    }

    internal sealed class SensorView : Control
    {
        private const int RowsEachSide = 3;
        private double[][] values;
        private Course course;
        private int selected;

        public SensorView()
        {
            SetStyle(ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.AllPaintingInWmPaint, true);
            BackColor = Palette.Surface;
        }
        public void SetData(LogData log, Course course)
        {
            this.course = course;
            values = new double[10][];
            for (int i = 0; i < 10; i++) values[i] = log == null ? null : log.Column("lSensorCari" + i);
            Invalidate();
        }
        public void SelectRow(int row) { selected = row; Invalidate(); }
        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics;
            using (var label = new SolidBrush(Palette.Muted))
            using (var color = new SolidBrush(Color.Gray))
            using (var cursor = new Pen(Palette.Cursor, 1.3f))
            {
                g.DrawString("ラインセンサー  0: 黒 / 4096: 白", Font, label, 10, 3);
                const int rowCount = RowsEachSide * 2 + 1;
                int headerY = Font.Height + 5, rowsY = headerY + Font.Height + 3;
                int rowHeight = (Height - rowsY - 4) / rowCount;
                if (Width < 150 || rowHeight < Math.Max(9, Font.Height - 2) || values == null || course == null) return;
                int x0 = 95, cell = (Width - x0 - 12) / 10;
                for (int k = 0; k < 10; k++) g.DrawString(k.ToString(), Font, label, x0 + k * cell + cell / 2 - 4, headerY);
                for (int i = 0; i < rowCount; i++)
                {
                    int row = selected + RowsEachSide - i, y = rowsY + rowHeight * i;
                    bool valid = row >= 0 && row < course.Time.Length;
                    g.DrawString(valid ? course.Time[row].ToString("0.000", CultureInfo.InvariantCulture) + " s" : "—",
                        Font, label, 10, y + (rowHeight - Font.Height) / 2);
                    for (int j = 0; j < 10; j++)
                    {
                        int gray = valid && values[j] != null
                            ? (int)(Math.Max(0, Math.Min(4096, values[j][row])) * (255.0 / 4096)) : 93;
                        color.Color = Color.FromArgb(gray, gray, gray);
                        g.FillRectangle(color, x0 + cell * j, y, cell - 1, rowHeight - 1);
                    }
                    if (i == RowsEachSide) g.DrawRectangle(cursor, x0 - 1, y - 1, cell * 10, rowHeight);
                }
            }
        }
    }
}
