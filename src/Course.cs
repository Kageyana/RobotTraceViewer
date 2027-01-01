using System;
using System.Collections.Generic;
using System.Globalization;

namespace RobotTraceViewer
{
    internal sealed class Equation
    {
        private delegate double Value(Dictionary<string, double[]> columns, int index);
        private readonly HashSet<string> names;
        private readonly Value value;
        private Equation(Value value, HashSet<string> names) { this.value = value; this.names = names; }

        public static Equation Compile(string expression)
        {
            if (string.IsNullOrWhiteSpace(expression) || expression.Length > 512 || expression.IndexOf('\0') >= 0)
                throw new FormatException("換算式は1～512文字で入力してください。");
            return new Parser(expression).Parse();
        }

        public double[] Evaluate(LogData log, double[] unwrappedCntlog)
        {
            var columns = new Dictionary<string, double[]>(StringComparer.Ordinal);
            foreach (string name in names)
            {
                var column = name == "cntlog" && unwrappedCntlog != null ? unwrappedCntlog : log.Column(name);
                if (column == null) throw new FormatException("換算式の列がありません: " + name);
                columns.Add(name, column);
            }
            var result = new double[log.Count];
            for (int i = 0; i < result.Length; i++)
            {
                try { result[i] = value(columns, i); }
                catch (ArithmeticException)
                {
                    throw new FormatException("換算式でゼロ除算または数値範囲超過が発生しました (データ行 " + (i + 1) + ")。");
                }
            }
            return result;
        }

        private sealed class Parser
        {
            private readonly string text;
            private readonly HashSet<string> names = new HashSet<string>(StringComparer.Ordinal);
            private int position;
            private int depth;
            public Parser(string text) { this.text = text; }

            public Equation Parse()
            {
                Value parsed = Sum();
                if (Peek() != '\0') throw Error();
                return new Equation(parsed, names);
            }

            private char Peek()
            {
                while (position < text.Length && char.IsWhiteSpace(text[position])) position++;
                return position < text.Length ? text[position] : '\0';
            }

            private FormatException Error()
            {
                return new FormatException("換算式の " + (position + 1) + " 文字目付近を確認してください。");
            }

            private Value Sum() { return Binary(Product, '+', '-'); }
            private Value Product() { return Binary(Atom, '*', '/'); }

            private Value Binary(Func<Value> read, char first, char second)
            {
                Value value = read();
                for (char op = Peek(); op == first || op == second; op = Peek())
                {
                    position++;
                    value = Operation(value, read(), op);
                }
                return value;
            }

            private static Value Operation(Value left, Value right, char op)
            {
                return (columns, index) => {
                    double a = left(columns, index), b = right(columns, index), result;
                    switch (op)
                    {
                        case '+': result = a + b; break;
                        case '-': result = a - b; break;
                        case '*': result = a * b; break;
                        default: result = a / b; break;
                    }
                    if (!Course.Finite(result)) throw new ArithmeticException();
                    return result;
                };
            }

            private Value Atom()
            {
                if (++depth > 32) throw Error();
                try
                {
                    char c = Peek();
                    if (c == '+' || c == '-')
                    {
                        position++;
                        Value inner = Atom();
                        return c == '+' ? inner : (Value)((columns, index) => -inner(columns, index));
                    }
                    if (c == '(')
                    {
                        position++;
                        Value inner = Sum();
                        if (Peek() != ')') throw Error();
                        position++;
                        return inner;
                    }
                    int start = position;
                    if (IsLetter(c))
                    {
                        position++;
                        while (position < text.Length && (IsLetter(text[position]) || IsDigit(text[position]))) position++;
                        string name = text.Substring(start, position - start);
                        names.Add(name);
                        return (columns, index) => columns[name][index];
                    }
                    while (position < text.Length && IsDigit(text[position])) position++;
                    if (position < text.Length && text[position] == '.')
                    {
                        position++;
                        while (position < text.Length && IsDigit(text[position])) position++;
                    }
                    if (position > start && position < text.Length && (text[position] == 'e' || text[position] == 'E'))
                    {
                        position++;
                        if (position < text.Length && (text[position] == '+' || text[position] == '-')) position++;
                        while (position < text.Length && IsDigit(text[position])) position++;
                    }
                    double constant;
                    if (!double.TryParse(text.Substring(start, position - start), NumberStyles.Float,
                        CultureInfo.InvariantCulture, out constant) || !Course.Finite(constant)) throw Error();
                    return (columns, index) => constant;
                }
                finally { depth--; }
            }

            private static bool IsDigit(char c) { return c >= '0' && c <= '9'; }
            private static bool IsLetter(char c)
            {
                return c == '_' || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
            }
        }
    }

    internal sealed class Course
    {
        private const string RecordedAngleColumn = "imuAngle_Z";
        public readonly SensorTrajectory.Result Sensor;
        public readonly WhiteLine.HeadingAdjustment Adjustment;
        public readonly double[] Time, Speed, Distance, X, Y;
        public readonly string TimeEquation, SpeedEquation, AngularSource, CorrectionInfo;
        public readonly bool UsesRecordedAngle;
        private const string CorrectedX = "xCorrected", CorrectedY = "yCorrected";

        private Course(double[] time, double[] speed, double[] distance, double[] x, double[] y,
            string timeEquation, string speedEquation, string gyroEquation, bool usesRecordedAngle, string correctionInfo, SensorTrajectory.Result sensor, WhiteLine.HeadingAdjustment adjustment)
        {
            Time = time; Speed = speed; Distance = distance; X = x; Y = y;
            TimeEquation = timeEquation;
            SpeedEquation = speedEquation;
            UsesRecordedAngle = usesRecordedAngle;
            CorrectionInfo = correctionInfo;
            Sensor = sensor;
            Adjustment = adjustment;
            AngularSource = usesRecordedAngle ? RecordedAngleColumn : gyroEquation;
        }

        public static bool HasCorrected(LogData log) { return HasStoredCorrection(log) || WheelTrajectory.Available(log); }

        public static bool HasStoredCorrection(LogData log) { return log.Has(CorrectedX) && log.Has(CorrectedY); }

        // 機体がPATH系走行で追従した計画経路の、各行に対応する点。記録がなければfalse。
        public static bool ReadPlan(LogData log, double rotationDegrees, out double[] x, out double[] y)
        {
            x = y = null;
            double[] sourceX = log.Column("pathPlanX_mm"), sourceY = log.Column("pathPlanY_mm");
            if (sourceX == null || sourceY == null) return false;
            // 停止後の座標の書き込みが済んでいないログは、全行が0になる。
            bool recorded = false;
            for (int i = 0; i < sourceX.Length && !recorded; i++) recorded = sourceX[i] != 0 || sourceY[i] != 0;
            if (!recorded || sourceX.Length < 2) return false;
            x = new double[sourceX.Length];
            y = new double[sourceY.Length];
            Rotate(sourceX, sourceY, rotationDegrees * Math.PI / 180.0, x, y);
            return true;
        }

        // ログの座標（右X・前方Y、mm）を、表示の向きへ回す。
        private static void Rotate(double[] sourceX, double[] sourceY, double rotation, double[] x, double[] y)
        {
            double cos = Math.Cos(rotation), sin = Math.Sin(rotation);
            for (int i = 0; i < x.Length; i++)
            {
                x[i] = sourceX[i] * cos + sourceY[i] * sin;
                y[i] = sourceY[i] * cos - sourceX[i] * sin;
            }
        }

        public static bool Finite(double value) { return !double.IsInfinity(value) && !double.IsNaN(value); }
        public static bool IsAuto(string equation)
        {
            return string.IsNullOrWhiteSpace(equation) || string.Equals(equation.Trim(), "auto", StringComparison.OrdinalIgnoreCase);
        }

        public static Course Build(LogData log, ViewerSettings settings, double rotationDegrees, bool allowCorrected = true, bool allowHeading = true)
        {
            string gyroEquation = IsAuto(settings.Gyro) ? "gyroVal_Z" : settings.Gyro;
            bool diff = settings.Diff, radians = settings.Radians;
            double gyroScale = settings.Scale;
            string timeEquation, speedEquation;
            var time = ReadTime(log, settings.Time, out timeEquation);
            var input = ReadSpeedInput(log, settings.Speed, diff, out speedEquation);
            int count = log.Count;
            var speed = diff ? new double[count] : input;
            var distance = diff ? input : new double[count];
            for (int i = 1; i < count; i++)
            {
                double dt = time[i] - time[i - 1];
                if (diff) speed[i - 1] = (distance[i] - distance[i - 1]) / dt;
                else distance[i] = distance[i - 1] + (speed[i - 1] * 0.5 + speed[i] * 0.5) * dt;
            }
            if (diff) speed[count - 1] = speed[count - 2];

            var angle = log.Column(RecordedAngleColumn);
            var gyro = angle == null ? Equation.Compile(gyroEquation).Evaluate(log, null) : null;
            var x = new double[count];
            var y = new double[count];
            double radiansPerDegree = Math.PI / 180.0;
            double rotation = rotationDegrees * radiansPerDegree;
            double heading = 0, oldHeading = 0, oldDistance = 0, oldVx = 0, oldVy = 0;
            double gyroFactor = gyroScale * (radians ? 1 : radiansPerDegree);
            double px = 0, py = 0;
            for (int i = 0; i < count; i++)
            {
                double dt = i == 0 ? 0 : time[i] - time[i - 1];
                if (angle != null) heading = angle[i] * radiansPerDegree * gyroScale;
                else if (i > 0) heading += (gyro[i - 1] * 0.5 + gyro[i] * 0.5) * gyroFactor * dt;
                if (angle != null || diff)
                {
                    double step = distance[i] - oldDistance;
                    double mid = oldHeading * 0.5 + heading * 0.5 + rotation;
                    px += step * Math.Sin(mid);
                    py += step * Math.Cos(mid);
                }
                else
                {
                    double vx = speed[i] * Math.Sin(heading + rotation);
                    double vy = speed[i] * Math.Cos(heading + rotation);
                    px += (oldVx * 0.5 + vx * 0.5) * dt;
                    py += (oldVy * 0.5 + vy * 0.5) * dt;
                    oldVx = vx;
                    oldVy = vy;
                }
                if (!Finite(px) || !Finite(py) || !Finite(heading) || !Finite(speed[i]) || !Finite(distance[i]))
                    throw new FormatException("軌跡計算で数値範囲を超えました (データ行 " + (i + 1) + ")。");
                x[i] = px; y[i] = py;
                oldHeading = heading; oldDistance = distance[i];
            }
            string correctionInfo = null;
            SensorTrajectory.Result sensor = null;
            bool stored = allowCorrected && settings.ShowCorrected && HasStoredCorrection(log);
            var adjustment = allowHeading && !stored ? new WhiteLine.HeadingAdjustment(log,
                settings.LegacyHeading, settings.LearnLateral && !settings.SkipCrossings, settings.AutoHeading,
                settings.AutoHeading && !settings.PreviousAuto && settings.ShowHeading && settings.ShowCorrected &&
                allowCorrected && !settings.LegacySlip && SensorTrajectory.Available(log)) : null;
            if (allowCorrected && settings.ShowCorrected && HasCorrected(log))
            {
                if (HasStoredCorrection(log))
                    Rotate(log.Column(CorrectedX), log.Column(CorrectedY), rotation, x, y);
                else
                {
                    string reason = "IMUの記録または校正情報が不足";
                    if (settings.LegacySlip) reason = "手動選択";
                    else if (SensorTrajectory.Available(log))
                    {
                        try { sensor = SensorTrajectory.Estimate(log); }
                        catch (ArithmeticException) { reason = "センサーの推定値または時刻が範囲外"; }
                    }
                    if (sensor != null)
                    {
                        correctionInfo = sensor.Clock.Description;
                    }
                    else
                        correctionInfo = "従来の係数補正（" + reason + "） " +
                            WheelTrajectory.Integrate(log, rotation, x, y);
                }
            }
            if (settings.ShowHeading && adjustment != null)
            {
                if (sensor == null) adjustment.Apply(x, y, null);
                else adjustment.Apply(sensor.X, sensor.Y, sensor.Heading);
                if (!settings.LegacyHeading && !settings.SkipCrossings)
                    adjustment.RefineCrossings(log, sensor);
                if (settings.AutoHeading && !settings.PreviousAuto)
                    adjustment.RefineGoal(log, sensor);
            }
            if (sensor != null) Rotate(sensor.X, sensor.Y, rotation, x, y);
            return new Course(time, speed, distance, x, y, timeEquation, speedEquation, gyroEquation, angle != null, correctionInfo, sensor, adjustment);
        }

        public static double[] ReadTime(LogData log, string expression, out string applied)
        {
            applied = IsAuto(expression) ? "cntlog / 1000" : expression;
            var time = Equation.Compile(applied).Evaluate(log, Unwrap(log.Column("cntlog")));
            for (int i = 0; i < time.Length; i++)
                if (time[i] < 0 || (i > 0 && (!Finite(time[i] - time[i - 1]) || time[i] <= time[i - 1])))
                    throw new FormatException("時間が非負の増加列になっていません (データ行 " + (i + 1) + ")。");
            return time;
        }

        public static double[] ReadSpeedInput(LogData log, string expression, bool diff, out string applied,
            double fallbackPulsesPerMillimeter = 58.019)
        {
            applied = expression;
            if (IsAuto(expression))
            {
                string text, divisor = fallbackPulsesPerMillimeter.ToString("R", CultureInfo.InvariantCulture);
                double pulses;
                if (log.Meta.TryGetValue("encoderPulsePerMeter", out text) &&
                    double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out pulses)
                    && Finite(pulses) && pulses > 0)
                    divisor = (pulses / 1000).ToString("R", CultureInfo.InvariantCulture);
                if (diff) applied = (log.Has("encTotalL") && log.Has("encTotalR")
                    ? "(encTotalL + encTotalR) / 2" : "encTotalN") + " / " + divisor;
                else applied = (log.Has("encCurrentCorr_p") ? "encCurrentCorr_p" : "encCurrentN") + " / " + divisor + " * 1000";
            }
            return Equation.Compile(applied).Evaluate(log, null);
        }

        internal static double[] Unwrap(double[] raw)
        {
            if (raw == null) return null;
            double[] result = null;
            double offset = 0;
            for (int i = 0; i < raw.Length; i++)
            {
                double next = raw[i];
                if (next < 0 || next > 65535 || next != Math.Truncate(next)) return null;
                if (i > 0 && next < raw[i - 1])
                {
                    if (raw[i - 1] < 65000 || next > 535) return null;
                    if (result == null) result = (double[])raw.Clone();
                    offset += 65536;
                }
                if (result != null) result[i] = next + offset;
            }
            return result ?? raw;
        }

        public static int NearestTime(double[] time, double target)
        {
            int i = Array.BinarySearch(time, target);
            if (i >= 0) return i;
            i = ~i;
            if (i == 0) return 0;
            if (i == time.Length) return i - 1;
            return target - time[i - 1] <= time[i] - target ? i - 1 : i;
        }
    }
}
