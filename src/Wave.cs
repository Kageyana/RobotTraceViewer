using System;

namespace RobotTraceViewer
{
    internal static class Wave
    {
        public static readonly string[] Methods =
            {"none", "movmean", "movmedian", "gaussian", "lowess", "loess", "rlowess", "rloess", "sgolay"};

        public static double[] Process(double[] input, string method, int window, bool normalize, bool detrend)
        {
            if (input == null) return null;
            double[] data;
            switch (method)
            {
                case "none": data = normalize || detrend ? (double[])input.Clone() : input; break;
                case "movmean": data = MovingMean(input, window); break;
                case "movmedian": data = MedianFilter(input, window); break;
                case "gaussian": data = LocalFit(input, window, -1, false, false); break;
                case "lowess": data = LocalFit(input, window, 1, true, false); break;
                case "loess": data = LocalFit(input, window, 2, true, false); break;
                case "rlowess": data = LocalFit(input, window, 1, true, true); break;
                case "rloess": data = LocalFit(input, window, 2, true, true); break;
                case "sgolay": data = LocalFit(input, window, 2, false, false); break;
                default: throw new ArgumentException("平滑化の方法が不明です。");
            }
            if (normalize || detrend)
            {
                bool constant = true;
                for (int i = 1; i < data.Length && constant; i++) constant = data[i] == data[0];
                if (constant)
                {
                    Array.Clear(data, 0, data.Length);
                    return data;
                }
                double mean = 0;
                for (int i = 0; i < data.Length; i++) mean += data[i] / data.Length;
                if (normalize)
                {
                    double variance = 0;
                    for (int i = 0; i < data.Length; i++)
                    {
                        data[i] -= mean;
                        variance += data[i] * data[i] / Math.Max(1, data.Length - 1);
                    }
                    double sd = Math.Sqrt(variance);
                    for (int i = 0; i < data.Length; i++) data[i] = sd == 0 ? 0 : data[i] / sd;
                    mean = 0;
                }
                if (detrend)
                {
                    double center = (data.Length - 1) * 0.5;
                    double covariance = 0, scale = 0;
                    for (int i = 0; i < data.Length; i++)
                    {
                        covariance += (i - center) * (data[i] - mean);
                        scale += (i - center) * (i - center);
                    }
                    double slope = scale == 0 ? 0 : covariance / scale;
                    for (int i = 0; i < data.Length; i++) data[i] -= mean + slope * (i - center);
                }
            }
            for (int i = 0; i < data.Length; i++)
                if (!Course.Finite(data[i])) throw new ArithmeticException("解析結果が数値範囲を超えました。");
            return data;
        }

        public static double[] MovingMean(double[] data, int window)
        {
            var output = new double[data.Length];
            int start = 0, end = 0;
            double sum = 0;
            for (int i = 0; i < data.Length; i++)
            {
                int left, right;
                Window(i, data.Length, window, out left, out right);
                while (end < right) sum += data[end++];
                while (start < left) sum -= data[start++];
                output[i] = sum / (right - left);
            }
            return output;
        }

        private static void Window(int i, int n, int window, out int left, out int right)
        {
            left = (int)Math.Max(0L, (long)i - window / 2);
            right = (int)Math.Min(n, (long)i + (window - 1) / 2 + 1);
        }

        private static double[] MedianFilter(double[] data, int window)
        {
            var output = new double[data.Length];
            var buffer = new double[Math.Min(data.Length, window)];
            for (int i = 0; i < data.Length; i++)
            {
                int left, right;
                Window(i, data.Length, window, out left, out right);
                Array.Copy(data, left, buffer, 0, right - left);
                output[i] = Median(buffer, right - left);
            }
            return output;
        }

        private static double Median(double[] buffer, int length)
        {
            Array.Sort(buffer, 0, length);
            return buffer[(length - 1) / 2] * 0.5 + buffer[length / 2] * 0.5;
        }

        private static double[] LocalFit(double[] data, int window, int degree, bool tricube, bool robust)
        {
            int length = data.Length;
            var fit = new double[length];
            var weights = robust ? new double[length] : null;
            var residual = robust ? new double[length] : null;
            if (robust)
                for (int i = 0; i < length; i++) weights[i] = 1;

            // Use a clipped centered window at the endpoints. Fitted filters may differ from MATLAB there.
            for (int pass = 0; pass <= (robust ? 5 : 0); pass++)
            {
                for (int i = 0; i < length; i++)
                {
                    int left, right;
                    Window(i, length, window, out left, out right);
                    double width = Math.Max(i - left, right - 1 - i);
                    double divisor = Math.Max(1, tricube ? width + 1 : width);
                    double s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0, t0 = 0, t1 = 0, t2 = 0;
                    for (int j = left; j < right; j++)
                    {
                        double x = (j - i) / divisor;
                        double x2 = x * x;
                        double w = 1;
                        if (tricube)
                        {
                            double u = 1 - Math.Abs(x2 * x);
                            w = u * u * u;
                        }
                        if (degree < 0) w = Math.Exp(-3.125 * x2);
                        if (weights != null) w *= weights[j];
                        s0 += w; s1 += w * x; s2 += w * x2; s3 += w * x2 * x; s4 += w * x2 * x2;
                        double dy = data[j] - data[i];
                        t0 += w * dy; t1 += w * dy * x; t2 += w * dy * x2;
                    }
                    double intercept = s0 > 0 ? t0 / s0 : 0;
                    double det2 = s0 * s2 - s1 * s1;
                    if (degree >= 1 && det2 > 1e-12 * s0 * s0) intercept = (t0 * s2 - t1 * s1) / det2;
                    if (degree == 2)
                    {
                        double a = s2 * s4 - s3 * s3, b = s1 * s4 - s2 * s3, c = s1 * s3 - s2 * s2;
                        double det3 = s0 * a - s1 * b + s2 * c;
                        if (det3 > 1e-12 * s0 * s0 * s0) intercept = (t0 * a - t1 * b + t2 * c) / det3;
                    }
                    fit[i] = data[i] + intercept;
                }
                if (!robust || pass == 5) break;
                for (int i = 0; i < length; i++) residual[i] = Math.Abs(data[i] - fit[i]);
                double limit = 6 * Median(residual, length);
                if (limit <= 1e-12) break;
                for (int i = 0; i < length; i++)
                {
                    double scaled = Math.Abs(data[i] - fit[i]) / limit;
                    double w = Math.Max(0, 1 - scaled * scaled);
                    weights[i] = w * w;
                }
            }
            return fit;
        }
    }
}
