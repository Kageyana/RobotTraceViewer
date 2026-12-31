using System;
using System.Globalization;

namespace RobotTraceViewer
{
    // 車輪の回転と保存方位を入力に、車軸中心の速度を前後・右方向に分けて積分する。
    internal static class WheelTrajectory
    {
        // 14634～14640 のマーカー間の位置ずれ、加速度積分、左右輪速度差から推定。
        // 距離 mm、時間 ms、速度 mm/ms。Track と Arm は計算用の値で実機寸法とは異なる。
        const double Track = 112, Arm = 16.175;
        const double DriveTime = 14.297, SideTime = 7.828;
        const double DriveLimit = 0.014979, SideLimit = 0.022304; // mm/ms²
        const double LoadShift = 0.5462; // mm/(m/s²)

        // 判定と両補正方式で同じ換算値を使う。一次走行のログにも個別に適用する。
        internal sealed class WheelScale
        {
            public readonly double PulsesPerMm, Rolling;
            private WheelScale(double pulsesPerMeter, double rolling)
            {
                PulsesPerMm = pulsesPerMeter / 1000;
                Rolling = rolling;
            }
            private static readonly WheelScale current = new WheelScale(91458, 0.984594);
            private static readonly WheelScale previous = new WheelScale(58019, 1.0);
            public static WheelScale ForLog(LogData log)
            {
                string value;
                double pulses;
                if (!log.Meta.TryGetValue("encoderPulsePerMeter", out value) ||
                    !double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out pulses))
                    return null;
                return pulses == 91458 ? current : pulses == 58019 ? previous : null;
            }
        }

        public static bool Available(LogData log) { return UnavailableReason(log) == null; }

        public static string UnavailableReason(LogData log)
        {
            if (!log.Has("cntlog") || !log.Has("encTotalL") || !log.Has("encTotalR") ||
                !log.Has("imuAngle_Z") || !log.Meta.ContainsKey("encoderPulsePerMeter")) return "記録不足";
            var scale = WheelScale.ForLog(log);
            if (scale == null) return "換算値対象外";
            var time = Course.Unwrap(log.Column("cntlog"));
            if (time == null) return "時刻異常";
            var leftTotal = log.Column("encTotalL");
            var rightTotal = log.Column("encTotalR");
            var degrees = log.Column("imuAngle_Z");
            double last = 0, left = 0, right = 0, angle = 0;
            for (int i = 0; i < time.Length; ++i)
            {
                double dt = time[i] - last;
                // 記録間隔 ms、車輪速度 m/s、角速度 deg/ms の上限を超えた区間は除く。
                if (!Course.Finite(dt) || !Course.Finite(leftTotal[i]) || !Course.Finite(rightTotal[i]) ||
                    !Course.Finite(degrees[i]) || dt < 1 || dt > 25 ||
                    Math.Abs(leftTotal[i]-left) > 15*scale.PulsesPerMm*dt ||
                    Math.Abs(rightTotal[i]-right) > 15*scale.PulsesPerMm*dt || Math.Abs(degrees[i]-angle) > 2.1*dt)
                    return "記録範囲外";
                last = time[i]; left = leftTotal[i]; right = rightTotal[i]; angle = degrees[i];
            }
            return null;
        }

        // 基準値から各係数を一つずつ変えたときの前後加速度の差を使う。
        // 旋回中は横速度も前後加速度に影響する（a = 前進速度の変化率 - 角速度 × 横速度）。
        const double DriveProbe = 1.5, SideProbe = 1.4;

        public static string Integrate(LogData log, double rotation, double[] x, double[] y)
        {
            var time = Course.Unwrap(log.Column("cntlog"));
            var measured = log.Column("acceleVal_Y");
            string valid;
            double calibrated;
            bool usable = measured != null && time[time.Length - 1] >= 2000 &&
                log.Meta.TryGetValue("imuCalibrationValid", out valid) &&
                double.TryParse(valid, NumberStyles.Float, CultureInfo.InvariantCulture, out calibrated) && calibrated == 1;
            var baseline = usable ? new double[time.Length] : null;
            Replay(log, time, 1, 1, rotation, x, y, baseline);
            if (!usable) return "加速度の記録または校正情報が不足しているか、走行が短いため基準値を使用しました。";

            var driveTrial = new double[time.Length];
            var sideTrial = new double[time.Length];
            Replay(log, time, DriveProbe, 1, 0, null, null, driveTrial);
            Replay(log, time, 1, SideProbe, 0, null, null, sideTrial);
            double drive, lateral;
            Estimate(time, measured, baseline, driveTrial, sideTrial, out drive, out lateral);
            if (drive == 1 && lateral == 1)
                return "加速度の記録から調整量を判断できないため、基準値を使用しました。";
            Replay(log, time, drive, lateral, rotation, x, y, null);
            return string.Format(CultureInfo.InvariantCulture,
                "このログの前後加速度から調整した係数の倍率　縦 {0:F3} 倍　横 {1:F3} 倍", drive, lateral);
        }

        // 50 msごとの加速度積分値 [m/s] を比較する。定常的な加速度の偏りは平均を引いて除く。
        private static void Estimate(double[] time, double[] measured, double[] baseline,
            double[] driveTrial, double[] sideTrial, out double drive, out double lateral)
        {
            drive = lateral = 1;
            double sumD = 0, sumS = 0, sumE = 0, dd = 0, ss = 0, ds = 0, de = 0, se = 0, ee = 0;
            double sumMeasured = 0, sumModel = 0, measuredSq = 0, modelSq = 0, cross = 0;
            int start = 0, count = 0;
            double integral = 0, boundary = time[0] + 50;
            for (int i = 1; i < time.Length; ++i)
            {
                if (Math.Abs(measured[i-1]) > 16 || Math.Abs(measured[i]) > 16) return;
                integral += (measured[i-1] + measured[i]) * 0.5 * 0.00980665 * (time[i] - time[i-1]);
                if (time[i] < boundary) continue;
                double scale = 50 / (time[i] - time[start]);
                double reference = baseline[i] - baseline[start];
                double d = (driveTrial[i] - driveTrial[start] - reference) * scale;
                double s = (sideTrial[i] - sideTrial[start] - reference) * scale;
                double e = (integral - reference) * scale;
                double observed = integral * scale, predicted = reference * scale;
                sumMeasured += observed; sumModel += predicted;
                measuredSq += observed*observed; modelSq += predicted*predicted;
                cross += observed*predicted;
                sumD += d; sumS += s; sumE += e;
                dd += d*d; ss += s*s; ds += d*s; de += d*e; se += s*e; ee += e*e;
                count++;
                integral = 0;
                start = i;
                boundary += 50;
            }
            if (count < 39) return;
            // 加速度の固定値や極性の誤り、振動が支配的なログでは基準値を維持する。
            measuredSq -= sumMeasured*sumMeasured/count;
            modelSq -= sumModel*sumModel/count;
            cross -= sumMeasured*sumModel/count;
            if (measuredSq <= 0 || modelSq <= 0 || cross < 0.5*Math.Sqrt(measuredSq*modelSq)) return;

            dd -= sumD*sumD/count; ss -= sumS*sumS/count; ds -= sumD*sumS/count;
            de -= sumD*sumE/count; se -= sumS*sumE/count; ee -= sumE*sumE/count;

            // 2変数の最小二乗法。変化が小さい場合、または縦と横の影響を分離できない場合は変更しない。
            double det = dd*ss - ds*ds;
            if (dd < 1e-6*count || ss < 1e-6*count || det < 0.1*dd*ss || ee <= 0) return;
            double dFit = (de*ss - se*ds)/det, sFit = (se*dd - de*ds)/det;
            double variance = Math.Max(0, (ee - dFit*de - sFit*se)/(count - 3));
            drive += Adjustment(dFit, Math.Sqrt(variance*ss/det), DriveProbe, 0.35);
            lateral += Adjustment(sFit, Math.Sqrt(variance*dd/det), SideProbe, 0.20);
        }

        // 誤差の影響を抑えるため標準誤差3個分を差し引き、一次近似の調整幅を制限する。
        private static double Adjustment(double fit, double error, double probe, double limit)
        {
            double change = Math.Max(0, Math.Abs(fit) - 3*error) * (probe - 1) * 0.65;
            return Math.Sign(fit) * Math.Min(limit, change);
        }

        // 座標の計算と係数推定で同じ運動方程式を使う。試算時は加速度の積分値だけを返す。
        private static void Replay(LogData log, double[] time, double drive, double lateral,
            double rotation, double[] x, double[] y, double[] impulse)
        {
            var scale = WheelScale.ForLog(log);
            if (scale == null) throw new ArithmeticException();
            bool position = x != null;
            double driveTime = DriveTime * drive, sideTime = SideTime * lateral;
            double sideLimit = SideLimit / Math.Sqrt(lateral);
            double integral = 0;
            var leftTotal = log.Column("encTotalL");
            var rightTotal = log.Column("encTotalR");
            var degrees = log.Column("imuAngle_Z");
            // スタート通過時は走行中なので、初速には最初の区間の左右平均を使う。
            double forward = scale.Rolling*(leftTotal[0]+rightTotal[0])/(2*scale.PulsesPerMm*time[0]), side = 0;
            double px = 0, py = 0, heading = rotation, left = 0, right = 0;
            double last = 0, forwardAcceleration = 0;
            for (int i = 0; i < time.Length; i++)
            {
                double dt = time[i]-last;
                double leftSpeed = scale.Rolling*(leftTotal[i]-left)/(dt*scale.PulsesPerMm);
                double rightSpeed = scale.Rolling*(rightTotal[i]-right)/(dt*scale.PulsesPerMm);
                double end = rotation + degrees[i] * Math.PI / 180;
                double omega = (end-heading)/dt;
                double turnSpeed = omega*Track/2;
                for (int k = 0; k < dt; k++)
                {
                    // 左右の接地点で車輪と路面の相対速度から駆動力と制動力を求める。
                    double leftSlip = leftSpeed - (forward + turnSpeed);
                    double rightSlip = rightSpeed - (forward - turnSpeed);
                    double ax = 0.5 * DriveLimit * (Math.Tanh(leftSlip / (driveTime * DriveLimit))
                                            + Math.Tanh(rightSlip / (driveTime * DriveLimit)));
                    // 前後輪の横速度は旋回で異なる。加速すると後輪の負担が増える。
                    double center = -LoadShift * forwardAcceleration;
                    double front = Math.Max(0, Math.Min(1, 0.5 + center / (2 * Arm)));
                    double gain = 1/(sideTime*Math.Max(Math.Abs(forward), 0.3)*sideLimit);
                    double ay = -sideLimit * (front * Math.Tanh((side + omega * Arm) * gain)
                                     + (1 - front) * Math.Tanh((side - omega * Arm) * gain));
                    forwardAcceleration = 1000*ax;
                    // 回転する車体座標で速度を更新し、区間中央の向きで地上の移動量に戻す。
                    double nextForward = forward + ax + omega * side;
                    double nextSide = side + ay - omega * forward;
                    if (impulse != null) integral += ax;
                    if (position)
                    {
                        double mid = heading + (k+0.5)*omega;
                        double sin = Math.Sin(mid), cos = Math.Cos(mid);
                        px += 0.5*((forward+nextForward)*sin + (side+nextSide)*cos);
                        py += 0.5*((forward+nextForward)*cos - (side+nextSide)*sin);
                    }
                    forward = nextForward;
                    side = nextSide;
                }
                if (position) { x[i] = px; y[i] = py; }
                if (impulse != null) impulse[i] = integral;
                last = time[i]; left = leftTotal[i]; right = rightTotal[i]; heading = end;
            }
        }
    }
}
