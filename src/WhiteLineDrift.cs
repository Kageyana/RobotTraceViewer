using System;
using System.Collections.Generic;
using System.Globalization;

namespace RobotTraceViewer
{
    // 位置補正の入力は当該一次の記録だけ。走行軌跡や記録された進捗は変更しない。
    internal sealed partial class WhiteLine
    {
        // 2026-12-19の一次走行7本で、交差点照合から推定した前方補正の平均値[mm]。
        const double DefaultForwardOffset = -16.4;
        public double DistanceFactor = 1;
        public double StartCorrection, EndCorrection, CrossOffset, LateralShift;
        public double ForwardOffset;
        public string ForwardSource;
        public int MatchedCrossings;
        public string Correction = "累積補正なし";
        public string Forward
        {
            get
            {
                string source = ForwardSource=="交差"
                    ? "交差"+MatchedCrossings.ToString(CultureInfo.InvariantCulture)+"組" : ForwardSource;
                return string.Format(CultureInfo.InvariantCulture,
                    "前方補正 {0:F1} mm（{1}）　観測閾値 明{2:F0}/計{3:F0}",
                    ForwardOffset,source,BrightThreshold,TotalThreshold);
            }
        }

        // 一定時間の積分で振動を抑える。ax = k v ω + b dω/dt + c。
        // b はIMU位置や位相の残差を吸収する項。実機寸法には用いない。
        struct Window
        {
            public double Turn, Slope, Acceleration;
        }

        static double FitScale(List<Window> windows)
        {
            double k = 1, b = 0, c = 0, sigma = 0, variance = 0;
            for (int pass = 0; pass < 4; pass++)
            {
                double w = 0, x = 0, y = 0, z = 0, xx = 0, yy = 0, xy = 0, xz = 0, yz = 0, zz = 0;
                foreach (Window item in windows)
                {
                    double u = item.Turn, v = item.Slope, a = item.Acceleration;
                    double error = Math.Abs(a - k*u - b*v - c);
                    double weight = pass == 0 ? 1 : Math.Min(1, Math.Max(0.01, 1.5*sigma) / Math.Max(1e-9, error));
                    w += weight; x += weight*u; y += weight*v; z += weight*a;
                    xx += weight*u*u; yy += weight*v*v; xy += weight*u*v;
                    xz += weight*u*a; yz += weight*v*a; zz += weight*a*a;
                }
                if (w < 16) return 0;
                xx -= x*x/w; yy -= y*y/w; xy -= x*y/w;
                xz -= x*z/w; yz -= y*z/w; zz -= z*z/w;
                double det = xx*yy - xy*xy;
                if (xx < 4*w || yy < w || det < 0.1*xx*yy) return 0;
                k = (xz*yy - yz*xy)/det;
                b = (yz*xx - xz*xy)/det;
                c = (z - k*x - b*y)/w;
                sigma = Math.Sqrt(Math.Max(0, (zz - k*xz - b*yz)/(w-3)));
                variance = sigma*sigma*yy/det;
            }
            if (Math.Abs(c) > 0.5 || Math.Abs(b) > 0.15 || sigma > 0.7 || variance > 0.02*0.02) return 0;
            return k;
        }

        // 旋回方向が偏る、速度変化が大きい、計測軸の符号が異なる場合は推定を棄却。
        double InertialScale(LogData log, double[] time, int first, int last)
        {
            double[] ax = log.Column("acceleVal_X"), tangential = log.Column("imuLatTangentialApplied");
            double[] rate = log.Column("gyroVal_Z");
            if (ax == null || tangential == null || rate == null) return 1;
            var integrated = new double[last+1];
            double prior = 0;
            for (int i = first; i <= last; i++)
            {
                int row = Samples[i].Row-1;
                double a = ax[row]*9.80665 - tangential[row];
                if (Math.Abs(a) > 200 || Math.Abs(rate[row]) > 3000) return 1;
                if (i > first) integrated[i] = integrated[i-1] + (prior+a)*0.5*(time[i]-time[i-1]);
                prior = a;
            }
            var estimates = new double[3];
            for (int j = 0; j < estimates.Length; j++)
            {
                double duration = (j+2)*0.080;
                var windows = new List<Window>();
                int positive = 0, negative = 0, start = first;
                double sum = 0, sum2 = 0, next = time[first]+duration;
                for (int i = first+1; i <= last; i++)
                {
                    if (time[i] < next) continue;
                    double dt = time[i]-time[start];
                    Sample a = Samples[start], b = Samples[i];
                    double v = (b.Distance-a.Distance)*0.001/dt;
                    if (Math.Abs(dt-duration) > 0.03 || v < 0.4 || v > 3.5) return 1;
                    double turn = v*(b.Angle-a.Angle)/dt;
                    if (turn > 2) positive++;
                    if (turn < -2) negative++;
                    sum += v; sum2 += v*v;
                    windows.Add(new Window { Turn = turn, Slope = (rate[b.Row-1]-rate[a.Row-1])*Rad/dt,
                        Acceleration = (integrated[i]-integrated[start])/dt });
                    next += duration;
                    start = i;
                }
                if (windows.Count < 20 || positive < 3 || negative < 3 || sum2*windows.Count > 1.01*sum*sum) return 1;
                double estimate = FitScale(windows);
                if (!Course.Finite(estimate) || Math.Abs(estimate-1) > 0.08) return 1;
                estimates[j] = estimate;
            }
            Array.Sort(estimates);
            if (estimates[2]-estimates[0] > 0.025) return 1;
            // 加速度側の系統誤差と距離換算誤差を分離できないため、双方を等重みで使う。
            return (1+estimates[1])/2;
        }

        struct Crossing
        {
            public Vec Position, Direction;
            public double Distance, Spread;
        }

        // courseMarker=3の発報位置をそのまま使わず、外側6素子が横断線を捉えた位置を求める。
        List<Crossing> Crossings(LogData log, double[][] adc)
        {
            var list = new List<Crossing>();
            double[] marker = log.Column("courseMarker");
            if (marker == null) return list;
            double previous = -1000;
            for (int i = 1; i < Samples.Count-1; i++)
            {
                Sample s = Samples[i];
                if (marker[s.Row-1] != 3 || s.Distance-previous < 80) continue;
                previous = s.Distance;
                int lo = Math.Max(1, Lower(s.Distance-120)), hi = Lower(s.Distance-10);
                double sum = 0, low = double.PositiveInfinity, high = double.NegativeInfinity;
                int used = 0;
                for (int k = 0; k < 10; k++)
                {
                    if (k >= 3 && k <= 6) continue;
                    double w = 0, position = 0;
                    for (int j = lo; j < hi; j++)
                    {
                        double z = Math.Max(0, adc[k][Samples[j].Row-1]-800);
                        w += z;
                        position += z*Samples[j].Distance;
                    }
                    if (w < 1500) continue;
                    double center = position/w + (Front[k]-Front[4])/DistanceFactor;
                    low = Math.Min(low,center); high = Math.Max(high,center);
                    sum += center; used++;
                }
                if (used < 5 || high-low > 18) continue;
                double d = sum/used;
                int ix = Lower(d);
                if (ix < 2 || ix >= Samples.Count-1) continue;
                Sample a = Samples[ix-1], b = Samples[ix];
                if (b.Distance <= a.Distance || Math.Abs(b.Angle-s.Angle) > 5*Rad) continue;
                double t = (d-a.Distance)/(b.Distance-a.Distance);
                list.Add(new Crossing { Distance=d, Spread=high-low, Direction=Vec.Forward(a.Angle+(b.Angle-a.Angle)*t),
                    Position=a.Point*(1-t)+b.Point*t });
                if (list.Count > 256) return new List<Crossing>();
            }
            return list;
        }

        // 再通過点の相対差を進行方向依存の共通成分に限定して最小二乗推定する。
        // 一意に対応しない交差や、組ごとの向き・推定値が整合しない場合は使わない。
        double MatchCrossings(List<Crossing> list)
        {
            var partner = new int[list.Count];
            for (int i = 0; i < list.Count; i++)
            {
                partner[i] = -1;
                for (int j = 0; j < list.Count; j++)
                {
                    if (Math.Abs(list[i].Distance-list[j].Distance) < 500 ||
                        Math.Abs(list[i].Direction.Dot(list[j].Direction)) > 0.35 ||
                        (list[i].Position-list[j].Position).Length > 80) continue;
                    if (partner[i] != -1) { partner[i] = -1; break; }
                    partner[i] = j;
                }
            }
            double dot = 0, norm = 0, error = 0;
            int count = 0;
            for (int i = 0; i < list.Count; i++)
            {
                int j = partner[i];
                if (j <= i || partner[j] != i) continue;
                Vec dv = list[i].Direction-list[j].Direction, dp = list[i].Position-list[j].Position;
                dot += dp.Dot(dv); norm += dv.Dot(dv); error += dp.Dot(dp);
                count++;
            }
            if (count < 2 || error < 16*count || dot*dot < 0.6*norm*error) return 0;
            double offset = -dot/norm;
            if (Math.Abs(offset) > 25) return 0;
            for (int i = 0; i < list.Count; i++)
            {
                int j = partner[i];
                if (j <= i || partner[j] != i) continue;
                Vec dv = list[i].Direction-list[j].Direction, dp = list[i].Position-list[j].Position;
                if ((dp+dv*offset).Length >= dp.Length) return 0;
            }
            MatchedCrossings = count;
            return offset;
        }

        // 車軸を基準に、白線とスタート点の検出位置を同じ量だけ車体前方向へずらす。
        void ApplyForward(double offset)
        {
            for (int i = 0; i < Samples.Count; i++)
                Samples[i].Point += Vec.Forward(Samples[i].Angle)*offset;
            ForwardOffset = offset;
        }

        void CorrectDrift(LogData log, double[][] adc)
        {
            // 長欠測、非完走、校正不良では前後の対応を仮定しない。
            if (!Complete || Samples.Count < 50 || Meta(log,"closureValid",0) != 1 ||
                Meta(log,"imuCalibrationValid",0) != 1 || Meta(log,"lineSensorCalibrationValid",0) != 1) return;
            double[] clock = log.Column("cntlog");
            if (clock == null) return;
            int last = Samples.Count-1;
            double end = Samples[last].Distance;
            var time = new double[Samples.Count];
            for (int i = 1; i <= last; i++)
            {
                Sample s = Samples[i];
                if (i>1 && s.Row!=Samples[i-1].Row+1) return;
                double now = clock[s.Row-1];
                if (now < 0 || now > 65535) return;
                if (i==1) continue;
                double before = clock[s.Row-2];
                double dt = now-before;
                if (before >= 65000 && now < 535) dt += 65536;
                if (dt <= 0 || dt > 50) return;
                time[i] = time[i-1]+dt*0.001;
            }
            Straight startLine, endLine;
            if (end < 1000 || !FitStraight(0,230,out startLine) || !FitStraight(end-270,end-30,out endLine)) return;
            double start = startLine.Heading, finish = endLine.Heading;
            double change = finish-start;
            change -= 2*Math.PI*Math.Round(change/(2*Math.PI));
            // 同方向・ほぼ同一直線と判断できた場合だけ法線方向を拘束。前後間隔は未知。
            if (Math.Abs(start)>3*Rad || Math.Abs(change)>4*Rad ||
                Math.Abs(startLine.Center.X-endLine.Center.X)>80 ||
                Math.Abs(startLine.Direction.X)>0.08 || Math.Abs(endLine.Direction.X)>0.1 ||
                startLine.Direction.Y<0 || endLine.Direction.Y<0) return;

            DistanceFactor = InertialScale(log,time,1,last-1);
            StartCorrection = -start;
            EndCorrection = -start-change;
            // 各センサ点の車体内位置は保存し、車軸と前方センサの方位を同時に更新する。
            Vec raw = new Vec(), corrected = new Vec();
            double previousRaw = 0, previousAngle = StartCorrection;
            for (int i = 1; i <= last; i++)
            {
                Sample s = Samples[i];
                double ds = s.Distance-Samples[i-1].Distance;
                double adjustment = StartCorrection-change*time[i]/time[last];
                double angle = s.Angle+adjustment;
                raw += Vec.Forward((previousRaw+s.Angle)*0.5)*ds;
                corrected += Vec.Forward((previousAngle+angle)*0.5)*(ds*DistanceFactor);
                Vec local = s.Point-raw, v = Vec.Forward(adjustment);
                s.Point = corrected+v.Right*local.X+v*local.Y;
                previousRaw = s.Angle;
                previousAngle = s.Angle = angle;
            }
            var crosses = Crossings(log,adc);
            CrossOffset = MatchCrossings(crosses);
            ApplyForward(CrossOffset!=0 ? CrossOffset : DefaultForwardOffset);
            ForwardSource = CrossOffset!=0 ? "交差" : "既定値";

            // 最後のクロスまでは交差部の整合を維持。残る横差を滑らかに配分する。
            double from = crosses.Count==0 ? 230 : crosses[crosses.Count-1].Distance;
            double range = end-270-from;
            if (range > 500 && FitStraight(0,230,out startLine) && FitStraight(end-270,end-30,out endLine))
            {
                double dx = startLine.Center.X-endLine.Center.X;
                if (Math.Abs(dx)<=80 && Math.Abs(dx)<=range*0.02)
                {
                    LateralShift = dx;
                    for (int i = 1; i <= last; i++)
                    {
                        double f = Math.Min(1,Math.Max(0,(Samples[i].Distance-from)/range));
                        Samples[i].Point += new Vec(dx*f*f*(3-2*f),0);
                    }
                }
            }
            Samples[0].Point = new Vec(Samples[1].Point.X,Origin+ForwardOffset);
            Correction = string.Format(CultureInfo.InvariantCulture,
                "累積補正　距離×{0:F5}　方位 {1:F2}→{2:F2}°　交差{3}組 {4:F1} mm　終端横 {5:F1} mm",
                DistanceFactor,StartCorrection/Rad,EndCorrection/Rad,MatchedCrossings,CrossOffset,LateralShift);
        }
    }
}
