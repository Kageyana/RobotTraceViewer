using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace RobotTraceViewer
{
    // 走行順を保つ。交差点で空間上の別の枝と結合しない。
    internal sealed partial class WhiteLine
    {
        internal struct Vec
        {
            public readonly double X, Y;
            public Vec(double x, double y) { X = x; Y = y; }
            public Vec Right { get { return new Vec(Y, -X); } }
            public double Length { get { return Math.Sqrt(Dot(this)); } }
            public double Dot(Vec p) { return X * p.X + Y * p.Y; }
            public static Vec operator +(Vec a, Vec b) { return new Vec(a.X+b.X, a.Y+b.Y); }
            public static Vec operator -(Vec a, Vec b) { return new Vec(a.X-b.X, a.Y-b.Y); }
            public static Vec operator *(Vec a, double b) { return new Vec(a.X*b, a.Y*b); }
            public static Vec Forward(double radians) { return new Vec(Math.Sin(radians), Math.Cos(radians)); }
        }

        internal sealed class Sample
        {
            public int Row;
            public double Distance, Angle, Radius;
            public Vec Point;
            public bool Observed, Break;
            public string Method;
        }

        // 実機10素子の座標。前方、右方を正とする (mm)。
        static readonly double[] Front = {76.07,82.88,88.42,92.50,95,95,92.50,88.42,82.88,76.07};
        static readonly double[] Lateral = {-41.70,-35.04,-27.29,-18.68,-9.49,9.50,18.68,27.29,35.05,41.70};
        // 右外側センサ前方距離と実測マーカー半幅。検出は手前端を仮定。
        const double Origin = 48 + 19 * 0.5;
        const double MaxGap = 120;
        const double Rad = Math.PI / 180;
        public readonly List<Sample> Samples = new List<Sample>();
        public string Error;
        public int Arcs, Gaps, Filled;
        public double BrightThreshold, TotalThreshold;
        public bool HasStart, HasGoal;
        public bool Complete { get { return HasStart && HasGoal && Gaps == 0; } }

        static double Meta(LogData log, string key, double fallback)
        {
            string s;
            double value;
            if (!log.Meta.TryGetValue(key, out s)) return fallback;
            if (!double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out value) || !Course.Finite(value))
                throw new FormatException(key + " が不正です。");
            return value;
        }

        public static WhiteLine Build(LogData log)
        {
            if (LogItem.Mode(log.Meta) != "PRIMARY") return null;
            var line = new WhiteLine();
            try { line.Reconstruct(log); }
            catch (FormatException e) { line.Samples.Clear(); line.Error = e.Message; }
            return line;
        }

        static double[] Required(LogData log, string key)
        {
            var v = log.Column(key);
            if (v == null) throw new FormatException("必要な列がありません " + key);
            return v;
        }

        struct Observation
        {
            public int Width, Groups;
            public double Total;
            public Vec Weighted;
        }

        static double Median(List<double> values)
        {
            values.Sort();
            int n = values.Count;
            return (values[(n-1)/2]+values[n/2])*0.5;
        }

        void SetObservationThresholds(double[][] adc, int rows)
        {
            // 全行のピークで明部を決め、単一の明部を持つ行で重みの合計を見積もる。
            var values = new List<double>(rows);
            for (int i = 0; i < rows; i++)
            {
                double peak = 0;
                for (int k = 0; k < 10; k++)
                {
                    double z = adc[k][i];
                    if (z < 0 || z > 4095) throw new FormatException("ラインセンサ値が範囲外です。");
                    peak = Math.Max(peak,z);
                }
                values.Add(peak);
            }
            BrightThreshold = Math.Min(800,Math.Max(500,0.6*Median(values)));
            values.Clear();
            for (int i = 0; i < rows; i++)
            {
                Observation o = MeasureObservation(adc,i);
                if (o.Groups==1 && o.Width>=1 && o.Width<=5) values.Add(o.Total);
            }
            if (values.Count < 100) { BrightThreshold = 800; TotalThreshold = 1200; }
            else TotalThreshold = Math.Max(300,0.45*Median(values));
        }

        Observation MeasureObservation(double[][] adc, int i)
        {
            var o = new Observation();
            double x = 0, y = 0;
            bool previous = false;
            for (int k = 0; k < 10; k++)
            {
                double z = adc[k][i];
                bool bright = z >= BrightThreshold;
                if (bright && !previous) o.Groups++;
                if (bright) o.Width++;
                previous = bright;
                double weight = Math.Max(0, z - 400);
                x += weight * Lateral[k]; y += weight * Front[k]; o.Total += weight;
            }
            o.Weighted = new Vec(x, y);
            return o;
        }

        bool Observe(double[][] adc, int i, out Vec local)
        {
            Observation o = MeasureObservation(adc,i);
            local = o.Weighted * (1 / Math.Max(o.Total, 1));
            return o.Groups==1 && o.Width<=5 && o.Total>=TotalThreshold;
        }

        void Reconstruct(LogData log)
        {
            if (Meta(log,"logExpectedRows",log.Count) != log.Count)
                throw new FormatException("記録行数が一致しません。");
            if (Meta(log,"lineSensorCalibrationValid",1) != 1 || Meta(log,"imuCalibrationValid",1) != 1)
                throw new FormatException("ラインまたはIMUの校正が無効です。");
            double pulses = Meta(log,"encoderPulsePerMeter",0) / 1000;
            if (!(pulses > 0)) throw new FormatException("encoderPulsePerMeter がありません。");
            var left = Required(log,"encTotalL");
            var right = Required(log,"encTotalR");
            var yaw = Required(log,"imuAngle_Z");
            var marker = log.Column("courseMarker");
            var adc = new double[10][];
            for (int k = 0; k < 10; k++) adc[k] = Required(log,"lSensorCari"+k);
            SetObservationThresholds(adc,log.Count);
            bool finish = Meta(log,"goalMarkerOnsetValid",0) == 1 && Meta(log,"emcStop",0) == 0;
            double goal = finish ? Meta(log,"goalMarkerOnset_p",0)/pulses : double.PositiveInfinity;
            if (finish && (!(goal > 0) || goal > (left[log.Count-1]+right[log.Count-1])/(2*pulses)))
                throw new FormatException("ゴール検知位置が記録範囲外です。");

            var events = new List<double>();
            var axle = new Vec();
            double lastD = 0, lastH = 0;
            int last = -1;
            Vec lastLocal = new Vec();
            for (int i = 0; i < log.Count; i++)
            {
                double d = (left[i]+right[i])/(2*pulses), h = yaw[i]*Rad;
                if (!Course.Finite(d) || d < lastD || d > 1e7 || Math.Abs(h)>1e6)
                    throw new FormatException("距離または方位が異常です。");
                axle += Vec.Forward((lastH+h)/2) * (d-lastD);
                lastD = d; lastH = h;
                if (marker != null && marker[i]==2 && (i==0 || marker[i-1]!=2)
                    && (events.Count==0 || d-events[events.Count-1]>50)) events.Add(d);

                Vec offset;
                bool good = Observe(adc,i,out offset);
                // 補間が必要な場合に備え一旦車軸位置を持つ。
                Samples.Add(new Sample { Row=i+1, Distance=d, Angle=h, Point=axle, Observed=good });
                if (good)
                {
                    if (last>=0 && d-Samples[last].Distance<=MaxGap)
                    {
                        for (int j=last+1;j<i;j++)
                        {
                            var sample=Samples[j];
                            double span=d-Samples[last].Distance;
                            double u=span>0 ? (sample.Distance-Samples[last].Distance)/span : 0;
                            Place(sample,lastLocal*(1-u)+offset*u);
                        }
                    }
                    else if (last>=0) Samples[i].Break = true;
                    Place(Samples[i],offset);
                    last=i; lastLocal=offset;
                }
                if (d>=goal) break;
            }
            Samples.RemoveAll(s => s.Method==null);
            if (Samples.Count < 3) throw new FormatException("白線の有効観測が不足しています。");
            // 前方センサがゴール線を通るときの車軸進捗。停止処理中の走行は含めない。
            double end = goal + Origin - Front[4];
            int beyond = Lower(end);
            if (finish && beyond>0 && beyond<Samples.Count && !Samples[beyond].Break)
            {
                Sample a=Samples[beyond-1], b=Samples[beyond];
                double u=(end-a.Distance)/(b.Distance-a.Distance);
                b.Point=a.Point*(1-u)+b.Point*u;
                b.Distance=end; b.Method="goal"; b.Observed=false;
                HasGoal=true;
            }
            if (finish && beyond<Samples.Count)
                Samples.RemoveRange(beyond+(HasGoal?1:0),Samples.Count-beyond-(HasGoal?1:0));
            if (Samples.Count < 3) throw new FormatException("ゴール前の有効観測が不足しています。");
            if (Samples[0].Distance <= MaxGap)
            {
                // リセットから最初の白線観測までは発進直線を仮定。
                Samples.Insert(0,new Sample { Point=new Vec(Samples[0].Point.X,Origin), Method="start" });
                HasStart=true;
            }
            foreach (Sample s in Samples)
            {
                if (s.Break) Gaps++;
                if (s.Method=="interpolated") Filled++;
            }
            CorrectDrift(log,adc);
            if (ForwardSource==null)
            {
                ApplyForward(DefaultForwardOffset);
                ForwardSource = "既定値";
            }
            Smooth();
            // 隣接する全マーカー対を検査。直線や複合カーブを無理に円にしない。
            for (int i=1;i<events.Count;i++)
                if (TryArc(events[i-1],events[i])) Arcs++;
        }

        static void Place(Sample s, Vec offset)
        {
            Vec v=Vec.Forward(s.Angle);
            s.Point+=v*offset.Y+v.Right*offset.X;
            s.Method=s.Observed ? "sensor" : "interpolated";
        }

        int Lower(double distance)
        {
            int lo=0, hi=Samples.Count;
            while (lo<hi)
            {
                int mid=lo+(hi-lo)/2;
                if (Samples[mid].Distance<distance) lo=mid+1; else hi=mid;
            }
            return lo;
        }

        // 短い区間の局所直線回帰。前後点までの距離で重み付けし、欠測境界を跨がない。
        void Smooth()
        {
            var result=new Vec[Samples.Count];
            for (int i=0;i<Samples.Count;i++)
            {
                var s=Samples[i];
                result[i]=s.Point;
                if (s.Method=="start" || s.Method=="goal") continue;
                double w=0, wx=0, wxx=0;
                Vec sum=new Vec(), slope=new Vec();
                for (int sign=-1;sign<=1;sign+=2)
                {
                    for (int j=sign<0?i:i+1;j>=0 && j<Samples.Count;j+=sign)
                    {
                        Sample q=Samples[j];
                        double x=q.Distance-s.Distance;
                        if (Math.Abs(x)>=22 || Math.Abs(j-i)>24 || q.Method=="start"
                            || (j>i && q.Break) || (j<i && Samples[j+1].Break)) break;
                        double weight=(1-Math.Abs(x)/22)*(q.Observed?1:0.4);
                        w+=weight; wx+=weight*x; wxx+=weight*x*x;
                        sum+=q.Point*weight; slope+=q.Point*(weight*x);
                    }
                }
                double determinant=w*wxx-wx*wx;
                if (determinant>1e-6) result[i]=(sum*wxx-slope*wx)*(1/determinant);
            }
            for (int i=0;i<Samples.Count;i++) Samples[i].Point=result[i];
        }

        struct Straight
        {
            public Vec Center, Direction;
            public double Heading;
        }

        bool FitStraight(double from, double to, out Straight fit)
        {
            fit=new Straight();
            int lo=Lower(from), hi=Lower(to);
            if (hi-lo<6 || Samples[hi-1].Distance-Samples[lo].Distance<100) return false;
            double weight=0, mean=0;
            for (int i=lo;i<hi;i++)
            {
                Sample q=Samples[i];
                if (q.Break) return false;
                if (!q.Observed) continue;
                weight++;
                mean+=q.Distance; fit.Center+=q.Point; fit.Heading+=q.Angle;
            }
            if (weight<6) return false;
            fit.Center=fit.Center*(1/weight); mean/=weight; fit.Heading/=weight;
            Vec dir=new Vec();
            for (int i=lo;i<hi;i++)
            {
                Sample q=Samples[i];
                if (q.Observed) dir+=(q.Point-fit.Center)*(q.Distance-mean);
            }
            if (dir.Length<1) return false;
            fit.Direction=dir*(1/dir.Length);
            double ss=0;
            for (int i=lo;i<hi;i++)
            {
                Sample q=Samples[i];
                if (!q.Observed) continue;
                double error=(q.Point-fit.Center).Dot(fit.Direction.Right);
                ss+=error*error;
                if (Math.Abs(q.Angle-fit.Heading)>6*Rad) return false;
            }
            return ss/weight<=4;
        }

        struct TangentArc
        {
            readonly Vec v, u, n, center, entry, exit;
            readonly double r, angle;
            public readonly double Length;

            public TangentArc(Straight a, Straight b, double side, double det, double angle, double r)
            {
                this.r=r; this.angle=angle; Length=r*angle;
                v=a.Direction; u=b.Direction;
                n=v.Right*side;
                Vec m=u.Right*side;
                center=a.Center+n*r;
                center+=v*((r-(center-b.Center).Dot(m))/det);
                entry=center-n*r; exit=center-m*r;
            }

            public Vec Project(Vec p, out double s)
            {
                Vec radial=p-center;
                double t=Math.Atan2(radial.Dot(v),-radial.Dot(n));
                if (t<0) t+=2*Math.PI;
                if (t<=angle)
                {
                    s=r*t;
                    return center+(v*Math.Sin(t)-n*Math.Cos(t))*r;
                }
                double x=Math.Min(0,(p-entry).Dot(v));
                double y=Math.Max(0,(p-exit).Dot(u));
                Vec left=entry+v*x, right=exit+u*y;
                if ((p-left).Length<(p-right).Length) { s=x; return left; }
                s=Length+y;
                return right;
            }
        }

        bool TryArc(double d0, double d1)
        {
            Straight a,b;
            if (!FitStraight(d0-470,d0-185,out a) || !FitStraight(d1+130,d1+470,out b)) return false;
            Vec v=a.Direction,u=b.Direction;
            double turn=Math.Atan2(v.Right.Dot(u),v.Dot(u));
            turn+=Math.Round((b.Heading-a.Heading-turn)/(2*Math.PI))*2*Math.PI;
            double angle=Math.Abs(turn);
            if (angle<30*Rad || angle>300*Rad || Math.Abs(turn-b.Heading+a.Heading)>8*Rad) return false;
            double r0=(d1-d0)*DistanceFactor/angle;
            double side=Math.Sign(turn);
            // ほぼ半周では法線の連立方程式が不安定になる。観測列をそのまま使う。
            double det=v.Dot(u.Right*side);
            if (Math.Abs(det)<0.15) return false;
            int lo=Lower(d0-360),hi=Lower(d1+260);
            // 円弧区間の実観測に最もよく合う半径を選ぶ。
            double r=0, best=double.PositiveInfinity;
            for (double radius=0.75*r0;radius<=1.25*r0;radius+=0.5)
            {
                var candidate=new TangentArc(a,b,side,det,angle,radius);
                double sum=0;
                int observed=0;
                for (int i=lo;i<hi;i++)
                {
                    Sample q=Samples[i];
                    if (!q.Observed) continue;
                    double s;
                    Vec error=candidate.Project(q.Point,out s)-q.Point;
                    if (Math.Max(-s,s-candidate.Length)>0) continue;
                    sum+=error.Dot(error); observed++;
                }
                if (observed<10) continue;
                double mean=sum/observed;
                if (mean<best) { r=radius; best=mean; }
            }
            if (r==0) return false;
            var arc=new TangentArc(a,b,side,det,angle,r);
            var projected=new Vec?[hi-lo];
            double previous=double.NegativeInfinity, total=0;
            int count=0;
            for (int i=lo;i<hi;i++)
            {
                var q=Samples[i];
                if (q.Break) return false;
                Vec p=q.Point;
                double s;
                Vec nearest=arc.Project(p,out s);
                double outside=Math.Max(-s,s-arc.Length);
                if (outside>=160) continue;
                if (s<previous-8 || q.Radius!=0 || q.Method=="start" || q.Method=="goal") return false;
                previous=s;
                double error=(nearest-p).Length;
                if (error>30) return false;
                if (outside<=0 && q.Observed) { total+=error*error; count++; }
                double fade=Math.Max(0,(outside-80)/80);
                projected[i-lo]=p+(nearest-p)*(1-fade*fade*(3-2*fade));
            }
            if (count<10 || total/count>18*18 || previous<arc.Length) return false;
            for (int i=lo;i<hi;i++)
            {
                if (!projected[i-lo].HasValue) continue;
                Samples[i].Point=projected[i-lo].Value;
                Samples[i].Method="tangent";
                Samples[i].Radius=side*r;
            }
            return true;
        }

        // 表示の回転・反転や任意の速度式をCSV座標に混ぜない。
        public Vec[] Rotated(double degrees)
        {
            Vec v=Vec.Forward(degrees*Rad);
            return Samples.ConvertAll(s=>v.Right*s.Point.X+v*s.Point.Y).ToArray();
        }

        public void Export(string path)
        {
            if (Error!=null) throw new FormatException(Error);
            using (var file=new FileStream(path,FileMode.CreateNew,FileAccess.Write))
            using (var writer=new StreamWriter(file,new UTF8Encoding(true)))
            {
                writer.WriteLine("row,encoder_mm,x_mm,y_mm,observed,method,radius_mm_cw,break_before");
                foreach (Sample s in Samples)
                    writer.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "{0},{1:F5},{2:F5},{3:F5},{4},{5},{6:F5},{7}",s.Row,s.Distance,s.Point.X,s.Point.Y,
                        s.Observed?1:0,s.Method,s.Radius,s.Break?1:0));
            }
        }
    }
}
