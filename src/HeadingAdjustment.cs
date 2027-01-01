using System;
using System.Collections.Generic;
using System.Globalization;

namespace RobotTraceViewer
{
    internal sealed partial class WhiteLine
    {
        // 既存の白線復元と素子位置・観測判定だけを共有する。一次や計画の座標は参照しない。
        internal sealed class HeadingAdjustment
        {
            struct Point
            {
                public double Distance, Time, Weight, Yaw;
                public Vec Position;
            }

            struct Anchor
            {
                public double Time, Angle, Scatter;
            }

            readonly List<Anchor> anchors = new List<Anchor>();
            readonly double[] time;
            Point[] points;
            public string Summary { get; private set; }
            public string Description { get; private set; }
            public bool Available { get { return anchors.Count != 0; } }

            public HeadingAdjustment(LogData log)
            {
                Description = "積算角度、車輪距離、ラインセンサまたは校正情報が不足しています。";
                if (!WheelTrajectory.Available(log)) return;
                time = Course.Unwrap(log.Column("cntlog"));
                try
                {
                    if (Meta(log,"imuCalibrationValid",0)!=1 || Meta(log,"lineSensorCalibrationValid",0)!=1 ||
                        Meta(log,"logExpectedRows",log.Count)!=log.Count) return;
                    var adc = new double[10][];
                    for (int k=0;k<10;k++) adc[k]=Required(log,"lSensorCari"+k);
                    var line = new WhiteLine();
                    line.SetObservationThresholds(adc,log.Count);
                    // 他の区間が特に明るい場合も、単一の明部が十分なら候補に残す。
                    line.TotalThreshold=Math.Min(1200,line.TotalThreshold);
                    bool motor;
                    if (!Project(log,line,adc,out motor)) return;
                    FindAnchors(log);
                    if (!Available)
                    {
                        Description = "スタート直後に白線の方向が安定した区間がありません。";
                        return;
                    }
                    double start = anchors[0].Angle;
                    string drift = anchors.Count==1 ? "推定できず" : string.Format(CultureInfo.InvariantCulture,
                        "{0:+0.00;-0.00;0.00}°（直線{1}か所）",(anchors[anchors.Count-1].Angle-start)/Rad,anchors.Count-1);
                    Summary = string.Format(CultureInfo.InvariantCulture,
                        "開始 {0:+0.00;-0.00;0.00}°　ドリフト {1}",start/Rad,drift);
                    Description = Summary + (motor ? "　電流・電圧で重み付け" : "　電流・電圧の重みなし");
                }
                catch (FormatException) { anchors.Clear(); Description="ラインセンサの記録または校正情報が不正です。"; }
                finally { points=null; }
            }

            // 車輪距離で観測位置を決める。モーター負荷が大きい行では滑りの影響を抑える。
            bool Project(LogData log, WhiteLine line, double[][] adc, out bool motor)
            {
                var l=log.Column("encTotalL"); var r=log.Column("encTotalR");
                var yaw=log.Column("imuAngle_Z"); var acc=log.Column("acceleVal_X");
                var il=log.Column("motorCurrentL"); var ir=log.Column("motorCurrentR");
                var vl=log.Column("motorVoltageCmdL_mV"); var vr=log.Column("motorVoltageCmdR_mV");
                var battery=log.Column("batteryVoltage_mV");
                motor=false;
                double divisor=2*WheelTrajectory.WheelScale.ForLog(log).PulsesPerMm;
                points=new Point[log.Count];
                double old=0, previous=0;
                Vec axle=new Vec();
                for (int i=0;i<log.Count;i++)
                {
                    double d=(l[i]+r[i])/divisor, h=yaw[i]*Rad;
                    if (d<old) return false;
                    axle+=Vec.Forward((h+previous)*.5)*(d-old);
                    old=d; previous=h;
                    points[i].Distance=d;
                    Vec p;
                    if (!line.Observe(adc,i,out p) || Math.Abs(p.X)>25) continue;
                    double penalty=acc==null ? 0 : Math.Min(4,Math.Abs(acc[i]));
                    if (il!=null && ir!=null && vl!=null && vr!=null && battery!=null &&
                        battery[i]>0 && Math.Abs(il[i])<10 && Math.Abs(ir[i])<10 &&
                        Math.Max(Math.Abs(vl[i]),Math.Abs(vr[i]))<=battery[i]*1.05)
                    {
                        double load=(Math.Abs(il[i]*vl[i])+Math.Abs(ir[i]*vr[i]))/(2*battery[i]);
                        penalty+=Math.Min(4,load/.15);
                        motor=true;
                    }
                    Vec v=Vec.Forward(h);
                    points[i]=new Point { Distance=d, Time=time[i], Yaw=h, Weight=1/(1+penalty),
                        Position=axle+v*p.Y+v.Right*p.X };
                }
                return true;
            }

            int Lower(double distance)
            {
                int lo=0,hi=points.Length;
                while (lo<hi)
                {
                    int mid=(lo+hi)/2;
                    if (points[mid].Distance<distance) lo=mid+1;
                    else hi=mid;
                }
                return lo;
            }

            // 回帰の傾きは車体方位でなく、車軸から見た白線観測点を地上へ移して求める。
            bool Straight(double from, double to, bool start, out Anchor result)
            {
                result=new Anchor();
                int lo=Lower(from), hi=Lower(to);
                double w=0,t=0,yaw=0,low=double.PositiveInfinity,high=double.NegativeInfinity, last=from;
                int used=0;
                Vec center=new Vec();
                for (int i=lo;i<hi;i++)
                {
                    Point p=points[i];
                    if (p.Weight==0) continue;
                    if (p.Distance-last>35 || Math.Cos(p.Yaw)<.90) return false;
                    last=p.Distance;
                    low=Math.Min(low,p.Yaw); high=Math.Max(high,p.Yaw);
                    w+=p.Weight; t+=p.Time*p.Weight; yaw+=Math.Sin(p.Yaw)*p.Weight; center+=p.Position*p.Weight;
                    used++;
                }
                double span=to-from;
                if (used<10 || used<.75*(hi-lo) || to-last>25 || high-low>(start?2.5:10)*Rad) return false;
                center*=1/w;
                // 終点の前後位置や周回長は固定しない。遠くの別の直線は使わない。
                if (!start && (Math.Abs(center.X)>Math.Min(400,60+.007*to) ||
                    center.Y>Math.Min(800,to*.25) || center.Y < -2500)) return false;
                double xx=0,yy=0,xy=0;
                for (int i=lo;i<hi;i++)
                {
                    Point p=points[i];
                    Vec v=p.Position-center;
                    xx+=p.Weight*v.X*v.X; yy+=p.Weight*v.Y*v.Y; xy+=p.Weight*v.X*v.Y;
                }
                if (yy<w*span*span/30) return false;
                double slope=xy/yy, rms=Math.Sqrt(Math.Max(0,(xx-slope*xy)/w));
                if (Math.Abs(slope)>(start ? .12 : .30) || rms>Math.Min(span>=400 ? 2.5 : 1.25,.011*span)) return false;
                result.Time=t/w;
                result.Angle=-Math.Atan(slope);
                result.Scatter=Math.Max(.5,rms)*2/span;
                // 長い直線で白線のばらつきが大きいほど、区間の平均方位も使う。
                if (span>=400 && rms>1)
                {
                    double mean=Math.Asin(Math.Max(-1,Math.Min(1,yaw/w)));
                    if (Math.Abs(mean+result.Angle)>3*Rad) return false;
                    result.Angle-=Math.Min(.5,(rms-1)/2)*(mean+result.Angle);
                }
                return true;
            }

            void FindAnchors(LogData log)
            {
                double end=points[points.Length-1].Distance;
                if (end<350) return;
                Anchor start;
                foreach (int length in new[]{350,280,210,150,100,70})
                {
                    if (!Straight(0,length,true,out start)) continue;
                    // 短い区間では1 mmの観測差が角度に大きく影響する。
                    start.Angle*=Math.Min(1,length/150.0);
                    anchors.Add(start);
                    break;
                }
                if (!Available) return;
                // 進行方向が一度も反転していないときは、直線の再通過とみなさない。
                if (!Array.Exists(points, p => Math.Cos(p.Yaw)<0)) return;
                var marker=log.Column("courseMarker");
                if (marker!=null)
                {
                    double prior=-1;
                    for (int i=0;i<points.Length;i++)
                    {
                        if (marker[i]!=1 || (i>0 && marker[i-1]==1)) continue;
                        double d=points[i].Distance;
                        if (d-prior<80) continue;
                        Anchor a;
                        if (prior>1000 && d-prior>=240 && d-prior<=2000 &&
                            Straight(prior+30,d-30,false,out a)) Add(a);
                        prior=d;
                    }
                }
                // 終了フラグだけでは誤検出を除けないため、白線の位置と方向も照合する。
                if (end>1000 && Meta(log,"emcStop",-1)==0 && Meta(log,"goalMarkerOnsetValid",0)==1)
                {
                    double goal=Meta(log,"goalMarkerOnset_p",0)/WheelTrajectory.WheelScale.ForLog(log).PulsesPerMm;
                    if (goal>0 && Math.Abs(goal-end)<250)
                    {
                        foreach (int length in new[]{300,230,170,125})
                        {
                            Anchor a;
                            if (!Straight(end-length-15,end-15,false,out a)) continue;
                            Add(a,true);
                            break;
                        }
                    }
                }
                // 隣接する直線でも観測差があるので、周回ごとのばらつきを平滑化する。
                var raw=anchors.ToArray();
                for (int i=1;i<raw.Length-1;i++)
                {
                    Anchor a=raw[i];
                    a.Angle=.5*(a.Angle+Interpolate(raw[i-1],raw[i+1],a.Time));
                    anchors[i]=a;
                }
            }

            void Add(Anchor a, bool goal=false)
            {
                Anchor last=anchors[anchors.Count-1];
                double seconds=(a.Time-last.Time)/1000, delta=a.Angle-last.Angle;
                if (seconds<.8 || Math.Abs(delta)>Math.Min(12,1.25+.45*seconds)*Rad) return;
                if (goal)
                {
                    // 短い走行では終端の観測誤差がドリフトより大きくなり得る。
                    // 0.25°/秒は補正を弱める目安で、ジャイロの校正値には使わない。
                    double drift=.25*seconds*Rad;
                    double noise=a.Scatter*a.Scatter+last.Scatter*last.Scatter;
                    a.Angle=last.Angle+delta*drift*drift/(drift*drift+noise);
                }
                anchors.Add(a);
            }

            static double Interpolate(Anchor a, Anchor b, double t)
            {
                return a.Angle+(b.Angle-a.Angle)*Math.Max(0,Math.Min(1,(t-a.Time)/(b.Time-a.Time)));
            }

            // 各区間の移動ベクトルを回して再積算する。観測範囲の外では直近の補正量を保つ。
            public void Apply(double[] x, double[] y, double[] heading)
            {
                if (!Available) return;
                double oldX=0,oldY=0,px=0,py=0,previous=anchors[0].Angle;
                int k=0;
                for (int i=0;i<time.Length;i++)
                {
                    while (k+1<anchors.Count && time[i]>=anchors[k+1].Time) k++;
                    double current=k+1==anchors.Count ? anchors[k].Angle : Interpolate(anchors[k],anchors[k+1],time[i]);
                    double mid=(previous+current)*.5, c=Math.Cos(mid),s=Math.Sin(mid);
                    double dx=x[i]-oldX, dy=y[i]-oldY;
                    px+=dx*c+dy*s; py+=dy*c-dx*s;
                    oldX=x[i]; oldY=y[i]; previous=current;
                    if (!Course.Finite(px) || !Course.Finite(py)) throw new ArithmeticException("角度補正の範囲外です。");
                    x[i]=px; y[i]=py;
                    if (heading!=null) heading[i]+=current;
                }
            }
        }
    }
}
