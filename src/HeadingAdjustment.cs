using System;
using System.Collections.Generic;
using System.Globalization;

namespace RobotTraceViewer
{
    internal sealed partial class WhiteLine
    {
        // 既存の白線復元と素子位置・観測判定だけを共有する。一次や計画の座標は参照しない。
        internal sealed partial class HeadingAdjustment
        {
            struct Point
            {
                public double Distance, Time, Weight, Yaw;
                public Vec Position, Detector;
                public double Lateral;
                public Vec Projected(double gain)
                {
                    return gain==1 ? Position : Position+Vec.Forward(Yaw).Right*((gain-1)*Lateral);
                }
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

            public bool ExtendedStart { get; private set; }
            public bool ShortAdjusted { get; private set; }
            readonly bool automatic;
            Anchor? measuredGoal;
            string startInfo;

            public HeadingAdjustment(LogData log, bool legacy=false, bool learnLateral=false, bool integrate=false, bool refine=false)
            {
                automatic=integrate && !legacy;
                refineGoal=automatic && refine && LogItem.Mode(log.Meta)=="PRIMARY";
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
                    FindAnchors(log,legacy,automatic || (learnLateral && !legacy));
                    if (!Available)
                    {
                        Description = "スタート直後に白線の方向が安定した区間がありません。";
                        return;
                    }
                    if (refineGoal && measuredGoal.HasValue && anchors.Count==2 && initial.Count==0 && startLength>=100)
                        CaptureWindows(log,100);
                    double start = anchors[0].Angle;
                    string drift = anchors.Count==1 ? "推定できず" : string.Format(CultureInfo.InvariantCulture,
                        "{0:+0.00;-0.00;0.00}°（直線{1}か所）",(anchors[anchors.Count-1].Angle-start)/Rad,anchors.Count-1);
                    Summary = string.Format(CultureInfo.InvariantCulture,
                        "開始 {0:+0.00;-0.00;0.00}°　ドリフト {1}",start/Rad,drift);
                    if (ShortAdjusted) Summary = "短区間　" + Summary;
                    if (ExtendedStart) Summary = "白線　" + Summary;
                    Description = Summary + Environment.NewLine + startInfo +
                        (anchors.Count==1 ? "　同方向の再通過直線を確認できません。" : "") +
                        (motor ? "　電流・電圧で重み付け" : "　電流・電圧の重みなし");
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
                        Detector=axle+v*Front[4], Lateral=p.X, Position=axle+v*p.Y+v.Right*p.X };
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
            bool Straight(double from, double to, bool start, out Anchor result, bool allowSteering=false, double gain=1)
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
                    w+=p.Weight; t+=p.Time*p.Weight; yaw+=Math.Sin(p.Yaw)*p.Weight; center+=p.Projected(gain)*p.Weight;
                    used++;
                }
                double span=to-from;
                if (used<10 || used<.75*(hi-lo) || to-last>25 || high-low>(start ? (allowSteering ? 6 : 2.5) : 10)*Rad) return false;
                center*=1/w;
                // 終点の前後位置や周回長は固定しない。遠くの別の直線は使わない。
                if (!start && (Math.Abs(center.X)>Math.Min(400,60+.007*to) ||
                    center.Y>Math.Min(800,to*.25) || center.Y < -2500)) return false;
                double xx=0,yy=0,xy=0;
                for (int i=lo;i<hi;i++)
                {
                    Point p=points[i];
                    Vec v=p.Projected(gain)-center;
                    xx+=p.Weight*v.X*v.X; yy+=p.Weight*v.Y*v.Y; xy+=p.Weight*v.X*v.Y;
                }
                if (yy<w*span*span/30) return false;
                double slope=xy/yy, rms=Math.Sqrt(Math.Max(0,(xx-slope*xy)/w));
                if (Math.Abs(slope)>(start ? .12 : .30) || rms>Math.Min(span>=400 ? 2.5 : 1.25,.011*span)) return false;
                if (allowSteering && rms>1) return false;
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

            // 発進時に車体の向きが変わっても、前方の観測点が直線上に並ぶ場合がある。
            // 先頭を除く長さを変えて傾きを照合し、操舵後に車体方位が安定したか確かめる。
            bool SettledStart(int length, out Anchor full)
            {
                Anchor trimmed, tail;
                double arm=Front[4];
                if (!Straight(0,length,true,out full,true) ||
                    !Straight(arm/2,length,true,out trimmed,true) ||
                    !Straight(arm,length,true,out tail)) return false;
                if (Math.Abs(full.Angle-trimmed.Angle)>.75*Rad ||
                    Math.Abs(full.Angle-tail.Angle)>.75*Rad ||
                    Math.Abs(trimmed.Angle-tail.Angle)>.75*Rad) return false;
                double sum=0, weight=0;
                int end=Lower(length);
                for (int i=Lower(arm);i<end;i++)
                {
                    Point p=points[i];
                    sum+=p.Weight*p.Yaw;
                    weight+=p.Weight;
                }
                if (weight<=0 || Math.Abs(sum/weight+tail.Angle)>Rad) return false;
                // 同じ観測を含むので、独立な測定として分散を縮めない。
                full.Angle=Median(new List<double>{full.Angle,trimmed.Angle,tail.Angle});
                return true;
            }

            // 中央付近の輝度重心から白線までの横距離を推定する係数を、同じ走行の直線で求める。
            // 各区間で未知の白線の位置と傾きを除き、センサ先端の横移動と重心の変化を比較する。
            bool BlockGain(int lo, int hi, double[] marker, out double gain)
            {
                gain=0;
                int n=hi-lo;
                if (n<50) return false;
                double low=points[lo].Yaw, high=low, heading=0;
                Vec center=new Vec();
                double lateral=0;
                for (int i=lo;i<hi;i++)
                {
                    Point p=points[i];
                    if (p.Weight<=0 || marker[i]!=0 || Math.Abs(p.Lateral)>4) return false;
                    low=Math.Min(low,p.Yaw); high=Math.Max(high,p.Yaw);
                    heading+=p.Yaw; center+=p.Detector; lateral+=p.Lateral;
                }
                if (high-low>2.5*Rad) return false;
                Vec dir=Vec.Forward(heading/n);
                center*=1.0/n;
                double ss=0,sx=0,sb=0,xx=0,xb=0,bb=0;
                for (int i=lo;i<hi;i++)
                {
                    Point p=points[i];
                    Vec delta=p.Detector-center;
                    double s=delta.Dot(dir), x=delta.Dot(dir.Right), b=p.Lateral-lateral/n;
                    ss+=s*s; sx+=s*x; sb+=s*b; xx+=x*x; xb+=x*b; bb+=b*b;
                }
                if (ss<n*400.0*400/30) return false;
                xx-=sx*sx/ss; xb-=sx*sb/ss; bb-=sb*sb/ss;
                if (bb<n*.01 || xx+2*xb+bb>n*.6*.6) return false;
                gain=-xb/bb;
                return Course.Finite(gain);
            }

            // 係数を求めた側と反対側の直線で、開始区間と同じ長さの窓を検証する。
            // 窓と前後10 mmを除いた部分を方向の基準にする。角度はすべてラジアン。
            struct LineFit
            {
                double sw,sx,sy,sxx,sxy;
                public void Add(double x,double y)
                {
                    sw++; sx+=x; sy+=y; sxx+=x*x; sxy+=x*y;
                }
                public bool Angle(out double value)
                {
                    value=0;
                    double den=sw*sxx-sx*sx;
                    if (sw<10 || den<=0) return false;
                    value=Math.Atan((sw*sxy-sx*sy)/den);
                    return Course.Finite(value);
                }
            }

            double ValidateGain(List<int> blocks,int first,int last,int length,double gain)
            {
                int count=0;
                double before=0, after=0;
                for (int j=first;j<last;j++)
                {
                    int lo=blocks[j];
                    double left=Math.Floor(points[lo].Distance/400)*400;
                    int hi=Lower(left+400);
                    Vec origin=points[lo].Detector, dir=Vec.Forward(points[lo].Yaw);
                    for (int offset=0;offset+length<=400;offset+=length+5)
                    {
                        LineFit reference=new LineFit(), basic=new LineFit(), adjusted=new LineFit();
                        for (int i=lo;i<hi;i++)
                        {
                            Point p=points[i];
                            Vec delta=p.Detector-origin;
                            double s=delta.Dot(dir), x=delta.Dot(dir.Right);
                            double d=p.Distance-left-offset;
                            if (d< -10 || d>=length+10) reference.Add(s,x+p.Lateral);
                            if (d<0 || d>=length) continue;
                            basic.Add(s,x+p.Lateral);
                            adjusted.Add(s,x+gain*p.Lateral);
                        }
                        double r,a,b;
                        if (!reference.Angle(out r) || !basic.Angle(out a) || !adjusted.Angle(out b)) continue;
                        before+=(a-r)*(a-r);
                        after+=(b-r)*(b-r);
                        count++;
                    }
                }
                // 各半分で少なくとも4区間分の窓が必要。改善が弱いときは元の換算に近づける。
                return count>=4*(400/(length+5)) && before>0 ? Math.Max(0,1-after/before) : 0;
            }


            string ShortHeading(LogData log,int length,ref Anchor start)
            {
                var marker=log.Column("courseMarker");
                if (marker==null || Meta(log,"closureValid",0)!=1 || Meta(log,"emcStop",-1)!=0 ||
                    Meta(log,"sgMarkerAtLogEnd",0)!=2 || Meta(log,"goalMarkerOnsetValid",0)!=1)
                    return "1周の完走記録がありません。";
                int last=Lower(length);
                for (int i=0;i<last;i++)
                    if (points[i].Weight<=0 || Math.Abs(points[i].Lateral)>4 || marker[i]!=0)
                        return "開始直後の白線がセンサ中央で安定しません。";
                var gains=new List<double>();
                var blocks=new List<int>();
                // 開始区間は係数推定から除く。距離の飛びがあっても記録行数に比例する回数で終了する。
                for (int lo=Lower(400);lo<points.Length;)
                {
                    double end=(Math.Floor(points[lo].Distance/400)+1)*400;
                    if (end>points[points.Length-1].Distance) break;
                    int hi=Lower(end);
                    double k;
                    if (BlockGain(lo,hi,marker,out k)) { gains.Add(k); blocks.Add(lo); }
                    lo=Math.Max(hi,lo+1);
                }
                int half=gains.Count/2;
                if (half<4) return "係数を推定できる直線が8区間未満です。";
                double early=Median(gains.GetRange(0,half)), late=Median(gains.GetRange(half,gains.Count-half));
                double gain=Median(gains);
                if (gain<.1 || gain>.9 || Math.Abs(early-late)>.20 ||
                    Median(gains.ConvertAll(x=>Math.Abs(x-gain)))>.15)
                    return "直線から求めた横位置の係数が範囲外か、区間ごとの差が大きすぎます。";
                if (automatic)
                {
                    // 前後半の推定誤差の改善率のうち小さい側だけを反映する。
                    double weight=Math.Min(ValidateGain(blocks,0,half,length,late),
                        ValidateGain(blocks,half,blocks.Count,length,early));
                    if (!(weight>0)) return "前後半を入れ替えた検証で方向の改善を確認できません。";
                    // 前後半の両方で部分反映を上回る場合だけ、推定値をそのまま使う。
                    if (refineGoal && final.Count>0 &&
                        ValidateGain(blocks,0,half,length,late)>ValidateGain(blocks,0,half,length,1+weight*(late-1)) &&
                        ValidateGain(blocks,half,blocks.Count,length,early)>ValidateGain(blocks,half,blocks.Count,length,1+weight*(early-1)))
                        weight=1;
                    startInfo+=string.Format(CultureInfo.InvariantCulture,
                        "　横位置の係数 {0:F3} を別区間で検証し、{1:F0}%反映しました。",gain,100*weight);
                    gain=1+weight*(gain-1);
                }
                Anchor candidate;
                if (!Straight(0,length,true,out candidate,false,gain)) return "換算後の白線が直線の条件を満たしません。";
                candidate.Angle*=length/150.0;
                if (Math.Abs(candidate.Angle-start.Angle)>Rad) return "開始方位の変更が1°を超えます。";
                startInfo+=string.Format(CultureInfo.InvariantCulture,
                    "　直線{0}区間、横位置の係数 {1:F3}、開始 {2:+0.00;-0.00;0.00}° → {3:+0.00;-0.00;0.00}°",
                    gains.Count,gain,start.Angle/Rad,candidate.Angle/Rad);
                start=candidate;
                ShortAdjusted=true;
                return null;
            }


            void FindAnchors(LogData log, bool legacy, bool learnLateral)
            {
                double end=points[points.Length-1].Distance;
                if (end<350) return;
                Anchor start;
                foreach (int length in new[]{350,280,210,150,100,70})
                {
                    if (!Straight(0,length,true,out start)) continue;
                    // 短い区間では1 mmの観測差が角度に大きく影響する。
                    startLength=length;
                    start.Angle*=Math.Min(1,length/150.0);
                    startInfo=string.Format("開始直後の {0} mm を使いました。",length);
                    if (legacy) startInfo="従来方式　"+startInfo;
                    else if (length<150)
                    {
                        startInfo+="長い区間で白線方向の一致または車体方位の安定を確認できません。";
                        foreach (int span in new[]{350,280,210})
                        {
                            Anchor extended;
                            if (!SettledStart(span,out extended)) continue;
                            startInfo=string.Format(CultureInfo.InvariantCulture,
                                "発進直後の {0} mm で白線の向きを3区間で照合しました。従来の推定は {1} mm で {2:F2}° です。",
                                span,length,start.Angle/Rad);
                            start=extended;
                            startLength=span;
                            ExtendedStart=true;
                            break;
                        }
                    }
                    if (learnLateral)
                    {
                        if (length<150 && !ExtendedStart)
                        {
                            if (refineGoal) CaptureWindows(log,length);
                            string reason=ShortHeading(log,length,ref start);
                            if (reason!=null) startInfo+="　横位置の推定なし　"+reason;
                        }
                        else startInfo+="　開始方位に長い直線を使えるため、短区間の推定は不要です。";
                    }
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
                    measuredGoal=a;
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
