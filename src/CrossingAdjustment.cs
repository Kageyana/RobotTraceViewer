using System;
using System.Collections.Generic;
using System.Globalization;

namespace RobotTraceViewer
{
    internal sealed partial class WhiteLine
    {
        internal sealed partial class HeadingAdjustment
        {
            public int CrossingPairs { get; private set; }

            public void RefineCrossings(LogData log, SensorTrajectory.Result sensor)
            {
                if (!Available) return;
                string reason;
                try { reason = FitCrossings(log, sensor); }
                catch (FormatException) { reason = "記録値または校正情報が不正です。"; }
                catch (ArithmeticException) { reason = "数値計算が不安定です。"; }
                if (reason != null) Description += Environment.NewLine + "交差点補正なし　" + reason;
            }

            string FitCrossings(LogData log, SensorTrajectory.Result sensor)
            {
                if (sensor == null) return "滑り補正のセンサー推定が必要です。";
                if (anchors.Count != 2 || (automatic && !measuredGoal.HasValue) || Meta(log,"emcStop",-1)!=0 || Meta(log,"closureValid",0)!=1 ||
                    Meta(log,"goalMarkerOnsetValid",0)!=1 || Meta(log,"sgMarkerAtLogEnd",0)!=2)
                    return "1周の完走記録と開始・終端の直線を確認できません。";
                var marks=log.Column("courseMarker");
                if (marks==null || Array.FindAll(marks, m=>m==3).Length<6)
                    return "横断線の記録が6回未満です。";

                // 復元白線の座標は使わず、外側6素子の横断線検出だけを共用する。
                var adc=new double[10][];
                for (int k=0;k<10;k++) adc[k]=Required(log,"lSensorCari"+k);
                var line=new WhiteLine();
                var l=log.Column("encTotalL"); var r=log.Column("encTotalR");
                double divisor=2*WheelTrajectory.WheelScale.ForLog(log).PulsesPerMm;
                line.Samples.Add(new Sample());
                for (int k=0;k<time.Length;k++)
                {
                    double d=(l[k]+r[k])/divisor;
                    if (d<=line.Samples[k].Distance) return "車輪距離が単調に増加していません。";
                    line.Samples.Add(new Sample { Row=k+1, Distance=d, Angle=sensor.Heading[k],
                        Point=Detector(sensor,k) });
                }
                var events=line.Crossings(log,adc);
                if (events.Count<6 || events.Count>24) return "横断線の位置を十分に絞れません。";
                var pairs=new List<Crossing>();
                var partner=new int[events.Count];
                for (int i=0;i<events.Count;i++)
                {
                    partner[i]=-1;
                    Crossing a=events[i];
                    for (int j=0;j<events.Count;j++)
                    {
                        Crossing b=events[j];
                        if (Math.Abs(a.Distance-b.Distance)<500 ||
                            Math.Abs(a.Direction.Dot(b.Direction))>.35 ||
                            (a.Position-b.Position).Length>80) continue;
                        if (partner[i]>=0) return "同じ横断線に複数の対応候補があります。";
                        partner[i]=j;
                    }
                }
                double end=line.Samples[time.Length].Distance, energy=0;
                int longPairs=0;
                for (int i=0;i<events.Count;i++)
                {
                    int j=partner[i];
                    if (j<=i || partner[j]!=i) continue;
                    Crossing a=events[i], b=events[j];
                    if (!Centered(line,a,adc) || !Centered(line,b,adc)) continue;
                    if (b.Distance-a.Distance>.1*end) longPairs++;
                    pairs.Add(a); pairs.Add(b);
                    energy+=(b.Position-a.Position).Dot(b.Position-a.Position);
                }
                int count=pairs.Count/2;
                if (count<3 || longPairs<2) return "一意に照合できる交差点が3組未満、または再通過の間隔が短すぎます。";
                if (refineGoal)
                {
                    // 横位置の更新時に、照合済みの組の相対位置変化を制限する。
                    foreach (Crossing c in pairs) crossingRows.Add(line.Lower(c.Distance)-1);
                }
                const double noiseMm=8;
                if (energy<=count*noiseMm*noiseMm) return "再通過差が観測のばらつきの範囲内です。";

                double[] yaw=log.Column("imuAngle_Z");
                double[] change=Estimate(line,pairs,sensor,yaw,noiseMm,automatic);
                if (automatic)
                {
                    double endChange=0;
                    foreach (double step in change) endChange+=step;
                    if (Math.Abs(endChange)>.75)
                    {
                        // 終端の白線との不一致が大きい解は破棄する。旧方式の候補も全判定を通す。
                        Description+=Environment.NewLine+"統合推定による終端の変化が0.75°を超えたため、従来の交差点照合を検証しました。";
                        change=Estimate(line,pairs,sensor,yaw,noiseMm,false);
                    }
                }
                var result=new SensorTrajectory.Result { X=new double[time.Length], Y=new double[time.Length],
                    Heading=new double[time.Length] };
                Vec pos=new Vec(), before=new Vec();
                double angle=0,peak=0;
                for (int k=0;k<time.Length;k++)
                {
                    // 単位は度。車体速度を変えず、区間の移動方向だけを更新する。
                    angle+=change[k];
                    peak=Math.Max(peak,Math.Abs(angle));
                    if (!Course.Finite(angle) || peak>2 || Math.Abs(change[k])>.025)
                        return "追加方位が累計2°または1行0.025°を超えます。";
                    Vec point=new Vec(sensor.X[k],sensor.Y[k]), step=point-before;
                    Vec v=Vec.Forward((angle-.5*change[k])*Rad);
                    pos+=v*step.Y+v.Right*step.X;
                    before=point;
                    result.X[k]=pos.X; result.Y[k]=pos.Y;
                    result.Heading[k]=sensor.Heading[k]+angle*Rad;
                }
                if (Math.Abs(angle)>.75) return "終端の方位の変化が0.75°を超えます。";
                double error=0;
                for (int i=0;i<pairs.Count;i+=2)
                {
                    Vec delta=AtCrossing(line,pairs[i],result)-AtCrossing(line,pairs[i+1],result);
                    double prior=(pairs[i].Position-pairs[i+1].Position).Length;
                    if (delta.Length>prior+noiseMm || delta.Length>3*noiseMm)
                        return "再通過差が大きく残る交差点があります。";
                    error+=delta.Dot(delta);
                }
                if (!(error<.5*energy)) return "再通過差の二乗和が半分以下になりません。";

                sensor.X=result.X; sensor.Y=result.Y; sensor.Heading=result.Heading;
                CrossingPairs=count;
                if (automatic)
                {
                    double drift=(anchors[1].Angle-anchors[0].Angle)/Rad+angle;
                    Summary=string.Format(CultureInfo.InvariantCulture,
                        "{0}開始 {1:+0.00;-0.00;0.00}°　ドリフト {2:+0.00;-0.00;0.00}°",
                        ShortAdjusted ? "短区間　" : ExtendedStart ? "白線　" : "",
                        anchors[0].Angle/Rad,drift);
                    Description="白線のみ　"+Description+Environment.NewLine+"統合後　"+Summary;
                }
                Summary+="　交差"+count+"組";
                Description+=Environment.NewLine+string.Format(CultureInfo.InvariantCulture,
                    "交差{0}組　再通過差 RMS {1:F1} → {2:F1} mm　追加方位 最大 {3:F2}°、終端 {4:+0.00;-0.00;0.00}°",
                    count,Math.Sqrt(energy/count),Math.Sqrt(error/count),peak,angle);
                return null;
            }

            static Vec Detector(SensorTrajectory.Result s,int k)
            {
                return new Vec(s.X[k],s.Y[k])+Vec.Forward(s.Heading[k])*Front[4];
            }

            // 横断線そのものが明るい間は車軸の横位置を決められない。手前の白線から外れた通過は除く。
            static bool Centered(WhiteLine line,Crossing c,double[][] adc)
            {
                int lo=Math.Max(1,line.Lower(c.Distance-60)), hi=line.Lower(c.Distance-20);
                int seen=0;
                line.BrightThreshold=800;
                for (int j=lo;j<hi;j++)
                {
                    Observation o=line.MeasureObservation(adc,j-1);
                    if (o.Groups!=1 || o.Width>5 || o.Total<1200) continue;
                    if (Math.Abs(o.Weighted.X)>8*o.Total) return false;
                    seen++;
                }
                return seen>=4 && 4*seen>=3*(hi-lo);
            }

            static Vec AtCrossing(WhiteLine line,Crossing c,SensorTrajectory.Result s)
            {
                int i=line.Lower(c.Distance);
                double a=line.Samples[i-1].Distance, b=line.Samples[i].Distance;
                double fraction=(c.Distance-a)/(b-a);
                return Detector(s,i-2)*(1-fraction)+Detector(s,i-1)*fraction;
            }

            // 方位増分の共分散を P、再通過差の微分を J として
            // -P J' (J P J' + R)^(-1) e を求める。行数の二乗の行列は作らない。
            double[] Estimate(WhiteLine line,List<Crossing> pairs,SensorTrajectory.Result s,double[] yaw,double noise,bool joint)
            {
                int n=time.Length, last=pairs.Count, rows=last+1;
                var jac=new double[rows][];
                var residual=new double[rows];
                // 自動では、照合に使った仮の時間比例ドリフトを観測に数えない。
                // 開始方向は座標の基準。交差点間の距離だけから共通の回転は決まらない。
                Anchor start=anchors[0], goal=measuredGoal.GetValueOrDefault();
                double[] provisional=joint ? new double[n] : null;
                double previous=start.Angle;
                var variance=new double[n]; var gain=new double[n]; var bias=new double[n];
                for (int i=0;i<rows;i++) jac[i]=new double[n];
                for (int k=0;k<n;k++)
                {
                    double dt=(time[k]-(k==0?0:time[k-1]))*.001;
                    double turn=yaw[k]-(k==0?0:yaw[k-1]);
                    if (joint)
                    {
                        double current=Interpolate(start,anchors[1],time[k]);
                        provisional[k]=(current-previous)/Rad;
                        previous=current;
                        double span=Math.Min(time[k],goal.Time)-Math.Max(k==0?0:time[k-1],start.Time);
                        if (span<=0 || dt<=0) continue;
                        turn*=span/(dt*1000);
                        dt=span*.001;
                    }
                    // 時間と旋回量に伴う分散 [deg²]。一定の倍率差・ゼロ点差は全行で相関する。
                    variance[k]=.10*.10*dt+.15*.15*Math.Abs(turn*Rad);
                    gain[k]=.002*turn; bias[k]=(joint ? .25 : .05)*dt;
                    jac[last][k]=1;
                }
                for (int i=0;i<last;i+=2)
                {
                    Crossing a=pairs[i], b=pairs[i+1];
                    Vec e=b.Position-a.Position;
                    residual[i]=e.X; residual[i+1]=e.Y;
                    // 増分を変えると、その区間の中点より先のベクトルが回転する。
                    int first=line.Lower(a.Distance)-1, second=line.Lower(b.Distance)-1;
                    for (int k=0;k<second;k++)
                    {
                        Vec mid=new Vec(s.X[k]+(k==0?0:s.X[k-1]),s.Y[k]+(k==0?0:s.Y[k-1]))*.5;
                        Vec v=(k<first?e:b.Position-mid).Right*Rad;
                        jac[i][k]=v.X; jac[i+1][k]=v.Y;
                    }
                }
                double endVariance=.55*.55;
                if (joint)
                {
                    // 真の増分を u、仮の増分を p とすると位置残差は e + J(u-p)。
                    // 終端は縮小前の白線の角度差を一度だけ入れ、両方の直線のばらつきを使う。
                    for (int i=0;i<last;i++)
                        for (int k=0;k<n;k++) residual[i]-=jac[i][k]*provisional[k];
                    residual[last]=(start.Angle-goal.Angle)/Rad;
                    endVariance=(start.Scatter*start.Scatter+goal.Scatter*goal.Scatter)/(Rad*Rad);
                }
                var cov=new double[rows][];
                var mat=new double[rows*rows];
                for (int i=0;i<rows;i++)
                {
                    cov[i]=new double[n];
                    double g=0,b=0;
                    for (int k=0;k<n;k++) { g+=jac[i][k]*gain[k]; b+=jac[i][k]*bias[k]; }
                    for (int k=0;k<n;k++) cov[i][k]=jac[i][k]*variance[k]+g*gain[k]+b*bias[k];
                    for (int j=0;j<=i;j++)
                    {
                        double sum=0;
                        for (int k=0;k<n;k++) sum+=cov[i][k]*jac[j][k];
                        mat[i*rows+j]=mat[j*rows+i]=sum;
                    }
                    // 既存の終端方位には誤差を許す。始終点の位置は拘束しない。
                    double uncertainty=i==last ? endVariance : noise*noise;
                    if (joint && i<last)
                    {
                        // 外側素子の検出位置の幅を一様分布の幅とみなし、二通過分の分散を加える。
                        int first=i-i%2;
                        double a=pairs[first].Spread, bwidth=pairs[first+1].Spread;
                        uncertainty+=(a*a+bwidth*bwidth)/12;
                    }
                    mat[i*rows+i]+=uncertainty;
                }
                SensorTrajectory.SolvePositive(mat,residual);
                var change=new double[n];
                for (int i=0;i<rows;i++)
                    for (int k=0;k<n;k++) change[k]-=cov[i][k]*residual[i];
                // 表示用の軌跡には仮の増分が既に含まれるので、差分だけ回転する。
                if (joint)
                    for (int k=0;k<n;k++) change[k]-=provisional[k];
                return change;
            }
        }
    }
}
