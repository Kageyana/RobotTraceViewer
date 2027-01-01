using System;
using System.Collections.Generic;
using System.Globalization;

namespace RobotTraceViewer
{
    internal sealed partial class WhiteLine
    {
        internal sealed partial class HeadingAdjustment
        {
            readonly bool refineGoal;
            int startLength;
            readonly List<int> crossingRows = new List<int>();
            struct Reading
            {
                public int Row;
                public Vec Local;
            }
            readonly List<Reading> initial = new List<Reading>(), final = new List<Reading>();
            public bool GoalUsed { get; private set; }

            // マーカーを最初に検出した距離を、一次走行の記録行の間で補間する。
            void CaptureWindows(LogData log,int span)
            {
                if (Meta(log,"emcStop",-1)!=0 || Meta(log,"closureValid",0)!=1 ||
                    Meta(log,"sgMarkerAtLogEnd",0)!=2 || Meta(log,"goalMarkerOnsetValid",0)!=1) return;
                double onset=Meta(log,"goalMarkerOnset_p",0);
                var progress=log.Column("encTotalOptimal");
                var marks=log.Column("courseMarker");
                if (progress==null || marks==null || onset<=0) return;
                double goal=0,seen=0;
                for (int i=0;i<points.Length;i++)
                {
                    if (points[i].Weight>0) seen=points[i].Distance;
                    if (points[i].Distance-seen>MaxGap) return;
                }
                for (int i=1;i<points.Length;i++)
                {
                    if (!(progress[i]>progress[i-1]) || points[i].Distance<=points[i-1].Distance) return;
                    if (progress[i-1]<onset && onset<=progress[i])
                    {
                        double f=(onset-progress[i-1])/(progress[i]-progress[i-1]);
                        goal=points[i-1].Distance+f*(points[i].Distance-points[i-1].Distance);
                    }
                }
                double tail=points[points.Length-1].Distance-goal;
                if (goal<=0 || tail<Origin || tail>250) return;
                // 前方95 mmのセンサで、発進直後とゴールの前後の直線部分を観測する。
                if (!Window(0,span,initial,marks) || !Window(goal-70,goal+30,final,marks))
                {
                    initial.Clear(); final.Clear();
                }
            }

            bool Window(double from,double to,List<Reading> list,double[] markers)
            {
                int lo=Lower(from),hi=Lower(to);
                for (int i=lo;i<hi;i++)
                {
                    Point p=points[i];
                    if (markers[i]!=0 && markers[i]!=1) return false;
                    if (!(p.Weight>0) || Math.Abs(p.Lateral)>9.5) continue;
                    Vec v=Vec.Forward(p.Yaw);
                    list.Add(new Reading{Row=i,Local=new Vec(p.Lateral,Front[4]+(p.Position-p.Detector).Dot(v))});
                }
                return list.Count>=10 && 4*list.Count>=3*(hi-lo) &&
                    points[list[list.Count-1].Row].Distance-points[list[0].Row].Distance>=(to-from)*.75;
            }

            // 中央値を使い、一部の素子で生じる輝度の飛びを抑える。
            static Vec Center(List<Reading> samples,SensorTrajectory.Result s,int parity,out double scatter)
            {
                var xs=new List<double>();
                double y=0;
                for (int i=0;i<samples.Count;i++)
                {
                    if (parity>=0 && i%2!=parity) continue;
                    Reading r=samples[i];
                    int k=r.Row;
                    Vec dir=Vec.Forward(s.Heading[k]);
                    Vec p=new Vec(s.X[k],s.Y[k])+dir*r.Local.Y+dir.Right*r.Local.X;
                    xs.Add(p.X);
                    y+=p.Y;
                }
                double x=Median(xs);
                scatter=1.4826*Median(xs.ConvertAll(v=>Math.Abs(v-x)));
                return new Vec(x,y/xs.Count);
            }

            public void RefineGoal(LogData log,SensorTrajectory.Result sensor)
            {
                if (!Available) return;
                if (sensor==null || !refineGoal || final.Count==0 || anchors.Count!=2 || !measuredGoal.HasValue)
                {
                    Description+=Environment.NewLine+"白線の横位置は未使用　"+
                        (sensor==null ? "滑り補正のセンサー推定が必要です。" :
                         !refineGoal ? "一次走行が対象です。" : "1周の完走記録、検出距離または前後の直線が不足しています。");
                }
                else
                {
                    string reason;
                    try { reason=UpdateGoal(log.Column("imuAngle_Z"),sensor); }
                    catch (ArithmeticException) { reason="数値計算が不安定です。"; }
                    if (reason!=null) Description+=Environment.NewLine+"白線の横位置は未使用　"+reason;
                }
                if (sensor!=null)
                {
                    double h=sensor.Heading[time.Length-1];
                    Description+=Environment.NewLine+string.Format(CultureInfo.InvariantCulture,
                        "ログ末尾の車体方位 {0:+0.00;-0.00;0.00}°　交差点の方位補正 {1}組",
                        Math.Atan2(Math.Sin(h),Math.Cos(h))/Rad,CrossingPairs);
                }
            }

            string UpdateGoal(double[] yaw,SensorTrajectory.Result s)
            {
                double a,b,tmp;
                Vec origin=Center(initial,s,-1,out a), goal=Center(final,s,-1,out b);
                double gap=goal.X-origin.X;
                if (goal.Y>=origin.Y-240 || goal.Y<origin.Y-2000 || a>1.25 || b>1.25)
                    return "両直線の前後関係または横位置のばらつきが範囲外です。";
                // 19 mm幅の一様分布相当の分散を下限とする。施工・取付誤差をゼロとしない。
                double noise=19.0*19/12+a*a+b*b;
                for (int i=0;i<2;i++)
                {
                    double d=Center(final,s,i,out tmp).X-Center(initial,s,i,out tmp).X;
                    if (d*gap<=0 || Math.Abs(d-gap)>Math.Sqrt(noise))
                        return "交互に分けた白線の観測が一致しません。";
                }

                // 既存解を中心とする方位増分の重み付き最小二乗。
                // 方位の総変化は維持し、交差点では再通過差の変化だけを抑える。
                // 白線の方向差や交差位置の残差をもう一度入力しない。
                int n=time.Length, rows=2+crossingRows.Count;
                int lo=initial[initial.Count-1].Row+1, hi=final[0].Row;
                if (hi<=lo) return "観測区間の間隔が不足しています。";
                var j=new double[rows][];
                for (int i=0;i<rows;i++) j[i]=new double[n];
                var variance=new double[n];
                for (int k=lo;k<hi;k++)
                {
                    Vec mid=new Vec(s.X[k-1]+s.X[k],s.Y[k-1]+s.Y[k])*.5;
                    variance[k]=.10*.10*(time[k]-time[k-1])*.001+.15*.15*Math.Abs((yaw[k]-yaw[k-1])*Rad);
                    j[0][k]=(goal.Y-mid.Y)*Rad;
                    j[1][k]=1;
                    for (int r=0;r<crossingRows.Count;r+=2)
                    {
                        int first=crossingRows[r], last=crossingRows[r+1];
                        if (k>=last) continue;
                        Vec v=(Detector(s,last)-(k<first ? Detector(s,first) : mid)).Right*Rad;
                        j[2+r][k]=v.X; j[3+r][k]=v.Y;
                    }
                }
                var mat=new double[rows*rows];
                var rhs=new double[rows];
                for (int i=0;i<rows;i++)
                {
                    for (int r=0;r<=i;r++)
                    {
                        double x=0;
                        for (int k=lo;k<hi;k++) x+=j[i][k]*variance[k]*j[r][k];
                        mat[i*rows+r]=mat[r*rows+i]=x;
                    }
                    mat[i*rows+i]+=i==0 ? noise : i==1 ? 0 : 8*8;
                }
                rhs[0]=1;
                SensorTrajectory.SolvePositive(mat,rhs);
                if (!(rhs[0]>0) || gap*gap*rhs[0]>9) return "横位置差が推定標準偏差の3倍を超えます。";

                var result=new SensorTrajectory.Result{X=new double[n],Y=new double[n],Heading=new double[n]};
                double angle=0,peak=0;
                Vec pos=new Vec(),previous=new Vec();
                for (int k=0;k<n;k++)
                {
                    double step=0;
                    for (int r=0;r<rows;r++) step-=gap*variance[k]*j[r][k]*rhs[r];
                    angle+=step;
                    peak=Math.Max(peak,Math.Abs(angle));
                    if (!Course.Finite(angle) || Math.Abs(step)>.025 || peak>.75)
                        return "横位置から求めた追加方位が1行0.025°または累計0.75°を超えます。";
                    Vec current=new Vec(s.X[k],s.Y[k]);
                    Vec delta=current-previous, dir=Vec.Forward((angle-step*.5)*Rad);
                    pos+=dir*delta.Y+dir.Right*delta.X;
                    previous=current;
                    result.X[k]=pos.X; result.Y[k]=pos.Y; result.Heading[k]=s.Heading[k]+angle*Rad;
                }
                if (Math.Abs(angle)>1e-8) return "終端の方位を維持できません。";
                for (int r=0;r<crossingRows.Count;r+=2)
                {
                    int i=crossingRows[r], k=crossingRows[r+1];
                    double before=(Detector(s,k)-Detector(s,i)).Length;
                    double after=(Detector(result,k)-Detector(result,i)).Length;
                    if (after>before+8 || after>24) return "交差点の再通過差が許容範囲を超えます。";
                }
                double left=Center(final,result,-1,out tmp).X-origin.X;
                if (!(Math.Abs(left)<Math.Abs(gap))) return "白線の横位置差が減りません。";
                s.X=result.X; s.Y=result.Y; s.Heading=result.Heading;
                GoalUsed=true;
                Summary+="　白線横位置";
                Description+=Environment.NewLine+string.Format(CultureInfo.InvariantCulture,
                    "開始・ゴールの白線 {0}・{1}点　横位置差 {2:F2} → {3:F2} mm　観測の標準偏差 {4:F2} mm　追加方位 最大 {5:F3}°（終端 0°）",
                    initial.Count,final.Count,gap,left,Math.Sqrt(noise),peak);
                return null;
            }
        }
    }
}
