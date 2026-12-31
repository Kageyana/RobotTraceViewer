using System;

namespace RobotTraceViewer
{
    // All clocks in ms relative to encoder count timestamps. Positive = later sensor report.
    internal static partial class SensorTrajectory
    {
        internal sealed class Timing
        {
            public double Gyro=2.5, Accel=1.1, GyroScore, AccelScore, RelativeScore;
            // The slip model uses Gyro and Accel. Projection uses the more
            // conservative heading delay, leaving the body-frame estimate intact.
            public double Projection=2.5, ProjectionWeight, CrossBandDelay;
            public bool SteadyTurn, RightRefined;
            public double RightWeight, TurnConfidence, DirectGyro, ExtraScore, SpeedMean, SpeedStd, SpeedAccel;
            public bool GyroMeasured, AccelMeasured, RelativeMeasured;
            public string Description
            {
                get {
                    return string.Format("センサー補正（EKF＋RTS）  エンコーダ基準の遅れ  ジャイロ {0:F2} ms（{1}）、加速度 {2:F2} ms（{3}）",
                        Gyro, GyroMeasured ? "推定" : RelativeMeasured && AccelMeasured ? "相対差から推定" : "公称値",
                        Accel, AccelMeasured ? "推定" : RelativeMeasured && GyroMeasured ? "相対差から推定" : "公称値")
                        + Environment.NewLine + string.Format("軌跡の方位に使う遅れ {0:F2} ms（{1}）", Projection,
                            SteadyTurn ? "等速走行の旋回から推定" : ProjectionWeight==0 ? "公称値" : ProjectionWeight==1 ? "推定" : "公称値と推定値の加重平均")
                        + (RightRefined ? Environment.NewLine+"旋回中の横速度を前後・左右の加速度から再推定" : "")
                        + (RightWeight>TurnConfidence ? string.Format("（平滑化した加速度から判定、反映率 {0:P0}）",RightWeight) : "");
                }
            }
        }
        static double Clip(double x,double low,double high) { return Math.Max(low,Math.Min(x,high)); }
        static double At(double[] data,double t)
        {
            if(t<=0) return data[0];
            if(t>=data.Length-1) return data[data.Length-1];
            int i=(int)t;
            return data[i]+(data[i+1]-data[i])*(t-i);
        }
        static double[] Grid(double[] times,double[] values,int n)
        {
            var a=new double[n];
            int i=0;
            for(int j=0;j<n;j++){
                while(i+1<times.Length && times[i+1]<=j) i++;
                a[j]=(j<=times[0] || i==times.Length-1) ? values[i] :
                    values[i]+(values[i+1]-values[i])*(j-times[i])/(times[i+1]-times[i]);
            }
            return a;
        }
        static double[] Derivative(double[] x)
        {
            var v=new double[x.Length];
            for(int i=1;i<x.Length-1;i++) v[i]=500*(x[i+1]-x[i-1]);
            return v;
        }
        // 3rd order Butterworth 36-80 Hz, 1 kHz grid. Forward/backward to avoid phase shifts.
        static readonly double[,] Sections={
            {.002040279141686727,.004080558283373454,.002040279141686727,-1.656242005025869,.7557454800484043},
            {1,0,-1,-1.625085971089164,.8332331461976438},
            {1,-2,1,-1.858621675295457,.9119008788826385}};
        // 55-90 Hz, 1 kHz grid, third-order Butterworth. Both filters are
        // bidirectional. Their passbands overlap, so their errors can correlate.
        static readonly double[,] ProjectionSections={
            {.001079489822069316,.002158979644138632,.001079489822069316,-1.627310731468113,.8011510705587512},
            {1,0,-1,-1.6014901554730423,.8769959726066463},
            {1,-2,1,-1.7955007992447112,.9159791781201189}};
        static double[] Band(double[] input, double[,] sections)
        {
            var a=(double[])input.Clone();
            for(int pass=0;pass<2;pass++){
                for(int j=0;j<3;j++){
                    double z1=0,z2=0;
                    for(int i=0;i<a.Length;i++){
                        double x=a[i],y=sections[j,0]*x+z1;
                        z1=sections[j,1]*x-sections[j,3]*y+z2;
                        z2=sections[j,2]*x-sections[j,4]*y;
                        a[i]=y;
                    }
                }
                Array.Reverse(a);
            }
            return a;
        }
        struct Match { public double Delay, Score; public bool Good; }
        // Estimate the motor term for each hypothetical delay from the same record.
        // Reaction at the rim ~ motor voltage * gain - rim acceleration.
        // Sum predicts forward force, difference predicts yaw torque.
        static Match Search(double[] signal,double[] reaction,double[] volts,int from,int to,double center,bool relative)
        {
            double xx=0,vv=0,xv=0;
            for(int i=from;i<to;i++){
                double x=reaction[i],v=volts==null?0:volts[i];
                xx+=x*x; vv+=v*v; xv+=x*v;
            }
            var best=new Match {Delay=center};
            if(xx<.0001*(to-from))return best;
            int start=relative?-12:0,stop=relative?24:32;
            for(int step=start;step<=stop;step++){
                double lag=step*.25,xy=0,vy=0,yy=0;
                int shift=(int)Math.Floor(lag);
                double f=lag-shift;
                for(int i=from;i<to;i++){
                    double y=(1-f)*signal[i+shift]+f*signal[i+shift+1];
                    xy+=reaction[i]*y; yy+=y*y;
                    if(volts!=null) vy+=volts[i]*y;
                }
                if(yy<.0001*(to-from))continue;
                double k=0;
                if(volts!=null){
                    double den=xy*vv-vy*xv;
                    k=den>0 ? Clip((vy*xx-xy*xv)/den,5,55) : 55;
                }
                double score=(xy+k*vy)/Math.Sqrt(Math.Max(1e-20,yy*(xx+2*k*xv+k*k*vv)));
                if(score>best.Score){
                    best.Delay=lag; best.Score=score;
                    best.Good=step>start && step<stop && score>(relative?.53:.55);
                }
            }
            return best;
        }
        static Match Find(double[] signal,double[] reaction,double[] voltage,double center,double[,] band=null)
        {
            band=band??Sections;
            var s=Band(signal,band);var x=Band(reaction,band);var v=voltage==null?null:Band(voltage,band);
            int half=s.Length/2;
            Match full=Search(s,x,v,80,s.Length-80,center,v==null);
            if(full.Good){
                var a=Search(s,x,v,80,half,center,v==null);
                var b=Search(s,x,v,half,s.Length-80,center,v==null);
                full.Good=a.Score>.35 && b.Score>.35 && Math.Abs(a.Delay-b.Delay)<=1.75;
            }
            return full;
        }
        // The mean wheel speed can stay nearly constant even in sharp turns.
        // Use complete, non-overlapping 50 ms averages on the 1 ms grid.
        // mean[] is the negative wheel mean used for the reaction estimate.
        static bool SteadySpeed(double[] mean,Timing clock)
        {
            int count=(mean.Length-1)/50;
            if(count<20)return false;
            double sum=0,sum2=0,change2=0,previous=0;
            for(int k=0;k<count;k++){
                double speed=0;
                for(int i=0;i<50;i++)speed-=mean[50*k+i];
                speed/=50;
                sum+=speed;sum2+=speed*speed;
                double accel=(speed-previous)/.05;
                if(k>0)change2+=accel*accel;
                previous=speed;
            }
            clock.SpeedMean=sum/count;
            clock.SpeedStd=Math.Sqrt(Math.Max(0,sum2/count-clock.SpeedMean*clock.SpeedMean));
            clock.SpeedAccel=Math.Sqrt(change2/(count-1));
            return clock.SpeedMean>.3 && clock.SpeedStd<=.05*clock.SpeedMean && clock.SpeedAccel<=1;
        }

        static Timing EstimateTime(double[] gyro,double[] rawSide,double[] forward,double[] left,double[] right,
            double[] motorL,double[] motorR,double[] axle)
        {
            var result=new Timing();
            int n=gyro.Length;
            if(n<1100)return result;
            var alpha=Derivative(gyro);
            var side=new double[n];var mean=new double[n];var diff=new double[n];
            var drive=new double[n];var turn=new double[n];
            for(int i=0;i<n;i++){
                side[i]=At(axle,i-2.5)-Arm*alpha[i];
                mean[i]=-.5*(left[i]+right[i]); diff[i]=-.5*(left[i]-right[i]);
                if(motorL!=null){
                    drive[i]=.0005*(motorL[i]+motorR[i]);
                    turn[i]=.0005*(motorL[i]-motorR[i]);
                }
            }
            Match rel=Find(side,rawSide,null,1.4);
            Match g=new Match(),a=new Match();
            if(motorL!=null){
                g=Find(alpha,Derivative(diff),turn,2.5);
                a=Find(forward,Derivative(mean),drive,1.1);
            }
            result.GyroScore=g.Score; result.AccelScore=a.Score; result.RelativeScore=rel.Score;
            result.GyroMeasured=g.Good; result.AccelMeasured=a.Good;
            result.DirectGyro=g.Delay;
            bool steady=SteadySpeed(mean,result);
            if(!g.Good && !a.Good)return result;
            result.RelativeMeasured=rel.Good;
            // Joint weighted least squares in two offsets. Weak signals revert to nominal.
            double wg=g.Good ? g.Score*g.Score : 0;
            double wa=a.Good ? a.Score*a.Score : 0;
            double wr=rel.Good ? rel.Score*rel.Score : 0;
            double gg=wg+.04+wr,aa=wa+.04+wr;
            double bg=wg*g.Delay+.04*2.5+wr*rel.Delay;
            double ba=wa*a.Delay+.04*1.1-wr*rel.Delay;
            double det=gg*aa-wr*wr;
            result.Gyro=Clip((bg*aa+ba*wr)/det,0,8);
            result.Accel=Clip((ba*gg+bg*wr)/det,0,8);
            // A timing error in heading rotates every forward displacement.
            // Require agreement across the timing measurements before allowing
            // projection to move away from the nominal group delay. This is
            // a confidence heuristic, not a calibrated posterior probability.
            // A weak forward acceleration is expected at constant speed. It
            // must not veto a repeatable yaw delay measured in both bands.
            // Use that delay for XY only. Strong yaw signals also inform the tyre fit.
            if(steady && !a.Good && g.Good && rel.Good && g.Score>=.80 && rel.Score>=.65){
                var check=Find(alpha,Derivative(diff),turn,2.5,ProjectionSections);
                result.CrossBandDelay=check.Delay;
                result.ExtraScore=check.Score;
                if(check.Good && check.Score>=.75 && Math.Abs(check.Delay-g.Delay)<=.5){
                    result.SteadyTurn=true;
                    double weakest=Math.Min(wg,Math.Min(wr,check.Score*check.Score));
                    const double low=2.0/3, high=.90;
                    result.TurnConfidence=Clip((weakest-low)/(high-low),0,1);
                    result.ProjectionWeight=1;
                    result.Projection=.5*(g.Delay+check.Delay);
                }
            }
            if(g.Good && a.Good && rel.Good){
                double quality=(wg+wa+wr)/3;
                const double low=2.0/3, high=.90;
                if(quality>low){
                    var extra=Find(alpha,Derivative(diff),turn,2.5,ProjectionSections);
                    result.CrossBandDelay=extra.Delay;
                    result.ExtraScore=extra.Score;
                    if(extra.Good && extra.Score>.80 && Math.Abs(extra.Delay-result.Gyro)<=.5){
                        result.ProjectionWeight=Clip((quality-low)/(high-low),0,1);
                        result.Projection=2.5+result.ProjectionWeight*(extra.Delay-2.5);
                    }
                }
            }
            return result;
        }
    }
}
