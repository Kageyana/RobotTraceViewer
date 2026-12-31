using System;
using System.Globalization;

namespace RobotTraceViewer
{
    internal static partial class SensorTrajectory
    {
        const double G=9.80665,Arm=.03168;

        internal sealed class Result
        {
            public Timing Clock;
            public double[] X,Y,Heading,Forward,Right,Wheel,Front,Rear;
        }

        public static bool Available(LogData log)
        {
            string s;
            double value;
            if(!WheelTrajectory.Available(log) || log.Count<2 ||
                !log.Meta.TryGetValue("imuCalibrationValid",out s) ||
                !double.TryParse(s,NumberStyles.Float,CultureInfo.InvariantCulture,out value) || value!=1)
                return false;
            foreach(string name in new[]{"gyroVal_Z","acceleVal_X","acceleVal_Y","acceleVal_Z"}){
                var x=log.Column(name);
                if(x==null)return false;
                double limit=name=="gyroVal_Z"?2100:25;
                bool varies=false;
                foreach(double v in x){
                    if(!Course.Finite(v) || Math.Abs(v)>limit)return false;
                    if(v!=x[0])varies=true;
                }
                if(!varies && name=="acceleVal_Y")return false;
            }
            return true;
        }
        static double[] Blur(double[] data)
        {
            // Symmetric low pass used only to measure load-dependent variation.
            var x=(double[])data.Clone();
            for(int pass=0;pass<2;pass++){
                for(int i=1;i<x.Length;i++)x[i]=x[i-1]+.095162582*(x[i]-x[i-1]);
                Array.Reverse(x);
            }
            return x;
        }
        static double LoadWeight(double[] ax,double[] z,out double trust)
        {
            var xs=Blur(ax);var zs=Blur(z);
            double aa=0,bb=0,ab=0;
            for(int i=0;i<ax.Length;i++){
                double a=ax[i]-xs[i], b=xs[i]*(z[i]-zs[i]);
                aa+=a*a;bb+=b*b;ab+=a*b;
            }
            double corr=ab/Math.Max(Math.Sqrt(aa*bb),1e-9);
            double slope=ab/Math.Max(bb,1e-9);
            double strength=Clip((corr-.30)/.40,0,1);
            trust=.25+.75*strength*Clip(slope/.70,0,1);
            return strength*Clip(slope,0,1);
        }

        // Two centered 71 ms averages. The fit below omits both end margins.
        static double[] TurnAverage(double[] x)
        {
            for(int pass=0;pass<2;pass++){
                var y=new double[x.Length];
                double sum=0;
                for(int i=0;i<x.Length;i++){
                    sum+=x[i];
                    if(i>=71)sum-=x[i-71];
                    if(i>=70)y[i-35]=sum/71;
                }
                x=y;
            }
            return x;
        }

        // Check the bandwidth of the velocity fit separately from that used
        // to identify delay. Require appreciable turn excitation and small
        // centered residuals in BOTH halves, not just one high-energy bend.
        static bool TurnAgreement(double[] model,double[] error,int start,int end,int step)
        {
            double sm=0,se=0,mm=0,ee=0,n=0;
            for(int j=start;j<end;j+=step){
                double m=model[j],e=error[j];
                sm+=m;se+=e;mm+=m*m;ee+=e*e;n++;
            }
            if(n<10)return false;
            mm-=sm*sm/n;ee-=se*se/n;
            return mm>=n && ee<=.04*mm;
        }

        // Body accelerations are du/dt - w*v and dv/dt + w*u.
        // Fit a right velocity increment dv = c1*b1 + c3*b3, where the two
        // odd functions of u*w reverse with the turn and vanish on straights.
        // The resulting acceleration increments are -w*dv and d(dv)/dt.
        static double[] RefineRight(Timing clock,double[] mid,double[][] states,
            double[] w,double[] forward,double[] side)
        {
            if(!clock.SteadyTurn)return null;
            const int margin=90,step=35;
            int n=w.Length,count=mid.Length;
            if(n<2*margin+20*step)return null;
            var longitudinal=new double[count];var lateral=new double[count];
            for(int i=0;i<count;i++){
                longitudinal[i]=.5*(states[i][0]+states[i+1][0]);
                lateral[i]=.5*(states[i][1]+states[i+1][1]);
            }
            var u=Grid(mid,longitudinal,n);var v=Grid(mid,lateral,n);
            var du=Derivative(u);var dv=Derivative(v);
            var b1=new double[n];var b3=new double[n];
            var f1=new double[n];var f3=new double[n];
            var predicted=new double[n];
            var ex=new double[n];var ey=new double[n];
            for(int i=0;i<n;i++){
                double t=i+clock.Gyro,omega=At(w,t);
                double z=omega*u[i];
                b1[i]=.01*z;
                b3[i]=b1[i]*(z/10)*(z/10);
                f1[i]=-omega*b1[i];f3[i]=-omega*b3[i];
                ex[i]=At(forward,i+clock.Accel)-du[i]+omega*v[i];
                predicted[i]=dv[i]+z;
                ey[i]=At(side,i+clock.Accel)+Arm*500*(At(w,t+1)-At(w,t-1))-dv[i]-z;
            }
            // Center the two axes separately to discard constant accelerometer
            // biases. Regularize in normalized units, independent of run length.
            double aa=0,ab=0,bb=0,ay=0,by=0,energy=0;
            bool consistent=false;
            const double maxFallback=.75;
            for(int axis=0;axis<2;axis++){
                var a=TurnAverage(axis==0?f1:Derivative(b1));
                var b=TurnAverage(axis==0?f3:Derivative(b3));
                var y=TurnAverage(axis==0?ex:ey);
                if(axis==1 && clock.TurnConfidence<maxFallback){
                    var model=TurnAverage(predicted);
                    int split=n/2;
                    consistent=TurnAgreement(model,y,margin,split,step) &&
                        TurnAgreement(model,y,split,n-margin,step);
                }
                double sa=0,sb=0,sy=0,samples=0;
                for(int j=margin;j<n-margin;j+=step){
                    sa+=a[j];sb+=b[j];sy+=y[j];samples++;
                }
                for(int j=margin;j<n-margin;j+=step){
                    double x1=a[j]-sa/samples,x3=b[j]-sb/samples,e=y[j]-sy/samples;
                    aa+=x1*x1;ab+=x1*x3;bb+=x3*x3;ay+=x1*e;by+=x3*e;
                    energy+=e*e;
                }
                if(axis==0){aa+=.01*samples;bb+=.01*samples;}
            }
            double det=aa*bb-ab*ab;
            if(!(det>0))return null;
            double c1=(bb*ay-ab*by)/det,c3=(aa*by-ab*ay)/det;
            if(!Course.Finite(c1) || !Course.Finite(c3))return null;
            // c'X'y equals reduction in the penalized sum of squares.
            // Shrink small improvements and cap this secondary weight.
            double weight=clock.TurnConfidence;
            if(consistent && energy>1e-12){
                double gain=Clip((c1*ay+c3*by)/energy,0,1);
                weight=Math.Max(weight,Math.Min(maxFallback,gain/(gain+.01)));
            }
            if(!(weight>0))return null;
            clock.RightWeight=weight;
            var delta=new double[count];
            for(int i=0;i<count;i++){
                double d=c1*At(b1,mid[i])+c3*At(b3,mid[i]);
                delta[i]=weight*Clip(d,-.05,.05);
            }
            return delta;
        }


        // Input vectors are resampled at 1 ms only within the recorded range.
        // Angular rate and integrated heading have different effective timestamps:
        // the firmware integrates with a right-end rectangle (half-tick lead).
        public static Result Estimate(LogData log, bool estimateTiming=true)
        {
            var scale=WheelTrajectory.WheelScale.ForLog(log);
            if(scale==null)throw new ArithmeticException();
            var time=Course.Unwrap(log.Column("cntlog"));
            int count=time.Length;
            if(time[count-1]>300000)throw new ArithmeticException();
            int n=checked((int)time[count-1]+1);
            var l=log.Column("encTotalL");var r=log.Column("encTotalR");
            var speedL=new double[count];var speedR=new double[count];
            var rate=new double[count];var heading=new double[count+1];
            var mid=new double[count];var ticks=new double[count+1];var commandTime=new double[count];
            var gyro=log.Column("gyroVal_Z");var angle=log.Column("imuAngle_Z");
            var data=new Input[count];
            int sparse=0;
            for(int i=0;i<count;i++){
                int dt=(int)(time[i]-ticks[i]);
                if(dt<1 || dt>25 || time[i]!=ticks[i]+dt)throw new ArithmeticException();
                if(dt>6)sparse++;
                ticks[i+1]=time[i];
                mid[i]=time[i]-.5*dt;commandTime[i]=time[i]+.5;
                speedL[i]=scale.Rolling*(l[i]-(i==0?0:l[i-1]))/scale.PulsesPerMm/dt;
                speedR[i]=scale.Rolling*(r[i]-(i==0?0:r[i-1]))/scale.PulsesPerMm/dt;
                rate[i]=gyro[i]*Math.PI/180;
                heading[i+1]=angle[i]*Math.PI/180;
                data[i]=new Input{Dt=dt,Left=speedL[i],Right=speedR[i],Normal=1,Rate=(heading[i+1]-heading[i])*1000/dt};
            }
            var w=Grid(time,rate,n);var yaw=Grid(ticks,heading,n);
            var ax=new double[count];var ay=new double[count];var axle=new double[count];
            var fx=log.Column("acceleVal_Y");var fy=log.Column("acceleVal_X");
            var z=Grid(time,log.Column("acceleVal_Z"),n);
            double alpha=0;
            var x=Initial(data[0]);
            for(int i=0;i<count;i++){
                int end=(int)time[i];
                for(int j=end-data[i].Dt+1;j<=end;j++)alpha=.8*alpha+.2*1000*(w[j]-w[j-1]);
                // Undo the two firmware lever-arm terms before aligning streams.
                ax[i]=G*fx[i]+Arm*rate[i]*rate[i];
                ay[i]=G*fy[i]+Arm*alpha;
                double ignored;
                Step(x,data[i],Base,out ignored,out axle[i]);
            }
            var raw=Grid(time,ax,n);var side=Grid(time,ay,n);
            var forward=new double[n];
            for(int i=0;i<n;i++){
                double q=At(w,i+1.4);
                forward[i]=raw[i]-Arm*q*q;
            }
            bool voltage=log.Has("motorVoltageCmdL_mV") && log.Has("motorVoltageCmdR_mV");
            var timing=!estimateTiming || sparse>.05*count?new Timing():EstimateTime(w,side,forward,Grid(mid,speedL,n),Grid(mid,speedR,n),
                voltage?Grid(commandTime,log.Column("motorVoltageCmdL_mV"),n):null,
                voltage?Grid(commandTime,log.Column("motorVoltageCmdR_mV"),n):null,Grid(mid,axle,n));
            double g=timing.Gyro,a=timing.Accel;
            for(int j=0;j<n;j++){
                double q=At(w,j+g-a);
                forward[j]=raw[j]-Arm*q*q;
            }
            double trust;
            double influence=LoadWeight(forward,z,out trust);
            double offset=Math.Max(0,g-.5);
            double origin=At(yaw,offset),last=0;
            for(int i=0;i<count;i++){
                int start=(int)ticks[i],end=(int)ticks[i+1];
                double sx=0,sy=0,sz=0;
                for(int t=start;t<=end;t++){
                    double f=t==start || t==end?.5:1;
                    sx+=f*At(forward,t+a);sy+=f*At(side,t+a);sz+=f*At(z,t+a);
                }
                double dt=data[i].Dt;
                data[i].Heading=At(yaw,end+offset)-origin;
                data[i].Rate=1000*(data[i].Heading-last)/dt;
                last=data[i].Heading;
                data[i].Forward=sx/dt;
                data[i].Side=(sy+Arm*1000*(At(w,end+g)-At(w,start+g)))/dt;
                data[i].Normal=1+influence*(Clip(sz/dt,.05,3)-1);
            }
            var p=Fit(data,trust,timing.TurnConfidence);
            var states=Smooth(data,p);
            var correction=RefineRight(timing,mid,states,w,forward,side);
            timing.RightRefined=correction!=null;
            var result=new Result{Clock=timing,X=new double[count],Y=new double[count],Heading=new double[count],
                Forward=new double[count],Right=new double[count],Wheel=new double[count],Front=new double[count],Rear=new double[count]};
            // Change only the projection onto the ground. Do not feed the
            // projection clock back into lever-arm compensation, the EKF or RTS.
            double projectionOffset=Math.Max(0,timing.Projection-.5);
            double zero=At(yaw,projectionOffset);
            last=0;
            double px=0,py=0;
            for(int i=0;i<count;i++){
                double u=.5*(states[i][0]+states[i+1][0]),v=.5*(states[i][1]+states[i+1][1]);
                if(correction!=null)v+=correction[i];
                double angleAtEnd=At(yaw,time[i]+projectionOffset)-zero;
                double theta=.5*(angleAtEnd+last),sin=Math.Sin(theta),cos=Math.Cos(theta);
                last=angleAtEnd;
                px+=(u*sin+v*cos)*data[i].Dt;py+=(u*cos-v*sin)*data[i].Dt;
                if(!Course.Finite(px) || !Course.Finite(py))throw new ArithmeticException();
                result.X[i]=px;result.Y[i]=py;result.Heading[i]=last;
                result.Forward[i]=u;result.Right[i]=v;result.Wheel[i]=.5*(speedL[i]+speedR[i]);
                double load=.1205*G*data[i].Normal;
                result.Front[i]=load*Share(states[i][2],p);result.Rear[i]=load-result.Front[i];
            }
            return result;
        }
    }
}

