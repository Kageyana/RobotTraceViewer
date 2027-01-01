using System;

namespace RobotTraceViewer
{
    internal static partial class SensorTrajectory
    {
        // SI units except time in ms and lengths in mm. State order:
        // forward / right velocity, load-transfer acceleration, two IMU biases,
        // log multipliers of the longitudinal and lateral tyre time constants.
        const int N=7;
        struct Input
        {
            public int Dt;
            public double Left,Right,Rate,Forward,Side,Normal,Heading;
        }
        // Robot-specific priors from non-video logs 14634-14640, independent of route.
        static readonly double[] Base={14.297,7.828,14.979,22.304,16.175,.5462,0,112};
        static readonly double[] Shape={13.1189,8.3426,12.685,24.3235,16.7074,.78587,-.0825,116.85};
        static double Share(double load,double[] p)
        {
            return Clip(.5+(p[6]-p[5]*load)/(2*p[4]),.03,.97);
        }
        static double[] Initial(Input d)
        {
            return new double[]{(d.Left+d.Right)*.5,0,0,0,0,0,0};
        }
        static void Step(double[] x,Input d,double[] p,out double af,out double ar)
        {
            double longitudinal=.001*p[0]*Math.Exp(Clip(x[5],-.6,.6));
            double lateral=.001*p[1]*Math.Exp(Clip(x[6],-.5,.5));
            double turn=.0005*p[7]*d.Rate, arm=.001*p[4]*d.Rate;
            af=ar=0;
            for(int k=0;k<d.Dt;k++){
                double u=x[0],v=x[1],fraction=Share(x[2],p);
                double ax=.5*p[2]*d.Normal*(Math.Tanh((d.Left-u-turn)/(p[2]*longitudinal))+
                    Math.Tanh((d.Right-u+turn)/(p[2]*longitudinal)));
                double gain=1/(lateral*Math.Max(Math.Abs(u),.3)*p[3]);
                double ay=-p[3]*(fraction*Math.Tanh((v+arm)*gain)+(1-fraction)*Math.Tanh((v-arm)*gain));
                x[0]+=.001*(ax+v*d.Rate);
                x[1]+=.001*(ay-u*d.Rate);
                x[2]+=.153518275*(ax-x[2]);
                af+=ax; ar+=ay;
            }
            x[5]*=Math.Exp(-d.Dt/450.0);
            x[6]*=Math.Exp(-d.Dt/450.0);
            af=af/d.Dt+x[3]; ar=ar/d.Dt+x[4];
        }
        // Cholesky solve for positive definite innovation / normal matrices.
        static double[] Factor(double[] a,int n)
        {
            var l=new double[n*n];
            for(int i=0;i<n;i++)for(int j=0;j<=i;j++){
                double v=.5*(a[i*n+j]+a[j*n+i]);
                for(int k=0;k<j;k++)v-=l[i*n+k]*l[j*n+k];
                if(i==j && !(v>0))throw new ArithmeticException();
                l[i*n+j]=i==j?Math.Sqrt(v):v/l[j*n+j];
            }
            return l;
        }
        internal static void SolvePositive(double[] matrix,double[] rhs)
        {
            Solve(Factor(matrix,rhs.Length),rhs);
        }
        static void Solve(double[] l,double[] b)
        {
            int n=b.Length;
            for(int i=0;i<n;i++){
                for(int j=0;j<i;j++)b[i]-=l[i*n+j]*b[j];
                b[i]/=l[i*n+i];
            }
            for(int i=n-1;i>=0;i--){
                for(int j=i+1;j<n;j++)b[i]-=l[j*n+i]*b[j];
                b[i]/=l[i*n+i];
            }
        }
        static double[] TimesTranspose(double[] a,double[] b)
        {
            var c=new double[N*N];
            for(int i=0;i<N;i++)for(int j=0;j<N;j++){
                double sum=0;
                for(int k=0;k<N;k++)sum+=a[N*i+k]*b[N*j+k];
                c[N*i+j]=sum;
            }
            return c;
        }
        static double[] Propagate(double[] f,double[] cov)
        {
            return TimesTranspose(TimesTranspose(f,cov),f);
        }
        static double[] Linearize(double[] x,Input d,double[] p,double[] next,double a,double b,double[] ha,double[] hb)
        {
            var f=new double[N*N];
            var tmp=new double[N];
            for(int j=0;j<N;j++){
                Array.Copy(x,tmp,N);
                double h=1e-6*Math.Max(1,Math.Abs(x[j]));
                tmp[j]+=h;
                double af,ar; Step(tmp,d,p,out af,out ar);
                for(int i=0;i<N;i++)f[N*i+j]=(tmp[i]-next[i])/h;
                ha[j]=(af-a)/h; hb[j]=(ar-b)/h;
            }
            return f;
        }
        // Scalar Joseph update with outlier downweighting.
        static void Update(double[] x,ref double[] cov,double[] h,double err,double noise)
        {
            var ph=new double[N];
            double projected=0;
            for(int i=0;i<N;i++){
                for(int j=0;j<N;j++)ph[i]+=cov[N*i+j]*h[j];
                projected+=h[i]*ph[i];
            }
            double var=noise*noise;
            var*=Math.Max(1,err*err/(9*(projected+var)));
            var u=new double[N*N];
            for(int i=0;i<N;i++){
                ph[i]/=projected+var;
                x[i]+=ph[i]*err;
                for(int j=0;j<N;j++)u[N*i+j]=(i==j?1:0)-ph[i]*h[j];
            }
            cov=Propagate(u,cov);
            for(int i=0;i<N;i++)for(int j=0;j<N;j++)cov[i*N+j]+=ph[i]*ph[j]*var;
        }
        struct Record { public double[] Post,Pred,Cross,Lower; }
        static double[][] Smooth(Input[] data,double[] p)
        {
            int n=data.Length;
            var saved=new Record[n];
            var x=Initial(data[0]);var cov=new double[N*N];
            double[] start={.06,.04,3,.35,.60,.040,.032};
            double[] noise={.0128,.0172,6,.035,.08,.068,.056};
            for(int j=0;j<N;j++)cov[j*N+j]=start[j]*start[j];
            var ha=new double[N];var hb=new double[N];
            for(int i=0;i<n;i++){
                var d=data[i];double a,b;
                var before=(double[])x.Clone();
                var next=(double[])x.Clone();
                Step(next,d,p,out a,out b);
                Linearize(x,d,p,next,a,b,ha,hb);
                Update(x,ref cov,ha,d.Forward-a,2.4);
                for(int j=0;j<N;j++) b+=hb[j]*(x[j]-before[j]);
                Update(x,ref cov,hb,d.Side-b,7.5);
                next=(double[])x.Clone();
                Step(next,d,p,out a,out b);
                var f=Linearize(x,d,p,next,a,b,ha,hb);
                var pp=Propagate(f,cov);
                for(int j=0;j<N;j++) pp[j*N+j]+=.001*d.Dt*noise[j]*noise[j];
                saved[i]=new Record{Post=x,Pred=next,Cross=TimesTranspose(cov,f),Lower=Factor(pp,N)};
                x=(double[])next.Clone();cov=pp;
            }
            // RTS backward pass for state means. Solve Ppred * v = xs - xpred once.
            var smooth=new double[n+1][];smooth[n]=x;
            var delta=new double[N];
            for(int i=n-1;i>=0;i--){
                var r=saved[i];
                for(int j=0;j<N;j++)delta[j]=smooth[i+1][j]-r.Pred[j];
                Solve(r.Lower,delta);
                smooth[i]=r.Post;
                for(int j=0;j<N;j++)for(int k=0;k<N;k++)smooth[i][j]+=r.Cross[N*j+k]*delta[k];
            }
            return smooth;
        }
    }
}
