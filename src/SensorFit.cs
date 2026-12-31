using System;
using System.Collections.Generic;

namespace RobotTraceViewer
{
    internal static partial class SensorTrajectory
    {
        static readonly double[] Scale={4,1.6,4,3,2,.35,1,6};
        static readonly double[] Lower={6,4,10,13,10,0,-3,90};
        static readonly double[] Upper={34,16,32,35,22,1.6,3,125};

        // Match the mean acceleration over 25 and 50 ms windows, removing
        // the constant IMU bias. Keep physical parameters near the log priors.
        static double[] Residual(Input[] data,double[] p,double sideScale)
        {
            var times=new List<int>();var fx=new List<double>();var fy=new List<double>();
            double x=0,y=0;int t=0,boundary=60;
            var state=Initial(data[0]);
            foreach(var d in data){
                double ax,ay;
                Step(state,d,p,out ax,out ay);
                x+=(ax-d.Forward)*d.Dt; y+=(ay-d.Side)*d.Dt; t+=d.Dt;
                if(t>=boundary){times.Add(t);fx.Add(x);fy.Add(y);boundary+=25;}
            }
            var r=new List<double>();
            for(int gap=1;gap<=2;gap++)for(int i=gap;i<times.Count;i++){
                double dt=times[i]-times[i-gap], mult=gap==1?.65:1;
                r.Add(mult*((fx[i]-fx[i-gap])/dt-x/t));
                r.Add(mult*((fy[i]-fy[i-gap])/dt-y/t)/sideScale);
            }
            for(int i=0;i<p.Length;i++)r.Add((p[i]-Base[i])/Scale[i]*Math.Sqrt(times.Count/100.0));
            return r.ToArray();
        }
        static double Cost(double[] r)
        {
            double sum=0;
            foreach(double v in r)sum+=Math.Sqrt(1+v*v)-1;
            return sum;
        }
        static double[] Fit(Input[] data,double trust,double turnConfidence)
        {
            // With little longitudinal excitation, load/acceleration correlation
            // is a poor proxy for how well the lateral dynamics are observed.
            // At high yaw confidence give the two acceleration residuals equal
            // scale. Only strengthen the lateral parameter updates below.
            double sideScale=1.8-.8*turnConfidence;
            int length=0;
            foreach(var d in data)length+=d.Dt;
            var p=(double[])Base.Clone();
            double lambda=.03;
            // Damped Gauss-Newton with soft L1 loss, bounded physical parameters.
            if(length>=360)for(int iter=0;iter<8;iter++){
                var r=Residual(data,p,sideScale);
                double cost=Cost(r);
                int dim=p.Length;
                var jac=new double[dim][];
                for(int j=0;j<dim;j++){
                    var q=(double[])p.Clone();
                    q[j]+=1e-4*Scale[j];
                    jac[j]=Residual(data,q,sideScale);
                    for(int i=0;i<r.Length;i++)jac[j][i]=(jac[j][i]-r[i])*1e4;
                }
                var mat=new double[dim*dim];var rhs=new double[dim];
                for(int i=0;i<r.Length;i++){
                    double w=1/Math.Sqrt(1+r[i]*r[i]);
                    for(int j=0;j<dim;j++){
                        double v=w*jac[j][i];
                        rhs[j]-=v*r[i];
                        for(int k=0;k<dim;k++)mat[dim*j+k]+=v*jac[k][i];
                    }
                }
                bool improved=false;
                for(int attempt=0;attempt<5;attempt++){
                    var m=(double[])mat.Clone();
                    for(int j=0;j<dim;j++)m[j*dim+j]+=lambda*(1+m[j*dim+j]);
                    var step=(double[])rhs.Clone();
                    Solve(Factor(m,dim),step);
                    var candidate=new double[dim];
                    for(int j=0;j<dim;j++)candidate[j]=Clip(p[j]+Scale[j]*step[j],Lower[j],Upper[j]);
                    double next=Cost(Residual(data,candidate,sideScale));
                    if(next<cost){
                        p=candidate;lambda*=.35;improved=cost-next>1e-5*(1+cost);break;
                    }
                    lambda*=8;
                }
                if(!improved)break;
            }
            for(int j=0;j<p.Length;j++){
                double prior=.5*(Base[j]+Shape[j]);
                bool lateral=j==1 || j==3 || j==4 || j==5 || j==6;
                double confidence=lateral?Math.Max(trust,turnConfidence):trust;
                p[j]=prior+confidence*(p[j]-prior);
            }
            return p;
        }
    }
}
