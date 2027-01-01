#include <cmath>
#include <algorithm>
using namespace std;
struct X{double a,p,u,i,j,f; X add(X d,double h){return {a+h*d.a,p+h*d.p,u+h*d.u,i+h*d.i,j+h*d.j,f+h*d.f};}};
extern "C" void run(double *g,double ref,double cap,double tau,double *n,double *out){
 X x={}; const double hover=2.344*9.81/4,r=.25/sqrt(2),dt=.001;
 for(int t=0;t<=8000;t++){
 auto rhs=[&](X v,bool log){
 double y=v.a+n[t/10*2],p=v.p+n[t/10*2+1],err=ref-y,df=(y-v.f)/g[4];
 double raw=g[0]*err+v.i-g[2]*df,des=clamp(raw,-.5,.5),e=des-p,tor=g[5]*e+v.j;
 double c=tor/(4*r),a=clamp(hover+c,0.,cap),b=clamp(hover-c,0.,cap),sat=2*r*(a-b);
 if(log){out[t*4]=v.a;out[t*4+1]=v.p;out[t*4+2]=c;out[t*4+3]=2*((abs(a-hover-c)>1e-8)+(abs(b-hover+c)>1e-8));}
 return X{v.p,(v.u+(t>=2000?tau:0)-.015*v.p)/.02,20*(sat-v.u),g[1]*err+g[3]*(des-raw),g[6]*e+g[7]*(sat-tor),df};};
 X a=rhs(x,true),b=rhs(x.add(a,dt/2),false),c=rhs(x.add(b,dt/2),false),d=rhs(x.add(c,dt),false);
 x=x.add(a,dt/6).add(b,dt/3).add(c,dt/3).add(d,dt/6);
 }}
