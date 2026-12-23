include("three_zone_properties.jl"); using LinearAlgebra
slopes(u,p)=(q=NN.two_phase_normalized_energy(F,u,p)[1]; NN.two_phase_density_slopes(F,q,p))
Base.@kwdef struct G; L=5.;S=pi/4*4e-4;D=.02;hx=2000.;tw=0.;kw=390.;cw=390.;rw=9000.;sx=0.;ex=.5;si=0.;ei=.5;dz=0.;g=9.81;La=.1;eps=15e-6;Nl=3.66;sf=64.;Rl=2000.;Rt=4000.;col=nothing; end
sws(c)=4c.S/c.D*c.L
aE(c)=1/((c.tw>0 ? c.D*log(1+c.tw/c.D)/c.kw : 0.)+1/(c.hx*(1+c.ex*c.sx)))
Cwall(c)=c.cw*c.rw*sws(c)*(c.tw+c.tw^2/c.D)
haal(Re,e)=(1/(-1.8log10(6.9/Re+(e/3.7)^1.11)))^2
function rhoM(xa,xb,vl,vg); a=vl+min(xa,xb)*(vg-vl); b=vl+max(xa,xb)*(vg-vl); b-a>1e-9*b ? log(b/a)/(b-a) : 2/(a+b); end
# 상태에서 영역 물성
function zone(c::G,ui,uo,p)
 x1,x2=un(ui,p),un(uo,p); lo,hh=minmax(x1,x2); us=usat(p); vl,vg=vol(0.,p),vol(1.,p); hl,hv=us[1]+p*vl,us[2]+p*vg; Ts=Tm(0.,p)
 v1,v2=vol(x1,p),vol(x2,p); h1,h2=ui+p*v1,uo+p*v2; ulo,uhi=minmax(ui,uo)
 xL=(min(lo,0.)+min(hh,0.))/2; xV=(max(lo,1.)+max(hh,1.))/2
 rL=(1/vol(min(lo,0.),p)+1/vol(min(hh,0.),p))/2; rV=(1/vol(max(lo,1.),p)+1/vol(max(hh,1.),p))/2
 xa,xb=clamp(lo,0,1),clamp(hh,0,1); rM=rhoM(xa,xb,vl,vg); al=(1/vl-rM)/(1/vl-1/vg)
 mL,mV=mut(xL,p),mut(xV,p); mM=(1-al)*mut(0.,p)+al*mut(1.,p)
 sL=(slopes(min(ulo,us[1]),p).+slopes(min(uhi,us[1]),p))./2; sV=(slopes(max(ulo,us[2]),p).+slopes(max(uhi,us[2]),p))./2
 sM=slopes(us[1],p).*(1-al).+slopes(us[2],p).*al
 (;x1,x2,xa,xb,xL,xV,us,vl,vg,hl,hv,Ts,v1,v2,h1,h2,T1=Tm(x1,p),T2=Tm(x2,p),rho=(rL,rM,rV),mu=(mL,mM,mV),slp=(sL,sM,sV),cL=cpm(xL,p),cV=cpm(xV,p))
end
function hfl(c::G,q,m,p)
 fin=1+c.ei*c.si
 function sp(x,mu,k); Re=m*c.D/(c.S*mu); Pr=Prr(x,p)
  if c.col===nothing; R=max(Re,1000.); f=haal(R,c.eps/c.D); Nu=max(f/8*(R-1000)*Pr/(1+12.7sqrt(f/8)*(Pr^(2/3)-1)),c.Nl); else; a=c.col[k]; Nu=max(a[1]*Re^a[2]*Pr^a[3],c.Nl); end
  Nu*kk(x,p)/c.D*fin; end
 a,b,e= c.col===nothing ? (.05,.8,.33) : c.col[2]; r=sqrt(q.vg/q.vl)-1
 I= q.xb-q.xa>1e-7 ? ((r*q.xb+1)^(1+b)-(r*q.xa+1)^(1+b))/((1+b)*r*(q.xb-q.xa)) : (r*(q.xa+q.xb)/2+1)^b
 hM=max(a*(m*c.D/(c.S*mut(0.,p)))^b*Prr(0.,p)^e*I,c.Nl)*kk(0.,p)/c.D*fin
 (sp(q.xL,q.mu[1],1),hM,sp(q.xV,q.mu[3],3))
end
function solz(q,U,m,sw)
 hi,ho=q.h1,q.h2; s=ho>=hi ? 1. : -1.; lo,hh=minmax(hi,ho); hl,hv=q.hl,q.hv
 dL=max(0.,min(hh,hl)-lo); dV=max(0.,hh-max(lo,hv)); dM=max(0.,min(hh,hv)-max(lo,hl))
 k=(dL>0)+(dM>0)+(dV>0); if k<=1; dL>0&&return (1.,0.,0.); dV>0&&return (0.,0.,1.); dM>0&&return (0.,1.,0.); return hi<hl ? (1.,0.,0.) : hi>hv ? (0.,0.,1.) : (0.,1.,0.); end
 a=sw/max(m,1e-9); NL=min(U[1]*a/q.cL,15.); NV=min(U[3]*a/q.cV,15.)
 # y=|T*-Ts|; upstream zone uses log(1+dh/(c y)); downstream zone 1-dh/(c y)
 upL= s>0; upV= s<0
 w1(N,cp,dh,y,upz)= dh<=0 ? 0. : upz ? log1p(dh/(cp*y))/N : (r=1-dh/(cp*y); r<=0 ? 1e12 : -log(r)/N)
 tot(y)=(w1(NL,q.cL,dL,y,upL),dM/(U[2]*a*y),w1(NV,q.cV,dV,y,upV))
 b0=max(upL ? 0. : dL/q.cL, upV ? 0. : dV/q.cV); x,y=-60.,20.
 for _ in 1:90; mm=(x+y)/2; sum(tot(b0+exp(mm)))>1 ? (x=mm) : (y=mm); end
 z=tot(b0+exp((x+y)/2)); ss=sum(z); z./ss
end
function vstar(H,G2,pX) # u+p v+G2 v^2/2=H ; G2=(m/S)^2
 a,b=1e4,3.99e6; f(u)=(v=vol(un(u,pX),pX);u+pX*v+G2*v^2/2-H)
 for _ in 1:70; u=(a+b)/2; f(u)<0 ? (a=u) : (b=u); end; u=(a+b)/2; vol(un(u,pX),pX),u
end
function loss(c::G,m,rI,mu); Re=abs(m)*c.D/(c.S*mu); x=clamp((Re-c.Rl)/(c.Rt-c.Rl),0,1); w=3x^2-2x^3
 lam=c.sf*mu*m*(c.L+c.La)/(4rI*c.D^2*c.S); tur=haal(max(Re,1.),c.eps/c.D)*m*abs(m)*(c.L+c.La)/(4rI*c.D*c.S^2); (1-w)*lam+w*tur; end
function havg(q,z)
 lo,hh=minmax(q.h1,q.h2)
 z[1]*(min(lo,q.hl)+min(hh,q.hl))/2+z[2]*(clamp(lo,q.hl,q.hv)+clamp(hh,q.hl,q.hv))/2+z[3]*(max(lo,q.hv)+max(hh,q.hv))/2
end
