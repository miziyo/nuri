include("three_zone_model.jl")
# 독립 적분: 상태 [p,uin,uout,M,mf,U1,U2,U3,zLf,zVf,T1,T2,T3]
const EPS=parse(Float64,get(ENV,"EPSW","1e-6"))
struct Case; c::G; mA::Function; HA::Float64; pB::Float64; uB::Float64; TH::Function; p0::Float64; T0::Float64; end
function heatU(c,q,m,p,w) # 순간 유체 계수 -> (hf, 총괄 U)
 h=hfl(c,q,m,p); a=aE(c); h, map(x->1/(1/x+1/a),h); end
function mport(c,q,z,M,p,pX,sg) # pX-p = mom+loss+sg*hyd/2
 V=c.S*c.L; rI=M/V; mu=sum(z.*q.mu); H=havg(q,z); tgt=pX-p-sg*rI*c.g*c.dz/2
 function f(m); G2=(m/c.S)^2; v,_=vstar(H+G2/rI^2/2,G2,pX); abs(1/rI-v)*m*abs(m)/c.S^2+loss(c,m,rI,mu)-tgt; end
 s=sign(tgt); s==0&&return 0.
 a,bb=1e-12,10.; for _ in 1:60; m=sqrt(a*bb); s*f(s*m)<0 ? (a=m) : (bb=m); end
 # secant polish
 s*sqrt(a*bb)
end
function parts(k::Case,t,x)
 c=k.c; p,ui,uo,M,mf=x[1:5]; q=zone(c,ui,uo,p); sw=sws(c); V=c.S*c.L
 z=solz(q,(x[6],x[7],x[8]),mf,sw); mA=k.mA(t); mB=mport(c,q,z,M,p,k.pB,-1); mQ=max(mA,mB,0.)
 m=max(mQ,1e-12); h,U=heatU(c,q,m,p,0); up=q.h2>=q.h1; TH=k.TH(t); Tw= c.tw>0 ? (x[11],x[12],x[13]) : (TH,TH,TH); Uq= c.tw>0 ? h : U
 T1L= up ? q.T1 : (z[2]+z[3]>0 ? q.Ts : q.T1); T1V= up ? (z[1]+z[2]>0 ? q.Ts : q.T1) : q.T1
 QL=z[1]>0 ? m*q.cL*(Tw[1]-T1L)*(1-exp(-z[1]*sw*Uq[1]/(m*q.cL))) : 0.
 QV=z[3]>0 ? m*q.cV*(Tw[3]-T1V)*(1-exp(-z[3]*sw*Uq[3]/(m*q.cV))) : 0.
 QM=z[2]*sw*Uq[2]*(Tw[2]-q.Ts); hc=kk(1.,p)/c.D; cd= c.tw>0 ? sw*hc : sw/(1/hc+1/aE(c))
 Q=(QL+cd*z[1]*(Tw[1]-q.T2),QM+cd*z[2]*(Tw[2]-q.T2),QV+cd*z[3]*(Tw[3]-q.T2))
 QH= c.tw>0 ? sum(aE(c)*sw.*z.*(TH.-Tw)) : sum(Q)
 # 포트 에너지
 ht(m)=q.h2+(m*q.v2/c.S)^2/2
 rev=NN.two_phase_reversal_flow(F,c.S,p)
 PA= (mm=sqrt(mA^2+rev^2); (mm+mA)/2*k.HA-(mm-mA)/2*ht(mA)); vB=vol(un(k.uB,k.pB),k.pB); HB=k.uB+k.pB*vB+(mB*vB/c.S)^2/2
 M1=sqrt(mB^2+NN.two_phase_reversal_flow(F,c.S,k.pB)^2); M2=sqrt(mB^2+NN.two_phase_reversal_flow(F,.01,k.pB)^2); HR=k.uB+k.pB*vB+(mB*vB/.01)^2/2
 fn(u)=(v=vol(un(u,k.pB),k.pB);hh=u+k.pB*v;(M1+mB)/2*(hh+(mB*v/c.S)^2/2)-(M1-mB)/2*ht(mB)+(M2-mB)/2*(hh+(mB*v/.01)^2/2)-(M2+mB)/2*HR)
 a,b=1e4,3.99e6; for _ in 1:46; u=(a+b)/2; fn(u)<0 ? (a=u) : (b=u); end; uN=(a+b)/2; vN=vol(un(uN,k.pB),k.pB)
 PB=(M1+mB)/2*(uN+k.pB*vN+(mB*vN/c.S)^2/2)-(M1-mB)/2*ht(mB)
 (;uN,q,z,mA,mB,mQ,h,U,Q,QH,PA,PB,TH,Tw)
end
function rhs(k::Case,t,x)
 c=k.c; w=parts(k,t,x); q,z=w.q,w.z; p,ui,uo,M=x[1:4]; V=c.S*c.L; net=w.mA+w.mB
 du=(w.PA+w.PB+sum(w.Q)-net*uo-(w.mA-w.mB)/2*c.g*c.dz)/M
 s=q.slp[1].*z[1].+q.slp[2].*z[2].+q.slp[3].*z[3]
 dp=((net+M-V*sum(z.*q.rho))/V-s[2]*(du+(w.mA-w.mB)/2*c.g*c.dz/M))/s[1]
 # A 절점 내부 에너지 (유입): 압력 pA에서 HA
 dui=0.
 if w.mA>0; rI=M/V; mu=sum(z.*q.mu); G2=(w.mA/c.S)^2; H=havg(q,z)+G2/rI^2/2; pA=p+loss(c,w.mA,rI,mu)+rI*c.g*c.dz/2
  base=pA; for _ in 1:12; v,_=vstar(H,G2,pA); pA=base+abs(1/rI-v)*G2; end
  _,uA=vstar(k.HA,G2,pA); dui+=w.mA*(uA-ui); end
 w.mB>0 && (dui+=w.mB*(w.uN-ui))
 dui*=5/M
 dT=(0.,0.,0.)
 wL,wV=z[1]-x[9],z[3]-x[10]
 if c.tw>0; e=1e-6; T=w.Tw; qq=(aE(c)*sws(c).*z.*(w.TH.-T).-w.Q)./Cwall(c)
  T1,T2,T3=T
  d1=(qq[1]+max(wL,0)*(T2-T1)+EPS*(T2-T1))/(z[1]+EPS)
  d3=(qq[3]+max(wV,0)*(T2-T3)+EPS*(T2-T3))/(z[3]+EPS)
  d2=(qq[2]+(z[2]>0 ? max(-wL,0)*(T1-T2)+max(-wV,0)*(T3-T2) : 0.)+EPS*((z[1]>0 ? T1 : T3)-T2))/(z[2]+EPS)
  dT=(d1,d2,d3); end
 [dp,dui,du,net,w.mQ-x[5],w.U[1]-x[6],w.U[2]-x[7],w.U[3]-x[8],wL,wV,dT...]
end
function init(k::Case)
 c=k.c; u0=NN.two_phase_initial_energy(F,k.p0,:temperature,k.T0); q=zone(c,u0,u0,k.p0); z=solz(q,(1e3,1e3,1e3),.01,sws(c)); V=c.S*c.L; M=V*sum(z.*q.rho); mB=mport(c,q,z,M,k.p0,k.pB,-1); m=max(k.mA(0.),mB,0.); _,U=heatU(c,q,max(m,1e-12),k.p0,0)
 [k.p0,u0,u0,M,m,U...,z[1],z[3],min(k.T0,q.Ts),q.Ts,max(k.T0,q.Ts)]
end
const s6=sqrt(6.); const RA=[(88-7s6)/360 (296-169s6)/1800 (-2+3s6)/225;(296+169s6)/1800 (88+7s6)/360 (-2-3s6)/225;(16-s6)/36 (16+s6)/36 1/9]; const RC=[(4-s6)/10,(4+s6)/10,1.]
const SC=[1e3,1e3,1e3,1e-2,1e-3,1e2,1e2,1e2,1e-2,1e-2,1.,1.,1.]
step(k,t,x,h,J)=try; step0(k,t,x,h,J); catch e; e isa DomainError||e isa SingularException ? (x,false) : rethrow(); end
function step0(k,t,x,h,J)
 n=length(x); f(tt,y)=rhs(k,tt,y); K=zeros(n,3); A=Matrix(1.0I,3n,3n); for i in 1:3,j in 1:3; A[(i-1)n+1:i*n,(j-1)n+1:j*n].-=h*RA[i,j].*J; end; LU=lu(A); K.=f(t,x)
 for it in 1:12; R=zeros(3n); for i in 1:3; R[(i-1)n+1:i*n].=f(t+RC[i]*h,x.+h.*(K*RA[i,:])).-K[:,i]; end
  D=LU\R; K.+=reshape(D,n,3); maximum(abs.(h.*reshape(D,n,3)./SC))<1e-9&&return x.+h.*(K*RA[3,:]),true; end
 x,false
end
function jac(k,t,x); f0=rhs(k,t,x); n=length(x);J=zeros(n,n); for j in 1:n; e=SC[j]*1e-4; y=copy(x);y[j]+=e; y2=copy(x);y2[j]-=e; J[:,j].=(rhs(k,t,y).-rhs(k,t,y2))./2e; end; J; end
function integrate(k,ts;h0=.05,tol=1e-6,verbose=false)
 x=init(k); X=[x]; t=ts[1]; h=1e-3; ns=0
 for i in 2:length(ts)
  while t<ts[i]-1e-12
   hh=min(h,ts[i]-t); J=jac(k,t,x); a,o1=step(k,t,x,hh,J); b1,o2=step(k,t,x,hh/2,J); b2,o3= o2 ? step(k,t+hh/2,b1,hh/2,J) : (x,false)
   e= o1&&o2&&o3 ? maximum(abs.((a.-b2)./(SC))) : 1e9; ns+=1
   if e<tol||hh<1e-7; x=b2; t+=hh; h=max(h,hh); h=hh*min(3,.9*(tol/max(e,1e-14))^(1/5)); h=min(h,h0); else; h=hh*max(.1, e>1e8 ? .25 : .9*(tol/e)^(1/5)); end
  end; push!(X,x)
 end; verbose&&println("steps ",ns); X
end
function compare(n,k,rows;h0=.05,tol=1e-6)
 d=rdf(joinpath(@__DIR__,"..","..","benchmarks","data","simscape_lib_fluid_systems_three_zone_pipe_2p_"*n*".csv")); ts=d["t_s"][rows]; tm=@elapsed X=integrate(k,ts;h0=h0,tol=tol,verbose=true); P=[parts(k,ts[i],X[i]) for i in eachindex(ts)]
 rel(a,b)=(e=abs.(a.-b); (maximum(e)/maximum(abs.(b)),ts[argmax(e)]))
 for (nm,a) in (("p",[x[1] for x in X]),("u_in",[x[2] for x in X]),("u_out",[x[3] for x in X]),("mass",[x[4] for x in X]),("mdot_B",[q.mB for q in P]),("z_liq",[q.z[1] for q in P]),("z_mix",[q.z[2] for q in P]),("z_vap",[q.z[3] for q in P]),("Q_H",[q.QH for q in P]),("Q_fluid",[sum(q.Q) for q in P]),("Phi_B",[q.PB for q in P]))
  @printf("  %s %-8s rel %.2e at t %.3f\n",n,nm,rel(a,d[nm][rows])...); end; println("  time ",tm); flush(stdout); X
end