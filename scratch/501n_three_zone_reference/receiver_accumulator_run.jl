include("receiver_accumulator_base.jl"); pl(x)=max(x,0.)
lam(z,s)=(x=clamp(z/s,0.,1.);3x^2-2x^3)
b(g,t,n,p)=NN.two_phase_bilinear(g,F.pressures_Pa,t,n,p)
slV(u,p)=(n=max(un(u,p)[1],1.); (b(F.unorm_vapor,F.density_pressure_vapor,n,p),b(F.unorm_vapor,F.density_energy_vapor,n,p)))
slL(u,p)=(n=min(un(u,p)[1],0.); (b(F.unorm_liquid,F.density_pressure_liquid,n,p),b(F.unorm_liquid,F.density_energy_liquid,n,p)))
# y = [ML,MV,uL,uV,p]; fl(t) -> ((m,ht_in,'L'/'V',A),...) , TH
function rhs(y,p,fl,TH)
  ML,MV,uL,uV,P=y; qs=usat(P); vsl=vs(0,P);vsv=vs(1,P);hl=qs[1]+P*vsl;hv=qs[2]+P*vsv
  vL=uL>=qs[1] ? vsl : vv(uL,P); vV=uV<=qs[2] ? vsv : vv(uV,P); hL=uL+P*vL;hV=uV+P*vV; w=ML*vL+MV*vV; z=ML*vL/w
  l1=lam(z,p.sm);l2=lam(1-z,p.sm); Ss=2*sqrt(pi*p.S)*p.V/p.S;aLV=1/(1/p.hl+1/p.hv); TL=TT(uL,P);TV=TT(uV,P)
  it=l1*l2*p.S*aLV*(TV-TL); QL=(l1*p.S+(1-l2)*p.S+z*Ss)*p.hl*(TH-TL)+it; QV=(l2*p.S+(1-l1)*p.S+(1-z)*Ss)*p.hv*(TH-TV)-it
  vap=ML*pl(hL-hl)/((hv-hl)*p.tau);con=MV*pl(hv-hV)/((hv-hl)*p.tau); mL=con-vap;mV=vap-con;fL=con*hl-vap*hv+QL;fV=-con*hl+vap*hv+QV; S=0.;E=QL+QV
  for (m,ht,kind,A) in fl
    if m>=0; x=clamp((ht-hl)/(hv-hl),0.,1.); ph=m*ht; mL+=(1-x)*m;mV+=x*m; fL+=(1-x)*(ph-m*x*(hv-hl)); fV+=x*(ph+m*(1-x)*(hv-hl))
    else; wL=kind=='L' ? l1 : 1-l2; a=m*wL*(min(hL,hl)+(m/A*vL)^2/2); c=m*(1-wL)*(max(hV,hv)+(m/A*vV)^2/2); mL+=m*wL;mV+=m*(1-wL);fL+=a;fV+=c;ph=a+c end
    S+=m;E+=ph end
  M=ML+MV;um=(ML*uL+MV*uV)/M; s1=slL(uL,P);s2=slV(uV,P); Kp=(ML*vL*s1[1]+MV*vV*s2[1])/M;Ku=(ML*vL*s1[2]+MV*vV*s2[2])/M; g=w/p.V; e=1e-4*p.V
  dP=(S/M*g+10*(g-1)-Ku*(E-um*S)/M)/Kp
  [mL,mV,(fL-mL*uL)/(ML+e/vsl),(fV-mV*uV)/(MV+e/vsv),dP],z
end
function cubv(t0,h,y,t)
  s=(t-t0)/h; i=clamp(floor(Int,s),1,length(y)-3)+1; x=s-(i-1); a=y[i-1];bb=y[i];c=y[i+1];d=y[i+2]
  return -x*(x-1)*(x-2)/6*a+(x+1)*(x-1)*(x-2)/2*bb-(x+1)*x*(x-2)/2*c+(x+1)*x*(x-1)/6*d
end
cub(t0,h,y)=t->cubv(t0,h,y,t)
const RA=(RA1=(V=.1,S=.05,A=(.01,.01,.01,.01),hv=20.,hl=100.,tau=.1,sm=.05),RA2=(V=.1,S=.05,A=(.01,.01,.01,.01),hv=50.,hl=300.,tau=.5,sm=.05))
for n in ("RA1","RA2")
  l=readlines(joinpath(@__DIR__,"receiver_accumulator_"*n*"_log.csv"));hd=split(l[1],',');m=reduce(vcat,[parse.(Float64,split(x,','))' for x in l[2:end]]);g(q)=m[:,findfirst(==(q),hd)]; p=getproperty(RA,Symbol(n)); T=g("t");h=T[2]
  TH=n=="RA1" ? 450. : 380.; q1=n=="RA1" ? "AL" : "AV"; q2=n=="RA1" ? "AV" : "BL"; ht=g("P"*q1)[1]/g("m"*q1)[1]; println(n," ht_in spread ",maximum(abs,g("P"*q1)./g("m"*q1).-ht))
  min_(t)=n=="RA1" ? .05+.03sin(2pi*.2t) : .02+.01sin(2pi*.2t); mo=cub(0.,h,g("m"*q2)); y=[g("ML")[1],g("MV")[1],g("uL")[1],g("uV")[1],g("p")[1]]
  f(t,y)=rhs(y,p,((min_(t),ht,q1[2],.01),(mo(t),0.,q2[2],.01)),TH)[1]
  sub=50; er=zeros(6); mxz=1.; for k in 2:length(T); dt=h/sub; for j in 1:sub; t=T[k-1]+(j-1)*dt; k1=f(t,y);k2=f(t+dt/2,y+dt/2*k1);k3=f(t+dt/2,y+dt/2*k2);k4=f(t+dt,y+dt*k3); y+=dt/6*(k1+2k2+2k3+k4); end
    er[1]=max(er[1],abs(y[5]/g("p")[k]-1));er[2]=max(er[2],abs(y[1]/g("ML")[k]-1));er[3]=max(er[3],abs(y[2]/g("MV")[k]-1));er[4]=max(er[4],abs(y[3]/g("uL")[k]-1));er[5]=max(er[5],abs(y[4]/g("uV")[k]-1)); er[6]=max(er[6],abs(rhs(y,p,(),TH)[2]-g("z")[k])) end
  @printf("%s rel err p %.2e ML %.2e MV %.2e uL %.2e uV %.2e z %.2e | mvc %.3g..%.3g z %.4f..%.4f\n",n,er...,extrema(g("mvc"))...,extrema(g("z"))...)
end