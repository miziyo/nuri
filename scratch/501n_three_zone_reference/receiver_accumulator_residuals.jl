include("receiver_accumulator_base.jl"); pl(x)=max(x,0.)
lam(z,s)=(x=clamp(z/s,0.,1.);3x^2-2x^3); const PO=("AV","BV","AL","BL")
b(g,t,n,p)=NN.two_phase_bilinear(g,F.pressures_Pa,t,n,p)
slV(u,p)=(n=max(un(u,p)[1],1.); (b(F.unorm_vapor,F.density_pressure_vapor,n,p),b(F.unorm_vapor,F.density_energy_vapor,n,p)))
slL(u,p)=(n=min(un(u,p)[1],0.); (b(F.unorm_liquid,F.density_pressure_liquid,n,p),b(F.unorm_liquid,F.density_energy_liquid,n,p)))
const cnt=Ref(0)
println("case   dp_eq[1/s]  mL[kg/s]  EL[W]  EV[W]  Q_H[W]  mvc[kg/s]  port[W] | p range, z range, max Phi")
for n in ("A1","H1","H2","M1","M2","M3","O1","P1","D1","D2","D3","D4","I1","I2","I3","I4")
  a0=rd(n);N=length(a0["t_s"]);a(q)=get(a0,q,zeros(N));p=par(n);h=a0["t_s"][2];P=a("p");ML=a("mass_liq");MV=a("mass_vap");uL=a("u_liq");uV=a("u_vap"); Ss=2*sqrt(pi*p.S)*p.V/p.S;aLV=1/(1/p.hl+1/p.hv);e=1e-4*p.V; r=zeros(N,7)
  n=="I3" && (r[:,:].=0)
  for k in 2:N; D(x)=(x[k]-x[k-1])/h; pk=P[k];hl,hv=hsat(pk);qs=usat(pk); vL=uL[k]>=qs[1] ? vs(0,pk) : vv(uL[k],pk); vV=uV[k]<=qs[2] ? vs(1,pk) : vv(uV[k],pk);hL=uL[k]+pk*vL;hV=uV[k]+pk*vV
    w=ML[k]*vL+MV[k]*vV;z=ML[k]*vL/w;l1=lam(z,p.sm);l2=lam(1-z,p.sm);TL=a("T_liq")[k];TV=a("T_vap")[k];TH=a("H.T")[k]
    it=l1*l2*p.S*aLV*(TV-TL);wl=(l1*p.S+(1-l2)*p.S+z*Ss)*p.hl*(TH-TL);wv=(l2*p.S+(1-l1)*p.S+(1-z)*Ss)*p.hv*(TH-TV)
    vap=ML[k]*pl(hL-hl)/((hv-hl)*p.tau);con=MV[k]*pl(hv-hV)/((hv-hl)*p.tau);mL=con-vap;fL=con*hl-vap*hv+wl+it;fV=-con*hl+vap*hv+wv-it;S=0.;E=wl+wv;small=false
    for (j,q) in enumerate(PO); m=a("mdot_"*q)[k];m==0&&continue;ph=a("Phi_"*q)[k];G2=NN.two_phase_reversal_flow(F,p.A[j],pk); (m<0&&abs(m)<5G2)&&(small=true;cnt[]+=1)
      htL=min(hL,hl)+(m/p.A[j]*vL)^2/2;htV=max(hV,hv)+(m/p.A[j]*vV)^2/2;wL=q[2]=='L' ? l1 : 1-l2;hI=wL*htL+(1-wL)*htV
      up=a(q*".u")[k];vi=vv(up,pk);hti=up+pk*vi+(m/p.A[j]*vi)^2/2;Ms=sqrt(m^2+G2^2); r[k,7]=max(r[k,7],abs(ph-((Ms+m)/2*hti-(Ms-m)/2*hI)))
      if m>0;x=clamp(un(up,pk)[1],0.,1.);mL+=(1-x)*m;fL+=(1-x)*(ph-m*x*(hv-hl));fV+=x*(ph+m*(1-x)*(hv-hl)) else;mL+=wL*m;fL+=wL*m*htL;fV+=ph-wL*m*htL end; S+=m;E+=ph end
    n=="I3" && continue
    r[k,2]=D(ML)-mL; r[k,6]=a("mdot_vap_cond")[k]-(vap-con);r[k,5]=a("Q_H")[k]-wl-wv
    if !small; r[k,3]=(ML[k]+e/vs(0,pk))*D(uL)+D(ML)*uL[k]-fL;r[k,4]=(MV[k]+e/vs(1,pk))*D(uV)+D(MV)*uV[k]-fV end
    M=ML[k]+MV[k];um=(ML[k]*uL[k]+MV[k]*uV[k])/M;s1=slL(uL[k],pk);s2=slV(uV[k],pk);g=w/p.V
    r[k,1]=(ML[k]*vL*s1[1]+MV[k]*vV*s2[1])/M*D(P)+(ML[k]*vL*s1[2]+MV[k]*vV*s2[2])/M*(E-um*S)/M-S/M*g-10*(g-1)
  end
  print(cnt[]," excluded; ");cnt[]=0
  @printf("%s %.1e %.1e %.1e %.1e %.1e %.1e %.1e | p %.4g..%.4g z %.4f..%.4f Phi %.1e  T0 %.6g %.6g\n",n,[mx(r[:,j]) for j in 1:7]...,extrema(P)...,extrema(a("V_frac_liq"))...,mx(vcat([a("Phi_"*q) for q in PO]...)),a("T_liq")[1],a("T_vap")[1])
end