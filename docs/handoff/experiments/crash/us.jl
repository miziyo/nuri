# args: a/t, elemfactor, specimen numbers...
using NuriCrash, Printf
S=Dict(1=>(100,2.2,199.2,286.1,351.9,.210,60.6),2=>(100,2.8,205.8,310.8,363.3,.177,101.0),3=>(100,3.0,207.8,299.3,351.2,.178,106.2),4=>(100,4.2,199.9,366.8,450.8,.183,271.6),5=>(75,2.1,200.1,328.5,399.4,.187,59.0),6=>(75,3.2,209.7,427.6,477.2,.125,148.4))
a=parse(Float64,ARGS[1]); f=parse(Float64,ARGS[2])
for k in parse.(Int,ARGS[3:end])
 b,t,E,sy,su,eu,Pm=S[k]; w=(b-t)*1e-3; t*=1e-3
 st=su*(1+eu); ep=log(1+eu)-st/(1e3E); n=st*ep/(st-sy); B=(st-sy)/ep^n
 m=PowerLawPlastic(density_kg_m3=7800,youngs_modulus_Pa=E*1e9,poisson_ratio=0.3,yield_stress_Pa=sy*1e6,hardening_coefficient_Pa=B*1e6,hardening_exponent=n)
 h=w/ceil(w/(f*box_tube_fold_length(w,t)/12))
 M=2*1.4*Pm*1e3*0.27/50   # 멈추기 전에 0.6 L을 넘긴다
 p=box_tube_impact(width_m=w,height_m=w,length_m=0.45,thickness_m=t,material=m,mass_kg=M,speed_m_s=10.0,element_size_m=h,end_time_s=0.036,imperfection_m=a*t)
 r=solve_crash(OpenCourant(precision="single",threads=1),p); H=r.history
 q(x)=(i=findfirst(>=(x*0.45),H.mass_displacement_m); i===nothing ? NaN : 1e-3*(H.kinetic_energy_J[1]-H.kinetic_energy_J[i])/H.mass_displacement_m[i])
 F=diff(H.wall_impulse_N_s)./diff(H.time_s)
 @printf("US-%d a/t=%.2f h=%.2f n=%.2f test=%.1f P(.4,.5,.6,.7L)=%.1f %.1f %.1f %.1f ratio.6=%.2f crush=%.0f v_end=%.1f drift=%.1e t=%.0f\n",k,a,1e3h,n,Pm,q(.4),q(.5),q(.6),q(.7),q(.6)/Pm,1e3r.crush_m,H.mass_velocity_m_s[end],energy_drift(H),r.run_time_s); flush(stdout)
end
