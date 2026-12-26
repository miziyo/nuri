# args: a/t values, element mm
using NuriCrash, Printf
m=PowerLawPlastic(density_kg_m3=7800, youngs_modulus_Pa=205e9, poisson_ratio=0.3, yield_stress_Pa=300e6, hardening_coefficient_Pa=200e6, hardening_exponent=0.5)
h=parse(Float64,ARGS[1])*1e-3
for s in ARGS[2:end]
 a=parse(Float64,s)
 p=box_tube_impact(width_m=0.06,height_m=0.06,length_m=0.15,thickness_m=0.0015,material=m,mass_kg=40.0,speed_m_s=10.0,element_size_m=h,end_time_s=0.018,imperfection_m=a*0.0015)
 r=solve_crash(OpenCourant(precision="single",threads=1),p)
 @printf("h=%.2f a/t=%.3f crush=%.1f mean=%.2f drift=%.1e t=%.0f\n",1e3h,a,1e3r.crush_m,1e-3r.mean_force_N,energy_drift(r.history),r.run_time_s); flush(stdout)
end
