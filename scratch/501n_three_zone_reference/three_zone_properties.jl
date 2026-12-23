using Printf
function rdf(path); l=readlines(path); h=[String(split(x,'[')[1]) for x in split(l[1],',')]; m=reduce(vcat,[parse.(Float64,split(x,','))' for x in l[2:end]]); Dict(h[i]=>m[:,i] for i in eachindex(h)); end


using NuriNetwork
const NN=NuriNetwork; const F=NN.DEFAULT_TWO_PHASE_FLUID
un(u,p)=NN.two_phase_normalized_energy(F,u,p)[1]
vol(x,p)=NN.two_phase_specific_volume(F,x,p)
Tm(x,p)=NN.two_phase_temperature(F,x,p)
near(t,x,p)=NN.two_phase_bilinear_nearest(F.unorm,F.pressures_Pa,t,x,p)
nuk(x,p)=near(F.kinematic_viscosity_m2_s,x,p); kk(x,p)=near(F.conductivity_W_mK,x,p); Prr(x,p)=near(F.prandtl,x,p)
cpp(x,p)=Prr(x,p)*kk(x,p)*vol(x,p)/nuk(x,p)
usat(p)=NN.two_phase_saturation_energies(F,p)
hs(p)=(u=usat(p);(u[1]+p*vol(0.,p),u[2]+p*vol(1.,p)))
const S0=pi/4*4e-4; const D0=.02
SW(L)=4S0/D0*L
const CPT=F.prandtl.*F.conductivity_W_mK.*F.specific_volume_m3_kg./F.kinematic_viscosity_m2_s
cpt(x,p)=near(CPT,x,p)
const MUT=F.kinematic_viscosity_m2_s./F.specific_volume_m3_kg
mut(x,p)=near(MUT,x,p)
cpm(x,p)=kk(x,p)*Prr(x,p)/mut(x,p)