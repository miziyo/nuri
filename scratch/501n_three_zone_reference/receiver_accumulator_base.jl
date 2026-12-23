using NuriNetwork, Printf, LinearAlgebra
const NN=NuriNetwork; const F=NN.DEFAULT_TWO_PHASE_FLUID
const D=joinpath(@__DIR__,"..","..","benchmarks","data","simscape_lib_fluid_systems_receiver_accumulator_2p_probe_")
function rdf(path); l=readlines(path); h=[String(split(x,'[')[1]) for x in split(l[1],',')]; m=reduce(vcat,[parse.(Float64,split(x,','))' for x in l[2:end]]); Dict(h[i]=>m[:,i] for i in eachindex(h)); end
rd(n)=rdf(D*n*".csv")
mx(v)=isempty(v) ? 0. : maximum(abs,v)
un(u,p)=NN.two_phase_normalized_energy(F,u,p)
vv(u,p)=NN.two_phase_specific_volume(F,un(u,p)[1],p)
TT(u,p)=NN.two_phase_temperature(F,un(u,p)[1],p)
usat(p)=NN.two_phase_saturation_energies(F,p)
vs(x,p)=NN.two_phase_specific_volume(F,Float64(x),p)
hsat(p)=(u=usat(p); (u[1]+p*vs(0,p),u[2]+p*vs(1,p)))
const base=(V=1.,S=.5,A=(.01,.01,.01,.01),hv=20.,hl=100.,tau=.1,sm=.05)
const oth=(V=.3,S=.2,A=(.002,.003,.004,.005),hv=50.,hl=300.,tau=.5,sm=.1)
par(n)= n=="P1" ? oth : n in("M1","M2","M3") ? merge(base,(hv=1e-9,hl=1e-9)) : n=="D3" ? merge(base,(hl=2000.,)) : base
d(y,h)=[NaN; diff(y)./h]