include("three_zone_integrate.jl")
H5(u)=u+5e5*vol(un(u,5e5),5e5); base=(;)
lin(f,h)=t->(k=floor(t/h+1e-9);a=f(k*h);b=f((k+1)*h);a+(b-a)*(t/h-k))
fl(t)=.02+.008sin(t/7)+.005sin(t/2.3+1)
fx=(c=(1e9,1e-12,1e-12);(c,c,c))
g2=G(L=3.,S=2e-4,D=.012,hx=800.,tw=.001,kw=50.,cw=460.,rw=7800.,sx=2.,ex=.7,si=.6,ei=.8,dz=2.,La=.7,eps=5e-5,Nl=4.,sf=60.,Rl=2300.,Rt=5000.)
p0=101325.
cs=Dict(
"Z1"=>(Case(G(tw=.001),t->.02,H5(3e5),p0,2.7e6,t->700.,p0,293.15),1:6:601),
"Z2"=>(Case(G(L=10.,tw=.0005,dz=1.),t->.01,H5(2.75e6),p0,3e5,t->300+20*clamp(t-20,0,10),p0,450.),1:6:601),
"probe_K1"=>(Case(G(col=fx),t->.02,H5(3e5),p0,2.7e6,t->500.,p0,293.15),1:6:601),
"probe_K4"=>(Case(G(col=fx),lin(fl,.1),H5(3e5),p0,2.7e6,t->500.,p0,293.15),1:6:601),
"probe_E1"=>(Case(G(),t->.02,H5(3e5),p0,2.7e6,t->700.,p0,293.15),1:6:601),
"probe_E2"=>(Case(G(),lin(fl,.1),H5(3e5),p0,2.7e6,lin(t->700+60sin(t/11),.1),p0,293.15),1:6:601),
"probe_C1"=>(Case(G(),t->.02,H5(2.75e6),p0,3e5,t->300.,p0,450.),1:4:401),
"probe_R1"=>(Case(G(),lin(t->.02cos(t/25),.1),H5(3e5),p0,2.7e6,t->700.,p0,300.),1:10:1101),
"probe_N1"=>(Case(G(),t->0.,H5(3e5),p0,2.7e6,t->500.,p0,293.15),1:2:101),
"probe_W1"=>(Case(G(tw=.002),t->.02,H5(3e5),p0,2.7e6,t->700.,p0,293.15),1:6:601),
"probe_G1"=>(Case(g2,t->.02,H5(3.5e5),p0,2.7e6,t->600.,p0,293.15),1:6:601),
"probe_G2"=>(Case(g2,t->.02,H5(2.7e6),p0,3e5,t->310.,p0,450.),1:6:601))
for n in ARGS; try; compare(n,cs[n]...;h0=.1,tol=parse(Float64,get(ENV,"TOL","1e-6"))); catch e; println(n," FAIL ",sprint(showerror,e)[1:min(end,300)]); end; end