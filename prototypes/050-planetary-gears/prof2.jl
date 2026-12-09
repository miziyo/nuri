include("nuri_proto.jl")
using Profile
name = get(ENV, "NAME", "RV1")
system, _ = nuri_system(name)
method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
simulate(system, method; t_end=4.0, n_steps=200)
Profile.clear()
@profile for _ in 1:20
    simulate(system, method; t_end=4.0, n_steps=200)
end
Profile.print(IOContext(stdout, :displaysize => (200, 220)); format=:tree, mincount=60, maxdepth=60)
