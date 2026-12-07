using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath("C:/Users/USER/Desktop/julia/benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
NuriNetwork.CONE_FIX_B[] = get(ENV, "FIX_B", "1") == "1"
NuriNetwork.DOG_FIX_B[] = get(ENV, "FIX_B", "1") == "1"
method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
for name in SYNCHRONIZER_FIXTURE_MODELS
    s = simulate(build_synchronizer_system(name; linear_solver=:sparse), method; t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
    d = simulate(build_synchronizer_system(name; linear_solver=:dense), method; t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
    so = synchronizer_outputs(s, name); dout = synchronizer_outputs(d, name)
    @printf("%s sparse %d dense %d maxdiff %.2e\n", name, length(s.events), length(d.events), maximum(abs, so .- dout) / max(1.0, maximum(abs, dout)))
end
