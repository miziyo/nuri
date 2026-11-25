# 시제품 016: 작은 모델(TwoMasses)에서 준비 비용과 풀이 비용을 나눠 잰다.
include(joinpath(@__DIR__, "typed_rhs.jl"))
include(joinpath(@__DIR__, "models.jl"))
model = prototype_models()["two_masses"]
system = model.build()
solve() = simulate(system, model.method; t_end=model.t_end, n_steps=model.n_steps)
solve()
NS.prepare_simulation(system)
best(f) = minimum([@elapsed(f()) for n in 1:2000])
prepare_s = best(() -> NS.prepare_simulation(system))
total_s = best(solve)
rhs, x = NS.prepare_simulation(system)
dx = similar(x)
rhs_s = minimum([@elapsed(for c in 1:1000; rhs(dx, x, 0.0); end) for n in 1:50]) / 1000
println(VARIANT, " prepare ", round(prepare_s * 1e6; digits=2), " us, simulate ", round(total_s * 1e6; digits=2),
    " us, rest ", round((total_s - prepare_s) * 1e6; digits=2), " us, rhs ", round(rhs_s * 1e9; digits=1), " ns")
