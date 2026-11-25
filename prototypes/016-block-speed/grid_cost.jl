# 시제품 016: 열 격자 100 절점에서 준비 비용과 나머지를 나눠 잰다 (같은 프로세스, 최솟값).
using NuriSystem
using NuriODE: BDF
include(joinpath(@__DIR__, "..", "..", "benchmarks", "system_speed_models.jl"))
system = heat_grid_system(10)
method = BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-6)
solve() = simulate(system, method; t_end=0.1, n_steps=1)
solve()
best(f, n) = minimum([@elapsed(f()) for i in 1:n])
prepare_s = best(() -> NuriSystem.prepare_simulation(system), 2000)
pattern_s = best(() -> begin
    rhs, x = NuriSystem.prepare_simulation(system)
    NuriSystem.system_jacobian_pattern(rhs.system, rhs.groups, rhs.ranges, rhs.input_sources)
end, 500) - prepare_s
total_s = best(solve, 500)
calls = Ref(0)
rhs, x = NuriSystem.prepare_simulation(system)
dx = similar(x)
rhs_s = minimum([@elapsed(for c in 1:1000; rhs(dx, x, 0.0); end) for n in 1:20]) / 1000
println("prepare ", round(prepare_s * 1e6; digits=2), " us, pattern ", round(pattern_s * 1e6; digits=2),
    " us, total ", round(total_s * 1e6; digits=2), " us, rhs ", round(rhs_s * 1e9; digits=1), " ns")
