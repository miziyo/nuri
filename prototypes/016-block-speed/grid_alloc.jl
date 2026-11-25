# 시제품 016: 열 격자 100 절점 풀이 한 번의 할당과 GC 포함 평균 시간을 잰다.
using NuriSystem
using NuriODE: BDF
include(joinpath(@__DIR__, "..", "..", "benchmarks", "system_speed_models.jl"))
system = heat_grid_system(10)
method = BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-6)
solve() = simulate(system, method; t_end=0.1, n_steps=1)
solve(); solve()
bytes = @allocated solve()
count = 2000
mean_s = @elapsed(for i in 1:count; solve(); end) / count
minimum_s = minimum([@elapsed(solve()) for i in 1:count])
println("alloc ", bytes, " B, mean ", round(mean_s * 1e6; digits=1), " us, min ", round(minimum_s * 1e6; digits=1), " us")
