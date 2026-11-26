# 시제품 016: 첫 evaluate_outputs! 호출이 무엇을 컴파일하는지 본다.
using NuriSystem
using NuriODE: DormandPrince
include(joinpath(@__DIR__, "..", "..", "benchmarks", "c21_problems.jl"))
system = c21_system_case(ARGS[1]).system
@time "prepare" (pair = NuriSystem.prepare_simulation(system))
rhs, x = pair
dx = similar(x)
@time "first rhs" rhs(dx, x, 0.0)
@time "outputs rhs_groups" NuriSystem.evaluate_outputs!(rhs, rhs.rhs_groups, x, 0.0)
@time "outputs all groups" NuriSystem.evaluate_outputs!(rhs, rhs.groups, x, 0.0)
@time "second prepare" NuriSystem.prepare_simulation(system)
