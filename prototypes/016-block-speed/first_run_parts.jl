# 시제품 016: 첫 실행 시간을 부분으로 나눠 잰다 (새 프로세스에서 한 번).
using NuriSystem
using NuriODE: DormandPrince
include(joinpath(@__DIR__, "..", "..", "benchmarks", "c21_problems.jl"))
case = c21_system_case(ARGS[1])
system = case.system
prepare_s = @elapsed (pair = NuriSystem.prepare_simulation(system))
rhs, x = pair
dx = similar(x)
rhs_s = @elapsed rhs(dx, x, 0.0)
outputs_s = @elapsed NuriSystem.evaluate_outputs!(rhs, rhs.groups, x, 0.0)
method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
simulate_s = @elapsed simulate(system, method; t_end=case.t_end, n_steps=case.n_steps)
println("prepare ", round(prepare_s; digits=3), " s, first rhs ", round(rhs_s; digits=3), " s, outputs ",
    round(outputs_s; digits=3), " s, simulate after that ", round(simulate_s; digits=3), " s")
