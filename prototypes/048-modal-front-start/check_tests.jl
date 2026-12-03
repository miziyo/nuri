# 048 명세 단위 테스트 1~10의 기준값 확인 (시험 고침 적용 상태).
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "edge_nuri.jl"))
# front = 0.003 + 0.01 (edge_nuri.jl)
const mass = 0.5
const b_e = 100.0
solution(t, x0, v0, F) = x0 + (F / b_e) * t + (v0 - F / b_e) * (mass / b_e) * (1 - exp(-b_e * t / mass))
function front_run(clutch; t_end=0.005, linear_solver=:auto, kwargs...)
    system = front_system(clutch; linear_solver, kwargs...)
    return simulate(system, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15); t_end, n_steps=100)
end
xs(r) = r.outputs["net"][1, :]
r1 = front_run(ModalDogClutch(; initial_position_m=0.013); force_N=-50.0)
e1 = maximum(abs.(xs(r1) .- solution.(r1.t, front, -0.1, -50.0)))
@printf("1: err %.2e, gap at 5e-5 vs v0=0: %.2e\n", e1, solution(5e-5, front, 0.0, -50.0) - xs(r1)[2])
r2 = front_run(ModalDogClutch(; initial_position_m=0.013); force_N=50.0, t_end=0.05)
@printf("2: all == front %s, events %d\n", all(xs(r2) .== front), length(r2.events))
r3 = front_run(ModalDogClutch(; initial_position_m=0.013, force_tolerance_N=100.0); force_N=-50.0)
r3b = front_run(ModalDogClutch(; initial_position_m=0.013, force_tolerance_N=40.0); force_N=-50.0)
@printf("3: stay %s, f_tol 40 err %.2e\n", all(xs(r3) .== front), abs(xs(r3b)[end] - solution(0.005, front, -0.1, -50.0)))
r4 = front_run(ModalDogClutch(; initial_position_m=0.013, velocity_tolerance_m_s=0.0); force_N=-50.0)
@printf("4: err %.2e\n", maximum(abs.(xs(r4) .- solution.(r4.t, front, 0.0, -50.0))))
r5 = front_run(ModalDogClutch(; direction=:negative, initial_position_m=-0.013); force_N=50.0)
@printf("5: err %.2e\n", maximum(abs.(xs(r5) .+ solution.(r5.t, front, -0.1, -50.0))))
r6a = front_run(ModalDogClutch(; initial_position_m=prevfloat(front, 2)); force_N=-50.0)
r6b = front_run(ModalDogClutch(; initial_position_m=prevfloat(front, 3)); force_N=-50.0)
@printf("6: kick err %.2e, free err %.2e\n", abs(xs(r6a)[2] - solution(5e-5, front, -0.1, -50.0)),
    maximum(abs.(xs(r6b) .- solution.(r6b.t, prevfloat(front, 3), 0.0, -50.0))))
r7 = front_run(ModalDogClutch(; initial_position_m=0.012999); force_N=-50.0)
@printf("7: err %.2e\n", maximum(abs.(xs(r7) .- solution.(r7.t, 0.012999, 0.0, -50.0))))
r8a = front_run(ModalDogClutch(; initial_position_m=front); ring_velocity_m_s=0.05)
r8b = front_run(ModalDogClutch(; initial_position_m=front); ring_velocity_m_s=-0.05)
@printf("8: max-front %.2e, end-front %.2e\n", maximum(xs(r8a)) - front, xs(r8b)[end] - front)
r9 = front_run(ModalDogClutch(; initial_position_m=front); hub_velocity_rad_s=0.3, force_N=50.0)
y9 = r9.outputs["net"]
println("9: rows ", size(y9, 1), " end column ", y9[:, end])
r10s = front_run(ModalDogClutch(; initial_position_m=0.013); force_N=-50.0, linear_solver=:sparse)
@printf("10: sparse-dense %.2e\n", maximum(abs.(xs(r10s) .- xs(r1))))
@printf("2b: all == 0.013 %s; 3b: all == 0.013 %s\n", all(xs(r2) .== 0.013), all(xs(r3) .== 0.013))
