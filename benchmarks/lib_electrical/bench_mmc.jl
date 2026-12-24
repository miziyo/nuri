# 작업 312s: Modular Multilevel Converter Arm·Leg·(Three-Phase)를 독립 기준해 (이상 스위칭 함수 선형 식, 행렬 지수)에
# 비교한다. BDF rtol 1e-10. 회로 연결·게이트 순서·등가 모델 식은 표준 MMC 가정이다 (문서에 없음, PC Simscape 확인 전).
# 판정: PWM 등가 모델과 파형 제어 등가 모델 ≤ 1e-8, 상세 모델 (소자 R_on, ESR, 꺼짐 누설 포함) ≤ 2e-3.
module ElectricalMMCBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "mmc_fixtures.jl"))
using .ElectricalMMCFixtures

relative_error(values, reference) = maximum(abs, values .- reference) / maximum(abs, reference)

@testset "312s Electrical Modular Multilevel Converter" begin
    solver = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    for name in ("half_bridge", "full_bridge"), (fidelity, limit) in ((:pwm_equivalent, 1e-8), (:detailed, 2e-3))
        case = MMC_ARM_CASES[name]
        steps = 400
        values = simulate(mmc_arm_system(name; fidelity), solver; t_end=case.times_s[end], n_steps=steps).outputs["net"]
        reference = mmc_arm_reference(name, range(0, case.times_s[end]; length=steps + 1))
        error = maximum(relative_error(values[row, :], reference[row, :]) for row in axes(reference, 1))
        @printf("ELECTRICAL_MMC arm_%s %s reference=%.3e\n", name, fidelity, error)
        @test error <= limit
    end
    steps = 200
    values = simulate(mmc_leg_system(), solver; t_end=0.02, n_steps=steps).outputs["net"]
    reference = mmc_leg_reference(range(0, 0.02; length=steps + 1))
    error = maximum(relative_error(values[row, :], reference[row, :]) for row in axes(reference, 1))
    @printf("ELECTRICAL_MMC leg waveform_equivalent reference=%.3e\n", error)
    @test error <= 1e-8
end

end
