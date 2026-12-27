# 삼각 함수의 부호로 펄스를 만든다. 전환 전후 표본의 값과 실제 적분 모드를 구분한다.
module PhaseRecordingTests

using NuriSystem
using NuriODE: BDF, NDF, DormandPrince
using Test

function phase_pulse(choice, rate_rad_s; history=false)
    system = BlockSystem()
    add_block!(system, "time", Ramp(; zero_crossing=false))
    add_block!(system, "phase", Gain(rate_rad_s))
    add_block!(system, "wave", MathFunction(choice))
    add_block!(system, "sign", Sign())
    add_block!(system, "limit", Saturation(; lower=0.0, upper=1.0))
    add_block!(system, "logic", Gain(3.3))
    add_block!(system, "integral", Integrator(0.0))
    connect!(system, ("time", 1), ("phase", 1))
    connect!(system, ("phase", 1), ("wave", 1))
    connect!(system, ("wave", 1), ("sign", 1))
    connect!(system, ("sign", 1), ("limit", 1))
    connect!(system, ("limit", 1), ("logic", 1))
    connect!(system, ("limit", 1), ("integral", 1))
    if history
        add_block!(system, "history", ConstantDelay(; delay_s=0.03))
        connect!(system, ("logic", 1), ("history", 1))
    end
    return system
end

function test_phase(method, choice, rate_rad_s; history=false)
    system = phase_pulse(choice, rate_rad_s; history)
    result = simulate(system, method; t_end=1.0, n_steps=400)
    phases = rate_rad_s .* result.t
    waves = choice == :sin ? sin.(phases) : cos.(phases)
    signs = sign.(waves)
    values = clamp.(signs, 0.0, 1.0)
    @test vec(result.outputs["wave"]) == waves
    @test vec(result.outputs["sign"]) == signs
    @test vec(result.outputs["limit"]) == values
    @test vec(result.outputs["logic"]) == 3.3 .* values
    @test last(result.outputs["integral"]) ≈ 0.5 atol=2e-7

    # 바깥쪽 기록 격자를 바꿔도 사건 전 값, 적분 결과 및 사건의 순서는 유지해야 한다.
    second = simulate(system, method; t_end=1.0, n_steps=173)
    @test [event.block for event in result.events] == [event.block for event in second.events]
    @test [event.time_s for event in result.events] == [event.time_s for event in second.events]
    @test [event.outputs["sign"] for event in result.events] == [event.outputs["sign"] for event in second.events]
    @test last(result.outputs["integral"]) == last(second.outputs["integral"])
end

@testset "삼각 함수의 영교차 표본과 적분 중의 부호" begin
    for method in (BDF(; maximum_step_s=0.001), NDF(; maximum_step_s=0.001), DormandPrince(; maximum_step_s=0.001))
        test_phase(method, :sin, -100pi)
        test_phase(method, :sin, 20pi)
        test_phase(method, :cos, 16pi)
    end
    test_phase(BDF(; maximum_step_s=0.001), :sin, 20pi; history=true)
end

@testset "부호의 기록 전후 한 칸과 원래 상태 복구" begin
    system = phase_pulse(:sin, 1.0)
    rhs, state = NuriSystem.prepare_simulation(system)
    outputs = Dict(name => zeros(n_outputs(block), 1) for (name, block) in zip(system.names, system.blocks))
    for phase_rad in (prevfloat(Float64(pi)), Float64(pi), nextfloat(Float64(pi)))
        before = -Int(sign(sin(phase_rad)))
        rhs.internal_states[4].region = before
        rhs.internal_states[5].region = before
        NuriSystem.record_dense_sample!(outputs, rhs, state, phase_rad, 1)
        @test outputs["sign"][1] == sign(sin(phase_rad))
        @test outputs["logic"][1] == 3.3 * max(sign(sin(phase_rad)), 0)
        @test rhs.internal_states[4].region == before
        @test rhs.internal_states[5].region == before
    end
    for phase_rad in (0.0, 0.2, NaN, Inf)
        rhs.y[2][1] = phase_rad
        rhs.y[3][1] = isfinite(phase_rad) ? sin(phase_rad) : NaN
        @test isnothing(NuriSystem.recorded_phase_sign(rhs, 4))
    end
    nonperiodic, _ = NuriSystem.prepare_simulation(phase_pulse(:tanh, 1.0))
    nonperiodic.y[2][1] = pi
    nonperiodic.y[3][1] = eps(Float64)
    @test isnothing(NuriSystem.recorded_phase_sign(nonperiodic, 4))
end

end
