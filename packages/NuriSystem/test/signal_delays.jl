# 신호 지연, 이동 적분, 과거 값의 보간과 CLI 실행을 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriCore: TOML
using NuriSystem: simulate_events
using Test

const DELAY_TEST_REPO = normpath(joinpath(@__DIR__, "..", "..", ".."))
include(joinpath(DELAY_TEST_REPO, "benchmarks", "delay_fixtures.jl"))
using .DelayFixtures

function write_delay_block_case(path, kind, parameters, sources)
    blocks = Dict{String, Any}[Dict("name" => name, "type" => source_type, source_parameters...)
        for (name, source_type, source_parameters, _) in sources]
    push!(blocks, Dict("name" => "target", "type" => kind, parameters...))
    connections = [Dict("from" => "$(source[1]):1", "to" => "target:$i")
        for (i, source) in enumerate(sources)]
    config = Dict(
        "case" => Dict("name" => kind, "solver" => "system"),
        "simulation" => Dict("method" => "dopri5", "t_end" => 1.1, "n_steps" => 100,
            "relative_tolerance" => 1e-10, "absolute_tolerance" => 1e-13, "maximum_step" => 0.05),
        "block" => blocks,
        "connection" => connections,
    )
    open(path, "w") do io
        TOML.print(io, config)
    end
    return nothing
end

function check_delay_block_case(path, kind, parameters, block, sources)
    write_delay_block_case(path, kind, parameters, sources)
    system = BlockSystem()
    for (name, _, _, source_block) in sources
        add_block!(system, name, source_block)
    end
    add_block!(system, "target", block)
    for (i, source) in enumerate(sources)
        connect!(system, (source[1], 1), ("target", i))
    end
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13, maximum_step_s=0.05)
    @test run_case(load_case(path)) == simulate(system, method; t_end=1.1, n_steps=100)
    return nothing
end

@testset "027a. 지연과 주기 추정기" begin
    @testset "1. 포트, 상태, 사건과 과거 범위" begin
        # 입력 수, 출력 수, 상태 수, 직통 여부, 걸음 상한 [s], 보관 길이 [s] 순서다.
        metadata = (
            (ConstantDelay(; delay_s=0.3), 1, 1, 0, false, 0.3, 0.3),
            (VariableDelay(; maximum_delay_s=1.5), 3, 1, 0, true, Inf, 1.5),
            (ConstantOffsetEstimator(; f0_Hz=5), 1, 1, 1, false, 0.2, 0.2),
            (RMSEstimator(; f0_Hz=5), 1, 1, 1, false, 0.2, 0.2),
            (HarmonicAmplitudePhaseEstimator(; f0_Hz=5), 1, 2, 2, false, 0.2, 0.2),
            (HarmonicRealImaginaryEstimator(; f0_Hz=5), 1, 2, 2, false, 0.2, 0.2),
        )
        for (block, inputs, outputs, states, direct, cap_s, lookback_s) in metadata
            @test n_inputs(block) == inputs
            @test n_outputs(block) == outputs
            @test n_states(block) == states
            @test n_events(block) == 1
            @test event_terminal(block) == [true]
            @test event_directions(block) == (block isa VariableDelay ? [0] : [1])
            @test has_direct_feedthrough(block) == direct
            @test records_history(block)
            @test block_maximum_step_s(block) == cap_s
            @test history_lookback_s(block) == lookback_s
        end
    end

    @testset "2. 매개변수와 지원하지 않는 경로" begin
        @test_throws ArgumentError ConstantDelay(; delay_s=0)
        @test_throws ArgumentError ConstantDelay(; input_history=NaN)
        @test_throws ArgumentError VariableDelay(; maximum_delay_s=0)
        @test_throws ArgumentError RMSEstimator(; f0_Hz=0)
        @test_throws ArgumentError HarmonicAmplitudePhaseEstimator(; harmonic=1.5)
        @test_throws ArgumentError HarmonicRealImaginaryEstimator(; harmonic=0)
        @test_throws ArgumentError HarmonicAmplitudePhaseEstimator(; amplitude_minimum=-1)
        invalid_delay = DelayFixtures.build_d1(; delay_bias_s=-0.2)
        @test_throws ArgumentError simulate(invalid_delay, DormandPrince(); t_end=3.0, n_steps=100)
        feedback = delay_fixture("D2").build()
        @test_throws ArgumentError simulate(feedback, RK4(); t_end=2.0, n_steps=100)
        @test_throws ArgumentError simulate_events(feedback, RK4(); t_end=2.0, n_steps=100)

        coupled = build_test_cosimulation_accumulator()
        add_block!(coupled, "delay", ConstantDelay())
        connect!(coupled, ("field", 1), ("delay", 1))
        @test_throws ArgumentError simulate(coupled, DormandPrince(); t_end=2.0, n_steps=100)
        @test_throws ArgumentError simulate_events(coupled, DormandPrince(); t_end=2.0, n_steps=100)

        case = load_case(joinpath(DELAY_TEST_REPO, "examples", "system", "ps_delay_feedback.toml"))
        case.params["simulation"]["method"] = "rk4"
        delete!(case.params["simulation"], "relative_tolerance")
        delete!(case.params["simulation"], "absolute_tolerance")
        case.params["simulation"]["maximum_step"] = 0.05
        message = argument_error_message(run_case, case)
        @test occursin("simulation key maximum_step is only for methods bdf, ndf and dopri5", message)
    end

    @testset "3. 걸음별 보간과 오래된 걸음 버리기" begin
        polynomial(t) = 0.125 - 0.5 * t + t^2 - t^3 + 0.25 * t^4
        quartic = SignalHistory()
        store_history!(quartic, 0.0, [polynomial(0.0)], nothing, true)
        for t in (0.25, 0.5, 0.75, 1.0, 1.125, 1.25, 1.375, 1.5)
            store_history!(quartic, t, [polynomial(t)], nothing, false)
        end
        for t in (0.13, 0.63, 0.96, 1.01, 1.18, 1.46)
            @test only(lookup_history(quartic, t)) ≈ polynomial(t) atol=1e-13 rtol=0
        end

        # 연속인 값이라도 경계 양쪽의 다항식 계수가 다를 수 있다.
        piecewise = SignalHistory()
        store_history!(piecewise, 0.0, [0.0], nothing, true)
        for t in 0.25:0.25:2.0
            value = t <= 1.0 ? t^4 : 1 + (t - 1)^4
            store_history!(piecewise, t, [value], nothing, false)
        end
        @test only(lookup_history(piecewise, 0.99)) ≈ 0.99^4 atol=1e-13 rtol=0
        @test only(lookup_history(piecewise, 1.01)) ≈ 1 + 0.01^4 atol=1e-13 rtol=0

        jump = SignalHistory()
        store_history!(jump, 0.0, [1.0], nothing, true)
        for t in 0.25:0.25:1.0
            store_history!(jump, t, [1.0], nothing, false)
        end
        store_history!(jump, 1.0, [2.0], nothing, true)
        @test isnothing(lookup_history(jump, -1e-9))
        @test lookup_history(jump, 1.0) == [2.0]
        @test only(lookup_history(jump, 1.0 - 1e-9)) ≈ 1.0 atol=1e-13 rtol=0

        cubic(t) = 2 - t + t^3
        slope(t) = -1 + 3 * t^2
        hermite = SignalHistory()
        store_history!(hermite, 0.0, [cubic(0.0)], [slope(0.0)], true)
        for t in (0.25, 0.5, 0.75, 1.0)
            store_history!(hermite, t, [cubic(t)], [slope(t)], false)
        end
        for t in (0.13, 0.32, 0.69, 0.96)
            @test only(lookup_history(hermite, t)) ≈ cubic(t) atol=1e-13 rtol=0
        end

        pruned = SignalHistory()
        store_history!(pruned, 0.0, [0.0], nothing, true)
        for t in 0.25:0.25:300.0
            store_history!(pruned, t, [sin(t)], nothing, false)
            if t == 100.0
                store_history!(pruned, t, [cos(t)], nothing, true)
            end
        end
        cutoff_s = 270.5
        sample_times = range(cutoff_s, 300.0; length=65)
        before = [lookup_history(pruned, t) for t in sample_times]
        prune_history!(pruned, cutoff_s)
        @test [lookup_history(pruned, t) for t in sample_times] == before
        @test length(pruned.segments) == 1
        @test div(length(only(pruned.segments).nodes) - 1, 4) < 300
    end

    @testset "4. D1~D3의 기준해와 사건" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for (name, limit, event_count) in (("D1", 2e-8, 6), ("D2", 7e-9, 1), ("D3", 3e-8, 9))
            fixture = delay_fixture(name)
            result = simulate(fixture.build(), method; t_end=fixture.stop_s, n_steps=100)
            reference = delay_reference(name)
            @test delay_relative_error(delay_output_matrix(result, fixture), reference.outputs) <= limit
            @test length(result.events) == event_count
            if name == "D2"
                @test only(event_times(result, "y")) ≈ 0.21 atol=1e-12 rtol=0
            elseif name == "D3"
                delayed_events = event_times(result, "delay")
                @test length(delayed_events) == 2
                @test delayed_events[1] ≈ 0.2537 atol=1e-12 rtol=0
                @test delayed_events[2] ≈ 0.5660 atol=1e-12 rtol=0
            end
        end
    end

    @testset "5. 지연 0의 되먹임" begin
        system = BlockSystem()
        add_block!(system, "x", Integrator(1.0))
        add_block!(system, "d", Constant(0.0))
        add_block!(system, "hist", Constant(1.0))
        add_block!(system, "y", VariableDelay())
        add_block!(system, "negative", Gain(-1.0))
        connect!(system, ("x", 1), ("y", 1))
        connect!(system, ("d", 1), ("y", 2))
        connect!(system, ("hist", 1), ("y", 3))
        connect!(system, ("y", 1), ("negative", 1))
        connect!(system, ("negative", 1), ("x", 1))
        for (method_type, limit) in ((DormandPrince, 3e-9), (BDF, 6e-8))
            method = method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
            result = simulate(system, method; t_end=1.0, n_steps=100)
            @test signal(result, "y") == signal(result, "x")
            @test maximum(abs, signal(result, "x") .- exp.(-result.t)) <= limit
        end
    end

    @testset "7. TOML 예제와 API의 궤적 일치" begin
        fixture = delay_fixture("D2")
        case = load_case(joinpath(DELAY_TEST_REPO, "examples", "system", "ps_delay_feedback.toml"))
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        @test run_case(case) == simulate(fixture.build(), method; t_end=2.0, n_steps=100)
        for (name, method_type) in (("bdf", BDF), ("ndf", NDF))
            case.params["simulation"]["method"] = name
            case.params["simulation"]["maximum_step"] = 0.05
            method = method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-11, maximum_step_s=0.05)
            @test run_case(case) == simulate(fixture.build(), method; t_end=2.0, n_steps=100)
        end

        source = ("input", "sine_wave", Dict("amplitude" => 0.8, "bias" => 0.2,
            "frequency_SI" => 4.0, "phase" => 0.3),
            SineWave(; amplitude=0.8, bias=0.2, frequency_Hz=4.0, phase_rad=0.3))
        delay = ("delay", "constant", Dict("value" => 0.2), Constant(0.2))
        history = ("history", "constant", Dict("value" => 0.7), Constant(0.7))
        cases = (
            ("constant_delay", Dict("DelayTime" => 0.2, "InputHistory" => 0.7),
                ConstantDelay(; delay_s=0.2, input_history=0.7), (source,)),
            ("variable_delay", Dict("MaxDelayTime" => 1.0),
                VariableDelay(; maximum_delay_s=1.0), (source, delay, history)),
            ("constant_offset_estimator", Dict("f0" => 2.0),
                ConstantOffsetEstimator(; f0_Hz=2.0), (source,)),
            ("rms_estimator", Dict("f0" => 2.0), RMSEstimator(; f0_Hz=2.0), (source,)),
            ("harmonic_amplitude_phase_estimator", Dict("f0" => 2.0, "n" => 2, "amplMin" => 0.1),
                HarmonicAmplitudePhaseEstimator(; f0_Hz=2.0, harmonic=2, amplitude_minimum=0.1), (source,)),
            ("harmonic_real_imaginary_estimator", Dict("f0" => 2.0, "n" => 2),
                HarmonicRealImaginaryEstimator(; f0_Hz=2.0, harmonic=2), (source,)),
        )
        mktempdir() do directory
            for (kind, parameters, block, sources) in cases
                check_delay_block_case(joinpath(directory, "$kind.toml"), kind, parameters, block, sources)
            end
        end
    end
end
