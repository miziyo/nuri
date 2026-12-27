# 이산 원천, 재설정, 외부 처음값과 CLI의 수치 결과를 검증한다.

using NuriCore: TOML, load_case, run_case
using NuriODE: DormandPrince
using NuriSystem
using NuriSystem: sample_value, simulation_internal_state
using Test

include(joinpath(@__DIR__, "..", "..", "..", "benchmarks", "discrete_fixtures.jl"))
using .DiscreteFixtures

function check_discrete_case(path, kind, parameters, block, sources, method)
    blocks = Dict{String, Any}[]
    connections = Dict{String, String}[]
    system = BlockSystem()
    for (i, (name, source_kind, source_params, source_block)) in enumerate(sources)
        push!(blocks, Dict("name" => name, "type" => source_kind, source_params...))
        push!(connections, Dict("from" => "$name:1", "to" => "target:$i"))
        add_block!(system, name, source_block)
    end
    push!(blocks, Dict("name" => "target", "type" => kind, parameters...))
    add_block!(system, "target", block)
    for (i, (name, _, _, _)) in enumerate(sources)
        connect!(system, (name, 1), ("target", i))
    end
    config = Dict(
        "case" => Dict("name" => kind, "solver" => "system"),
        "simulation" => Dict("method" => "dopri5", "t_end" => 0.9, "n_steps" => 45,
            "relative_tolerance" => 1e-10, "absolute_tolerance" => 1e-13),
        "block" => blocks,
        "connection" => connections,
    )
    open(path, "w") do io
        TOML.print(io, config)
    end
    @test run_case(load_case(path)) == simulate(system, method; t_end=0.9, n_steps=45)
    return nothing
end

@testset "027b. 이산 원천과 재설정" begin
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    @testset "1. 포트, 상태, 사건과 가장자리 검사" begin
        metadata = (
            (Counter(), 0, 0, [1], false, false),
            (RandomNumber(), 0, 0, [1], false, false),
            (UniformRandomNumber(), 0, 0, [1], false, false),
            (RepeatingSequence(), 0, 0, [1], false, false),
            (AsynchronousSampleHold(), 2, 0, [1, -1], false, true),
            (LimitedIntegrator(), 1, 1, [1, -1, -1, 1], false, false),
            (LimitedIntegrator(; reset=:rising, initial_condition=:external), 3, 1, [1, -1, -1, 1, 1, -1], false, true),
            (LimitedIntegrator(; reset=:falling), 2, 1, [1, -1, -1, 1, -1, 1], false, true),
            (TransferFunction(), 1, 1, Int[], false, false),
            (TransferFunction(; reset=:either), 2, 1, [0], false, true),
            (TransferFunction(; type=:leadlag, reset=:rising), 2, 1, [1, -1], true, true),
        )
        for (block, inputs, states, directions, direct, edges) in metadata
            @test n_inputs(block) == inputs
            @test n_outputs(block) == 1
            @test n_states(block) == states
            @test n_events(block) == length(directions)
            @test event_directions(block) == directions
            @test event_terminal(block) == fill(true, length(directions))
            @test has_direct_feedthrough(block) == direct
            @test checks_edges(block) == edges
        end
    end

    @testset "2. 잘못된 매개변수와 외부 처음값" begin
        @test_throws ArgumentError Counter(; initial_count=6, maximum_count=6)
        @test_throws ArgumentError Counter(; reset_count=1.5)
        @test_throws ArgumentError RandomNumber(; variance=-1)
        @test_throws ArgumentError RandomNumber(; seed=2^31 - 1)
        @test_throws ArgumentError RandomNumber(; offset_s=1, sample_time_s=1)
        @test_throws ArgumentError UniformRandomNumber(; minimum=2, maximum=1)
        @test_throws ArgumentError RepeatingSequence(; durations_s=[1, 0])
        @test_throws ArgumentError RepeatingSequence(; durations_s=[1], start_values=[0, 1])
        @test_throws ArgumentError LimitedIntegrator(; reset=:up)
        @test_throws ArgumentError TransferFunction(; initial_condition=:other)

        system = BlockSystem()
        DiscreteFixtures.add_signal!(system, "source", Constant(2.0))
        DiscreteFixtures.add_signal!(system, "integrator",
            LimitedIntegrator(; upper=1, initial_condition=:external), "source", "source")
        @test_throws ArgumentError simulate(system, method; t_end=1.0, n_steps=10)
    end

    @testset "3. MATLAB mcg16807 수열과 표본 재조회" begin
        samples = (
            (0, [1.1649535105006568, 0.62683908263243138, 0.075080154677682892],
                [0.21895918632809036, 0.047044616214486128, 0.67886471686831895]),
            (12345, [0.8544906548270752, 1.187360783753705, 2.0789222497642976],
                [0.86081227467433186, 0.67190045149619715, 0.63088829658501233]),
            (2147483646, [-0.97944887909532974, 0.26561126812383556, 0.54837272005714632],
                [0.48709106421428316, 0.53951624945714893, 0.64960462630242322]),
        )
        for (seed, normal_values, uniform_values) in samples
            for (block, expected) in ((RandomNumber(; seed), normal_values), (UniformRandomNumber(; seed), uniform_values))
                state = simulation_internal_state(block)
                @test sample_value(block, state, -1) == 0.0
                actual = [sample_value(block, state, i) for i in 0:2]
                @test maximum(abs, actual .- expected) <= 1e-15
                @test sample_value(block, state, 0) == first(actual)
                @test sample_value(block, simulation_internal_state(block), 2) == last(actual)
            end
        end
    end

    @testset "4. 카운터 순환과 연속 수열의 마지막 구간" begin
        system = BlockSystem()
        add_block!(system, "count", Counter(; initial_count=3, reset_count=1, maximum_count=6))
        for solver in (method, RK4())
            result = simulate(system, solver; t_end=10.0, n_steps=10)
            @test signal(result, "count") == [3, 4, 5, 6, 1, 2, 3, 4, 5, 6, 1]
        end
        sequence = BlockSystem()
        block = RepeatingSequence(; signal_type=:continuous, durations_s=[1, 1], start_values=[2, 4])
        add_block!(sequence, "sequence", block)
        result = simulate(sequence, method; t_end=2.0, n_steps=4)
        @test signal(result, "sequence") == [2, 3, 4, 3, 2]
    end

    results = Dict{String, SimulationResult}()
    @testset "5. E1, E2 기준해와 도약 가장자리" begin
        for (name, limit) in (("E1", 2e-10), ("E2", 8e-10))
            fixture = discrete_fixture(name)
            result = simulate(fixture.build(), method; t_end=fixture.stop_s, n_steps=100)
            results[name] = result
            reference = discrete_reference(name)
            @test discrete_relative_error(discrete_output_matrix(result, fixture), reference.outputs) <= limit
        end
        result = results["E2"]
        after_rise = result.t .> 0.4123
        after_fall = result.t .> 0.7111
        @test maximum(abs, signal(result, "sh2")[after_rise] .- sin(2pi * 0.4123)) <= 1e-12
        expected_fall = 0.2 .+ (result.t[after_fall] .- 0.7111)
        @test maximum(abs, signal(result, "int_fall")[after_fall] .- expected_fall) <= 1e-12
    end

    @testset "6. 사건 유무와 적분법에 따른 처음값" begin
        for (name, expected) in (("int_rise", 0.5), ("tf_lag", 0.5), ("tf_ll", 0.4), ("tf_ll_int", 0.3))
            @test first(signal(results["E2"], name)) ≈ expected atol=1e-15 rtol=0
        end
        system = BlockSystem()
        DiscreteFixtures.add_signal!(system, "input", Constant(1.0))
        DiscreteFixtures.add_signal!(system, "leadlag", TransferFunction(; type=:leadlag, y0=0.3), "input")
        for solver in (method, RK4())
            result = simulate(system, solver; t_end=1.0, n_steps=100)
            @test first(signal(result, "leadlag")) ≈ 0.3 atol=1e-15 rtol=0
        end

        switched = BlockSystem()
        DiscreteFixtures.add_signal!(switched, "one", Constant(1.0))
        DiscreteFixtures.add_signal!(switched, "zero", Constant(0.0))
        DiscreteFixtures.add_signal!(switched, "switch", Switch(0.5), "one", "one", "zero")
        DiscreteFixtures.add_signal!(switched, "leadlag", TransferFunction(; type=:leadlag, y0=0.3), "switch")
        for solver in (method, RK4())
            result = simulate(switched, solver; t_end=1.0, n_steps=100)
            @test first(signal(result, "leadlag")) ≈ 0.3 atol=1e-15 rtol=0
        end
    end

    @testset "7. 시작에서 양인 트리거와 고정 간격 가장자리" begin
        result = results["E2"]
        @test all(==(-2.0), signal(result, "sh1")[result.t .< 0.3068])
        reset_times = event_times(result, "int_sat"; index=5)
        @test count(t -> isapprox(t, 0.4123; atol=1e-12, rtol=0), reset_times) == 1

        system = BlockSystem()
        DiscreteFixtures.add_signal!(system, "u", SineWave(; frequency_Hz=1))
        DiscreteFixtures.add_signal!(system, "step", Step(0.4123, 0.0, 1.0; zero_crossing=true))
        DiscreteFixtures.add_signal!(system, "sh2", AsynchronousSampleHold(; initial_output=0.25), "u", "step")
        fixed = simulate(system, RK4(); t_end=1.0, n_steps=200)
        event_s = only(event_times(fixed, "step"))
        @test event_times(fixed, "sh2") == [event_s]
        @test last(signal(fixed, "sh2")) ≈ sin(2pi * event_s) atol=1e-14 rtol=0
    end

    @testset "8. TOML과 API 궤적의 일치" begin
        input = ("input", "constant", Dict("value" => 1.0), Constant(1.0))
        trigger = ("trigger", "step",
            Dict("t_step" => 0.4123, "before" => -1.0, "after" => 1.0, "zero_crossing" => true),
            Step(0.4123, -1.0, 1.0; zero_crossing=true))
        external = ("external", "constant", Dict("value" => 0.4), Constant(0.4))
        cases = (
            ("counter", Dict("sample_time" => [0.1, 0.03], "init_val" => 3, "reset_val" => 1, "max_val" => 6),
                Counter(; sample_time_s=0.1, offset_s=0.03, initial_count=3, reset_count=1, maximum_count=6), ()),
            ("random_number", Dict("sample_time" => 0.1, "mean" => 0.5, "variance" => 2, "initial_seed" => 7),
                RandomNumber(; sample_time_s=0.1, mean=0.5, variance=2, seed=7), ()),
            ("uniform_random_number",
                Dict("sample_time" => [0.1, 0.03], "minimum" => -1, "maximum" => 3, "initial_seed" => 7),
                UniformRandomNumber(; sample_time_s=0.1, offset_s=0.03, minimum=-1, maximum=3, seed=7), ()),
            ("repeating_sequence", Dict("sig_type" => "Discontinuous", "y_init" => -1, "offset" => 0.13,
                "durations" => [0.2, 0.3], "y_start" => [0, 2], "y_end" => [1, 4]),
                RepeatingSequence(; initial_output=-1, offset_s=0.13, durations_s=[0.2, 0.3],
                    start_values=[0, 2], end_values=[1, 4]), ()),
            ("sample_hold", Dict("Y0" => 0.25), AsynchronousSampleHold(; initial_output=0.25), (input, trigger)),
            ("integrator", Dict("reset_method" => "Rising", "initial_condition_spec" => "External"),
                LimitedIntegrator(; reset=:rising, initial_condition=:external), (input, trigger, external)),
            ("transfer_function", Dict("transfer_function_type" => "leadlag", "reset_method" => "Either", "y0" => 0.3),
                TransferFunction(; type=:leadlag, reset=:either, y0=0.3), (input, trigger)),
        )
        mktempdir() do directory
            for (kind, parameters, block, sources) in cases
                check_discrete_case(joinpath(directory, "$kind.toml"), kind, parameters, block, sources, method)
            end
        end
    end
end

@testset "반복 펄스의 출력 시각과 부동소수점 경계" begin
    pulse = RepeatingSequence(; durations_s=[0.05, 0.05], start_values=[5.0, 0.0], end_values=[5.0, 0.0])
    gate = RepeatingSequence(; durations_s=[7.5, 5.0], start_values=[1.0, 0.0], end_values=[1.0, 0.0])
    # 사건을 찾는 함수는 경계 직전과 직후를 구별한다.
    boundary_s = NuriSystem.indexed_start_s(pulse, 3)
    @test NuriSystem.signal_index(pulse, prevfloat(boundary_s)) == 2
    @test NuriSystem.signal_index(pulse, boundary_s) == 3
    @test NuriSystem.recording_index(pulse, 0.15) == 3
    @test NuriSystem.recording_index(pulse, 0.15 - 1e-12) == 2
    @test NuriSystem.recording_index(pulse, 0.15 + 1e-12) == 3
    late = RepeatingSequence(; offset_s=0.1)
    @test NuriSystem.recording_index(late, prevfloat(0.1)) == -1
    thin = RepeatingSequence(; offset_s=1.0, durations_s=[eps(1.0), 1.0])
    @test NuriSystem.recording_index(thin, 1.0) == 0
    system = BlockSystem()
    add_block!(system, "pulse", pulse)
    add_block!(system, "gate", gate)
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    result = simulate(system, method; t_end=20.0, n_steps=400)
    # 50 ms가 한 칸이다. 사건 위치를 부동소수점으로 다시 만들어 비교하지 않는다.
    expected = [iseven(i) && mod(i, 250) < 150 ? 5.0 : 0.0 for i in 0:400]
    @test vec(result.outputs["pulse"] .* result.outputs["gate"]) == expected
    @test vec(result.outputs["pulse"]) == [iseven(i) ? 5.0 : 0.0 for i in 0:400]
    @test vec(result.outputs["gate"]) == [mod(i, 250) < 150 ? 1.0 : 0.0 for i in 0:400]
end
