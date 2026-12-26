# 물리 신호의 포트, 수식, 사건과 TOML 연결을 확인한다.

using NuriODE: DormandPrince
using Test
using NuriCore: TOML

const PHYSICAL_SIGNAL_REPO = normpath(joinpath(@__DIR__, "..", "..", ".."))
include(joinpath(PHYSICAL_SIGNAL_REPO, "benchmarks", "signal_fixtures.jl"))
using .SignalFixtures

function physical_signal_value(block, inputs)
    output = zeros(n_outputs(block))
    outputs!(output, block, Float64[], collect(Float64, inputs), 0.0)
    return only(output)
end

function physical_signal_method()
    return DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
end

function write_physical_signal_case(path, kind, parameters, inputs)
    blocks = Dict{String, Any}[Dict("name"=>"input_$i", "type"=>"constant", "value"=>value)
        for (i, value) in enumerate(inputs)]
    target = Dict{String, Any}("name"=>"target", "type"=>kind, parameters...)
    push!(blocks, target)
    connections = Dict{String, String}[Dict("from"=>"input_$i:1", "to"=>"target:$i") for i in eachindex(inputs)]
    params = Dict(
        "case"=>Dict("name"=>"physical_signal", "solver"=>"system"),
        "simulation"=>Dict("method"=>"dopri5", "t_end"=>1.0, "n_steps"=>100,
            "relative_tolerance"=>1e-10, "absolute_tolerance"=>1e-13),
        "block"=>blocks,
        "connection"=>connections,
    )
    open(path, "w") do io
        TOML.print(io, params)
    end
    return nothing
end

function check_physical_signal_case(path, kind, parameters, block, inputs)
    write_physical_signal_case(path, kind, parameters, inputs)
    system = BlockSystem()
    for (i, value) in enumerate(inputs)
        add_block!(system, "input_$i", Constant(value))
    end
    add_block!(system, "target", block)
    for i in eachindex(inputs)
        connect!(system, ("input_$i", 1), ("target", i))
    end
    api_result = simulate(system, physical_signal_method(); t_end=1.0, n_steps=100)
    @test run_case(load_case(path)) == api_result
    return nothing
end

@testset "026. 물리 신호" begin
    @testset "1. 포트, 상태, 사건, 직통" begin
        # 입력 수, 출력 수, 상태 수, 감시 방향, 직통 여부 순서다.
        metadata = (
            (Constant(1), 0, 1, 0, [], false),
            (Step(1.0, 0.0, 1.0), 0, 1, 0, [], false),
            (Step(1, 0, 1; zero_crossing=true), 0, 1, 0, [1], false),
            (Ramp(), 0, 1, 0, [1], false),
            (Ramp(; zero_crossing=false), 0, 1, 0, [], false),
            (SineWave(), 0, 1, 0, [], false),
            (Sum([1, 1]), 2, 1, 0, [], true),
            (Sum([1, -1]), 2, 1, 0, [], true),
            (Gain(2), 1, 1, 0, [], true),
            (Product(2), 2, 1, 0, [], true),
            (Bias(0.25), 1, 1, 0, [], true),
            (Divide(), 2, 1, 0, [], true),
            (MathFunction(:sin), 1, 1, 0, [], true),
            (SignalSpecification(), 1, 1, 0, [], true),
            (Terminator(), 1, 0, 0, [], false),
            (Integrator(0), 1, 1, 1, [], false),
            (LimitedIntegrator(), 1, 1, 1, [1, -1, -1, 1], false),
            (TransferFunction(), 1, 1, 1, [], false),
            (TransferFunction(; type=:leadlag), 1, 1, 1, [], true),
            (StateSpace(ones(2, 2), [1, 0], [1, 0], 0), 1, 1, 2, [], false),
            (StateSpace(ones(2, 2), [1, 0], [1, 0], 0.5), 1, 1, 2, [], true),
            (Abs(), 1, 1, 0, [], true),
            (Abs(; zero_crossing=true), 1, 1, 0, [0], true),
            (Sign(), 1, 1, 0, [0], true),
            (Max(), 2, 1, 0, [0], true),
            (Max(; zero_crossing=false), 2, 1, 0, [], true),
            (Min(), 2, 1, 0, [0], true),
            (Min(; zero_crossing=false), 2, 1, 0, [], true),
            (Saturation(), 1, 1, 0, [0, 0], true),
            (Saturation(; zero_crossing=false), 1, 1, 0, [], true),
            (DeadZone(), 1, 1, 0, [0, 0], true),
            (DeadZone(; zero_crossing=false), 1, 1, 0, [], true),
            (ThresholdSwitch(), 3, 1, 0, [0], true),
            (ThresholdSwitch(; zero_crossing=false), 3, 1, 0, [], true),
            (RoundingFunction(:floor), 1, 1, 0, [1, -1], true),
            (RoundingFunction(:ceil), 1, 1, 0, [1, -1], true),
            (RoundingFunction(:round), 1, 1, 0, [1, -1], true),
            (RoundingFunction(:fix), 1, 1, 0, [1, -1], true),
        )
        for (block, input_count, output_count, state_count, directions, direct) in metadata
            @test n_inputs(block) == input_count
            @test n_outputs(block) == output_count
            @test n_states(block) == state_count
            @test n_events(block) == length(directions)
            @test event_directions(block) == directions
            @test event_terminal(block) == fill(true, length(directions))
            @test has_direct_feedthrough(block) == direct
        end
    end

    @testset "2. 매개변수 오류" begin
        @test_throws ArgumentError Saturation(; upper=0, lower=0)
        @test_throws ArgumentError DeadZone(; lower=1, upper=0)
        @test_throws ArgumentError TransferFunction(; T=0)
        @test_throws ArgumentError TransferFunction(; type=:leadlag, T1=1, T2=1)
        @test_throws ArgumentError StateSpace([1.0 0; 0 1], [1.0, 0], [1.0, 0], 0.0; E=[1.0 0; 0 0])
        @test_throws ArgumentError MathFunction(:cube)
        @test_throws ArgumentError LimitedIntegrator(; x0=1, upper=0.5)
        @test_throws ArgumentError SineWave(; frequency_Hz=1, angular_frequency_rad_s=1)
        mktempdir() do directory
            path = joinpath(directory, "invalid_math.toml")
            write_physical_signal_case(path, "math_function", ("fcn_choice"=>"cube",), (1.7,))
            @test_throws ArgumentError run_case(load_case(path))
        end
    end

    @testset "3. 정적 출력식" begin
        u = 1.7
        expected_math = (
            :sin=>sin(u), :cos=>cos(u), :exp=>exp(u), :log=>log(u), :pow10=>10.0^u,
            :log10=>log10(u), :square=>u^2, :sqrt=>sqrt(u), :reciprocal=>1/u, :tanh=>tanh(u),
            :pow=>u^1.7,
        )
        for (choice, expected) in expected_math
            @test physical_signal_value(MathFunction(choice; exponent=1.7), (u,)) == expected
        end

        @test physical_signal_value(RoundingFunction(:floor), (-1.5,)) == -2
        @test physical_signal_value(RoundingFunction(:ceil), (-1.5,)) == -1
        @test physical_signal_value(RoundingFunction(:round), (-1.5,)) == -2
        @test physical_signal_value(RoundingFunction(:round), (2.5,)) == 3
        @test physical_signal_value(RoundingFunction(:fix), (-1.7,)) == -1
        @test physical_signal_value(RoundingFunction(:fix), (1.7,)) == 1
        @test physical_signal_value(Divide(), (3, 4)) == 0.75
        @test physical_signal_value(Bias(0.25), (1,)) == 1.25

        dead_zone = DeadZone(; upper=0.5, lower=-0.4)
        @test physical_signal_value(dead_zone, (0.7,)) ≈ 0.2
        @test physical_signal_value(dead_zone, (0.1,)) == 0
        @test physical_signal_value(dead_zone, (-0.9,)) ≈ -0.5
        saturation = Saturation(; upper=0.8, lower=-0.6)
        @test physical_signal_value(saturation, (1,)) == 0.8
        @test physical_signal_value(saturation, (-1,)) == -0.6
        @test physical_signal_value(Max(), (2, 3)) == 3
        @test physical_signal_value(Min(), (2, 3)) == 2
        @test physical_signal_value(ThresholdSwitch(; threshold=0.1), (1, 0.1, 5)) == 1
    end

    @testset "4. P2~P4 기준해와 사건 시각" begin
        p2_event_times_s = [2.602976402001962e-1, 3.743623132604100e-1, 6.542328228194210e-1,
            8.256376867395899e-1, 1.408237308827848, 1.625637686739590]
        for (name, error_limit) in (("P2", 1e-9), ("P3", 3e-9), ("P4", 2e-10))
            fixture = signal_fixture(name)
            system = fixture.build()
            result = simulate(system, physical_signal_method(); t_end=fixture.stop_s, n_steps=100)
            expected = signal_reference(name).outputs
            @test signal_relative_error(signal_output_matrix(result, fixture), expected) <= error_limit
            if name == "P2"
                measured_s = [event.time_s for event in result.events if event.block == "o5"]
                @test length(measured_s) == 6
                for (actual_s, expected_s) in zip(measured_s, p2_event_times_s)
                    @test abs(actual_s - expected_s) <= 2e-10
                end
            elseif name == "P4"
                @test !has_direct_feedthrough(system.blocks[2])
                @test [event.block for event in result.events] == ["setpoint", "sat"]
                sat_times_s = [event.time_s for event in result.events if event.block == "sat"]
                @test abs(only(sat_times_s) - 8.813940609654276e-1) <= 1e-11
            end
        end
    end

    @testset "5. 닫힌 구간에서 모드 유지" begin
        x = Float64[]
        rounding = RoundingFunction(:floor)
        rounding_mode = NuriSystem.simulation_internal_state(rounding)
        start_mode!(rounding_mode, rounding, x, [1.5], 0.0, x, [1.5], 0.0)
        refresh_mode!(rounding_mode, rounding, x, [1.0], 0.0)
        @test rounding_mode.region == 1
        refresh_mode!(rounding_mode, rounding, x, [0.5], 0.0)
        @test rounding_mode.region == 0

        saturation = Saturation(; upper=0.5)
        saturation_mode = NuriSystem.simulation_internal_state(saturation)
        start_mode!(saturation_mode, saturation, x, [1.0], 0.0, x, [1.0], 0.0)
        refresh_mode!(saturation_mode, saturation, x, [0.5], 0.0)
        @test saturation_mode.region == 1

        threshold = ThresholdSwitch(; threshold=0.5)
        threshold_mode = NuriSystem.simulation_internal_state(threshold)
        # 내려가며 문턱값을 지난 순간에는 모드 0을 지키고, 뛰어서 문턱값에 닿으면 모드 1이다.
        threshold_mode.region = 1
        NuriSystem.apply_event!(x, threshold, [1.0, 0.5, 5.0], 0.0, 1, threshold_mode)
        refresh_mode!(threshold_mode, threshold, x, [1.0, 0.5, 5.0], 0.0)
        @test threshold_mode.region == 0
        refresh_mode!(threshold_mode, threshold, x, [1.0, 0.5, 5.0], 1.0)
        @test threshold_mode.region == 1

        sign_block = Sign()
        sign_mode = NuriSystem.simulation_internal_state(sign_block)
        start_mode!(sign_mode, sign_block, x, [-1.0], 0.0, x, [-1.0], 0.0)
        refresh_mode!(sign_mode, sign_block, x, [0.0], 0.0)
        @test sign_mode.region == -1
    end

    @testset "6. 케이스 파일, CLI와 API의 결과 일치" begin
        path = joinpath(PHYSICAL_SIGNAL_REPO, "examples", "system", "ps_pi_control.toml")
        fixture = signal_fixture("P4")
        system = fixture.build(; linear_solver=:auto)
        # 회로망의 출력은 콘덴서의 전압 (상태)이므로 제어기의 신호에 바로 의존하지 않는다. 그래서 대수 고리가 없다.
        @test !has_direct_feedthrough(system.blocks[2])
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        expected = simulate(system, method; t_end=fixture.stop_s, n_steps=100)
        case = load_case(path)
        @test run_case(case) == expected
        cli = joinpath(PHYSICAL_SIGNAL_REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$PHYSICAL_SIGNAL_REPO $cli run $path`
        @test read(command, String) == "Case: ps_pi_control (system)\n" * result_summary(case, expected) * "\n"

        mktempdir() do directory
            path = joinpath(directory, "physical_signal.toml")
            cases = (
                ("step", ("t_step"=>0.4, "before"=>1, "after"=>2, "zero_crossing"=>true),
                    Step(0.4, 1, 2; zero_crossing=true), ()),
                ("ramp", ("slope"=>2, "start_time"=>0.4, "initial_output"=>0.5, "ZeroCross"=>false),
                    Ramp(; slope=2, start_time_s=0.4, initial_output=0.5, zero_crossing=false), ()),
                ("sine_wave", ("amplitude"=>2, "bias"=>0.3, "frequency_SI"=>1.5, "phase"=>0.2),
                    SineWave(; amplitude=2, bias=0.3, frequency_Hz=1.5, phase_rad=0.2), ()),
                ("sine_wave", ("frequency_angular"=>2.5,), SineWave(; angular_frequency_rad_s=2.5), ()),
                ("bias", ("bias"=>0.25,), Bias(0.25), (1.0,)),
                ("divide", (), Divide(), (3.0, 4.0)),
                ("math_function", ("fcn_choice"=>"pow", "v"=>1.7), MathFunction(:pow; exponent=1.7), (1.7,)),
                ("signal_specification", (), SignalSpecification(), (1.7,)),
                ("terminator", (), Terminator(), (1.7,)),
                ("integrator", ("x0"=>0.1, "saturation_spec"=>"Both", "xu"=>0.4, "xl"=>-0.3),
                    LimitedIntegrator(; x0=0.1, upper=0.4, lower=-0.3), (1.0,)),
                ("integrator", ("saturation_spec"=>"Upper", "xu"=>0.4),
                    LimitedIntegrator(; upper=0.4), (1.0,)),
                ("integrator", ("saturation_spec"=>"Lower", "xl"=>-0.3),
                    LimitedIntegrator(; lower=-0.3), (-1.0,)),
                ("transfer_function", ("transfer_function_type"=>"lag", "T"=>0.3, "y0"=>0.1),
                    TransferFunction(; T=0.3, y0=0.1), (0.4,)),
                ("transfer_function", ("transfer_function_type"=>"leadlag", "T1"=>0.5, "T2"=>0.2,
                        "y0"=>0.05, "u0"=>0.4),
                    TransferFunction(; type=:leadlag, T1=0.5, T2=0.2, y0=0.05, initial_input=0.4), (0.4,)),
                ("state_space", ("A"=>[[0, 1], [-4, -0.8]], "B"=>[0, 1], "C"=>[1, 0], "D"=>0.5,
                        "E"=>[[1, 0], [0, 2]], "x0"=>[0.1, -0.2]),
                    StateSpace([0 1; -4 -0.8], [0, 1], [1, 0], 0.5;
                        E=[1 0; 0 2], x0=[0.1, -0.2]), (1.0,)),
                ("abs", ("zero_crossing"=>true,), Abs(; zero_crossing=true), (-1.0,)),
                ("sign", (), Sign(), (-1.0,)),
                ("max", ("ZeroCross"=>false,), Max(; zero_crossing=false), (2.0, 3.0)),
                ("min", ("ZeroCross"=>true,), Min(), (2.0, 3.0)),
                ("saturation", ("upper_limit"=>0.8, "lower_limit"=>-0.6, "ZeroCross"=>false),
                    Saturation(; upper=0.8, lower=-0.6, zero_crossing=false), (1.0,)),
                ("dead_zone", ("upper_limit"=>0.5, "lower_limit"=>-0.4, "ZeroCross"=>false),
                    DeadZone(; upper=0.5, lower=-0.4, zero_crossing=false), (-0.9,)),
                ("ps_switch", ("Threshold"=>0.1, "ZeroCross"=>true),
                    ThresholdSwitch(; threshold=0.1), (1.0, 0.1, 5.0)),
                ("floor", (), RoundingFunction(:floor), (-1.5,)),
                ("ceil", (), RoundingFunction(:ceil), (-1.5,)),
                ("round", (), RoundingFunction(:round), (2.5,)),
                ("fix", (), RoundingFunction(:fix), (-1.7,)),
            )
            for (kind, parameters, block, inputs) in cases
                @testset "$kind" begin
                    check_physical_signal_case(path, kind, parameters, block, inputs)
                end
            end
        end
    end
end

@testset "표본 신호의 반올림은 문턱 사건 없이 입력을 따른다" begin
    mktempdir() do folder
        path = joinpath(folder, "rounding.toml")
        for kind in (:round, :floor, :ceil, :fix)
            block = RoundingFunction(kind; zero_crossing=false)
            @test n_events(block) == 0
            @test isempty(event_directions(block))
            @test isempty(event_terminal(block))
            @test n_events(RoundingFunction(kind)) == 2
            params = Dict("zero_crossing" => false)
            check_physical_signal_case(path, String(kind), params, block, (-1.5,))
        end
    end
end
