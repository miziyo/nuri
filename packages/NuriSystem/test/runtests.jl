# 신호 블록의 방정식과 블록 시스템의 연결 규칙을 검증한다.
# 실행 순서, 피드백, 케이스 등록 및 CLI 결과를 확인한다.

using Test
using NuriSystem
using NuriCore

# 기존 신호 검증이 정의한 오류 도우미를 열회로망 검증에서도 공유한다.

function check_signal_equation(block, x, u, t, expected, direct)
    y = zeros(1)
    outputs!(y, block, x, u, t)
    @test y == [expected]
    @test n_inputs(block) == length(u)
    @test n_outputs(block) == 1
    @test has_direct_feedthrough(block) == direct
    @test n_states(block) == length(x)
    @test initial_state(block) == x
    dx = zeros(length(x))
    derivatives!(dx, block, x, u, t)
    @test dx == (block isa Integrator ? u : Float64[])
end

function argument_error_message(callback, args...; kwargs...)
    exception = try
        callback(args...; kwargs...)
        nothing
    catch caught_exception
        caught_exception
    end
    @test exception isa ArgumentError
    return sprint(showerror, exception)
end

function all_names_in_message(names, text)
    for name in names
        if !occursin(name, text)
            return false
        end
    end
    return true
end

function custom_constant_from_test_params(params)
    return Constant(params["value"])
end

@testset "NuriSystem" begin
    @testset "신호 방정식과 기본 인터페이스" begin
        @testset "상수 출력" begin
            check_signal_equation(Constant(2), Float64[], Float64[], 0., 2., false)
        end
        @testset "계단 전 출력" begin
            check_signal_equation(Step(0.5, 2, 3), Float64[], Float64[], 0.4, 2., false)
        end
        @testset "계단 시각의 출력" begin
            check_signal_equation(Step(0.5, 2, 3), Float64[], Float64[], 0.5, 3., false)
        end
        @testset "이득 출력" begin
            check_signal_equation(Gain(3), Float64[], [2.], 0., 6., true)
        end
        @testset "부호 합산 출력" begin
            check_signal_equation(Sum([1, -1]), Float64[], [5., 2.], 0., 3., true)
        end
        @testset "적분기 출력과 미분" begin
            check_signal_equation(Integrator(4), [4.], [7.], 0., 4., false)
        end
        for signs in (Int[], [0], [2], [1, -2])
            @test_throws ArgumentError Sum(signs)
        end
        @test_throws ArgumentError Sum([NaN])
    end
    @testset "포트 연결과 위상 실행 순서" begin
        sys = BlockSystem()
        add_block!(sys,"last", Gain(5))
        add_block!(sys,"middle", Gain(3))
        add_block!(sys,"source", Constant(2))
        @test_throws ArgumentError connect!(sys, ("source", NaN), ("last", 1))
        @test_throws ArgumentError connect!(sys, ("source", 1), ("last", NaN))
        @test occursin("source", argument_error_message(add_block!, sys, "source", Constant(1)))
        @testset "잘못된 연결 1" begin
            from = ("absent", 1)
            to = ("last", 1)
            name = "absent"
            @test occursin(name, argument_error_message(connect!, sys, from, to))
        end
        @testset "잘못된 연결 2" begin
            from = ("source", 1)
            to = ("absent", 1)
            name = "absent"
            @test occursin(name, argument_error_message(connect!, sys, from, to))
        end
        @testset "잘못된 연결 3" begin
            from = ("source", 0)
            to = ("last", 1)
            name = "source"
            @test occursin(name, argument_error_message(connect!, sys, from, to))
        end
        @testset "잘못된 연결 4" begin
            from = ("source", 2)
            to = ("last", 1)
            name = "source"
            @test occursin(name, argument_error_message(connect!, sys, from, to))
        end
        @testset "잘못된 연결 5" begin
            from = ("source", 1)
            to = ("last", 0)
            name = "last"
            @test occursin(name, argument_error_message(connect!, sys, from, to))
        end
        @testset "잘못된 연결 6" begin
            from = ("source", 1)
            to = ("last", 2)
            name = "last"
            @test occursin(name, argument_error_message(connect!, sys, from, to))
        end
        connect!(sys, ("source", 1), ("middle", 1))
        connect!(sys, ("middle", 1), ("last", 1))
        @test occursin("last", argument_error_message(connect!, sys, ("source", 1), ("last", 1)))
        result = simulate(sys, RK4();t_end=1., n_steps=2)
        @test signal(result,"last") == fill(30., 3)
        @test result.t == [0., 0.5, 1.]
        @test_throws ArgumentError signal(result,"absent")
        @test_throws ArgumentError signal(result,"last", 2)
        @test_throws ArgumentError signal(result, "last", NaN)
        @test_throws ArgumentError simulate(sys, Euler(); t_end=NaN, n_steps=1)
        @test_throws ArgumentError simulate(sys, Euler(); t_end=1.0, n_steps=NaN)
        # 하나의 출력은 여러 입력에 연결할 수 있다.
        add_block!(sys,"branch", Gain(7))
        connect!(sys, ("source", 1), ("branch", 1))
        @test signal(simulate(sys, Euler();t_end=1, n_steps=1),"branch") == [14., 14.]
        @testset "잘못된 시간 입력 7" begin
            t = 0.
            n_steps = 1
            @test_throws ArgumentError simulate(sys, Euler();t_end=t, n_steps=n_steps)
        end
        @testset "잘못된 시간 입력 8" begin
            t = -1.
            n_steps = 1
            @test_throws ArgumentError simulate(sys, Euler();t_end=t, n_steps=n_steps)
        end
        @testset "잘못된 시간 입력 9" begin
            t = 1.
            n_steps = 0
            @test_throws ArgumentError simulate(sys, Euler();t_end=t, n_steps=n_steps)
        end
        @testset "잘못된 시간 입력 10" begin
            t = 1.
            n_steps = -1
            @test_throws ArgumentError simulate(sys, Euler();t_end=t, n_steps=n_steps)
        end
        unconnected_system = BlockSystem()
        add_block!(unconnected_system,"unwired", Gain(1))
        msg = argument_error_message(simulate, unconnected_system, Euler(); t_end=1, n_steps=1)
        @test occursin("unwired", msg) && occursin("1", msg)
        # 작업 009부터 대수 루프를 푼다. y = 2y의 유일한 해는 y = 0이다.
        loop = BlockSystem()
        add_block!(loop,"sum_loop", Sum([1]))
        add_block!(loop,"gain_loop", Gain(2))
        connect!(loop, ("sum_loop", 1), ("gain_loop", 1))
        connect!(loop, ("gain_loop", 1), ("sum_loop", 1))
        loop_result = simulate(loop, RK4(); t_end=1, n_steps=2)
        @test all(signal(loop_result, "sum_loop") .== 0)
        @test all(signal(loop_result, "gain_loop") .== 0)
        # y = y는 모든 값이 해이므로 야코비안이 특이 행렬이다. 오류 메시지에 루프 블록 이름이 있어야 한다.
        singular_loop = BlockSystem()
        add_block!(singular_loop,"sum_loop", Sum([1]))
        add_block!(singular_loop,"gain_loop", Gain(1))
        connect!(singular_loop, ("sum_loop", 1), ("gain_loop", 1))
        connect!(singular_loop, ("gain_loop", 1), ("sum_loop", 1))
        msg = argument_error_message(simulate, singular_loop, RK4(); t_end=1, n_steps=2)
        @test occursin("algebraic loop", msg)
        @test occursin("sum_loop", msg) && occursin("gain_loop", msg)
    end
    @testset "계단 전환 시각과 적분 상태" begin
        sys = BlockSystem()
        add_block!(sys,"step", Step(0.5, 0, 1))
        add_block!(sys,"x", Integrator(0))
        connect!(sys, ("step", 1), ("x", 1))
        result = simulate(sys, Euler();t_end=1, n_steps=10)
        @test signal(result,"x")[end] ≈ 0.5 atol=1e-12
        @test signal(result,"step") == [zeros(5);ones(6)]
        @test signal(result,"x")[1] == 0
    end
    @testset "블록 케이스 등록과 CLI" begin
        root = normpath(joinpath(@__DIR__,"../../.."))
        path = joinpath(root,"examples/system/first_order_lag.toml")
        case = load_case(path)
        result = run_case(case)
        @test signal(result,"x")[end] ≈ 1-exp(-2) atol=1e-8
        summary = result_summary(case, result)
        @test occursin("Blocks: 4", summary)
        @test occursin("Final time [s]: 1.0", summary)
        for name in ("input","error","inv_tau","x")
            @test occursin("$name:1", summary)
        end
        for method in ("euler","heun","rk4")
            params = deepcopy(case.params)
            params["simulation"]["method"] = method
            @test run_case(Case("method","system", params)) isa SimulationResult
        end
        params = deepcopy(case.params)
        params["simulation"]["method"] = "invalid"
        msg = argument_error_message(run_case, Case("bad", "system", params))
        @test all_names_in_message(("euler","heun","rk4"), msg)
        params = deepcopy(case.params)
        params["block"][1]["type"] = "invalid"
        msg = argument_error_message(run_case, Case("bad", "system", params))
        @test all_names_in_message(("constant","step","gain","sum","integrator"), msg)
        @testset "constant의 필수 키 value" begin
            kind = "constant"
            key = "value"
            block = Dict{String, Any}("name"=>"missing_key","type"=>kind,
                "value"=>1,"t_step"=>0,"before"=>0,"after"=>1,"k"=>1,"signs"=>[1],"x0"=>0)
            delete!(block, key)
            params = Dict{String, Any}("block"=>[block],"simulation"=>case.params["simulation"])
            msg = argument_error_message(run_case, Case("bad", "system", params))
            @test occursin("missing_key", msg) && occursin(key, msg)
        end
        @testset "step의 필수 키 t_step" begin
            kind = "step"
            key = "t_step"
            block = Dict{String, Any}("name"=>"missing_key","type"=>kind,
                "value"=>1,"t_step"=>0,"before"=>0,"after"=>1,"k"=>1,"signs"=>[1],"x0"=>0)
            delete!(block, key)
            params = Dict{String, Any}("block"=>[block],"simulation"=>case.params["simulation"])
            msg = argument_error_message(run_case, Case("bad", "system", params))
            @test occursin("missing_key", msg) && occursin(key, msg)
        end
        @testset "step의 필수 키 before" begin
            kind = "step"
            key = "before"
            block = Dict{String, Any}("name"=>"missing_key","type"=>kind,
                "value"=>1,"t_step"=>0,"before"=>0,"after"=>1,"k"=>1,"signs"=>[1],"x0"=>0)
            delete!(block, key)
            params = Dict{String, Any}("block"=>[block],"simulation"=>case.params["simulation"])
            msg = argument_error_message(run_case, Case("bad", "system", params))
            @test occursin("missing_key", msg) && occursin(key, msg)
        end
        @testset "step의 필수 키 after" begin
            kind = "step"
            key = "after"
            block = Dict{String, Any}("name"=>"missing_key","type"=>kind,
                "value"=>1,"t_step"=>0,"before"=>0,"after"=>1,"k"=>1,"signs"=>[1],"x0"=>0)
            delete!(block, key)
            params = Dict{String, Any}("block"=>[block],"simulation"=>case.params["simulation"])
            msg = argument_error_message(run_case, Case("bad", "system", params))
            @test occursin("missing_key", msg) && occursin(key, msg)
        end
        @testset "gain의 필수 키 k" begin
            kind = "gain"
            key = "k"
            block = Dict{String, Any}("name"=>"missing_key","type"=>kind,
                "value"=>1,"t_step"=>0,"before"=>0,"after"=>1,"k"=>1,"signs"=>[1],"x0"=>0)
            delete!(block, key)
            params = Dict{String, Any}("block"=>[block],"simulation"=>case.params["simulation"])
            msg = argument_error_message(run_case, Case("bad", "system", params))
            @test occursin("missing_key", msg) && occursin(key, msg)
        end
        @testset "sum의 필수 키 signs" begin
            kind = "sum"
            key = "signs"
            block = Dict{String, Any}("name"=>"missing_key","type"=>kind,
                "value"=>1,"t_step"=>0,"before"=>0,"after"=>1,"k"=>1,"signs"=>[1],"x0"=>0)
            delete!(block, key)
            params = Dict{String, Any}("block"=>[block],"simulation"=>case.params["simulation"])
            msg = argument_error_message(run_case, Case("bad", "system", params))
            @test occursin("missing_key", msg) && occursin(key, msg)
        end
        @testset "integrator의 필수 키 x0" begin
            kind = "integrator"
            key = "x0"
            block = Dict{String, Any}("name"=>"missing_key","type"=>kind,
                "value"=>1,"t_step"=>0,"before"=>0,"after"=>1,"k"=>1,"signs"=>[1],"x0"=>0)
            delete!(block, key)
            params = Dict{String, Any}("block"=>[block],"simulation"=>case.params["simulation"])
            msg = argument_error_message(run_case, Case("bad", "system", params))
            @test occursin("missing_key", msg) && occursin(key, msg)
        end
        register_block_type!("custom_constant", custom_constant_from_test_params)
        params = Dict{String, Any}("block"=>[Dict("name"=>"custom","type"=>"custom_constant","value"=>7)],
                                  "simulation"=>case.params["simulation"])
        @test signal(run_case(Case("custom","system", params)),"custom")[end] == 7
        output = IOBuffer()
        cli = joinpath(root,"bin/nuri.jl")
        process = run(pipeline(ignorestatus(`$(Base.julia_cmd()) --startup-file=no --project=$root $cli run $path`), stdout=output, stderr=output))
        @test process.exitcode == 0
        @test occursin("x:1", String(take!(output)))
    end
end

include("thermal_network.jl")
include("thermal_radiation.jl")
include("cosimulation.jl")
include("algebraic_loop.jl")
include("bdf_simulation.jl")
include("dopri5_simulation.jl")
include("system_speed.jl")
include("fixed_step_events.jl")
include("state_events.jl")
include("step_recording.jl")
include("phase_recording.jl")
include("rope_pendulum.jl")
include("dense_recording.jl")
include("record_independence.jl")
include("block_kernels.jl")
include("physical_signals.jl")
include("lookup_tables.jl")
include("scattered_lookup_tables.jl")
include("signal_delays.jl")
include("signal_discrete.jl")
include("signal_sampled.jl")
include("signal_vectors.jl")
include("default_maximum_step.jl")
include("system_stepper.jl")
include("steady_start.jl")
