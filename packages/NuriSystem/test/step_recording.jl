# 입력 전환 시각과 기록 시각이 같은 경우와 한 칸씩 다른 부동소수점 수일 때를 나눠 검사한다.
module StepRecordingTests

using NuriCore: load_case, run_case
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Test
using TOML

function check_step_recording(method, start_s, target_s; history=false)
    system = BlockSystem()
    add_block!(system, "step", Step(start_s, 2.0, -1.0; zero_crossing=true))
    add_block!(system, "load", Gain(-4.0))
    add_block!(system, "area", Integrator(0.0))
    connect!(system, ("step", 1), ("load", 1))
    connect!(system, ("step", 1), ("area", 1))
    if history
        add_block!(system, "delay", ConstantDelay(; delay_s=target_s / 10, input_history=2.0))
        connect!(system, ("step", 1), ("delay", 1))
    end
    result = simulate(system, method; t_end=2target_s, n_steps=4)
    # 계단이 바뀐 뒤 출력은 −1, 같은 시각의 사건 기록에는 바뀌기 전 +2가 남는다.
    expected = [t < start_s ? 2.0 : -1.0 for t in result.t]
    @test result.t[3] == target_s
    @test vec(result.outputs["step"]) == expected
    @test vec(result.outputs["load"]) == -4 .* expected
    events = filter(event -> event.block == "step", result.events)
    @test length(events) == 1
    event = only(events)
    @test event.outputs["step"] == [2.0]
    @test event.outputs["load"] == [-8.0]
    @test abs(event.time_s - start_s) <= 8eps(start_s)
    # 적분한 면적은 X(t) = 2 min(t, t₀) − max(0, t − t₀). 기록 순서로 면적이 바뀌면 안 된다.
    area = [2 * min(t, start_s) - max(0, t - start_s) for t in result.t]
    @test vec(result.outputs["area"]) ≈ area atol=1e-10 rtol=1e-11
    if history
        @test result.outputs["delay"][1, 3] == 2.0
        @test result.outputs["delay"][1, 4] == -1.0
    end
    return result
end

@testset "계단 전환 시각과 출력 기록" begin
    for method in (BDF(), NDF(), DormandPrince())
        for target_s in (0.1, 0.5, 2.5, 100.0, 140.0)
            for start_s in (prevfloat(target_s), target_s, nextfloat(target_s))
                check_step_recording(method, start_s, target_s)
            end
        end
        check_step_recording(method, 0.5, 0.5; history=true)
    end

    # 다른 감시 함수나 먼 사건을 기다리지 않는다. 지정 시각보다 한 칸 빠른 표본도 그대로다.
    block = Step(1.0, 2.0, -1.0; zero_crossing=true)
    mode = NuriSystem.simulation_internal_state(block)
    function pending(t, gap_s, index)
        return NuriSystem.record_rounded_event(block, mode, Float64[], Float64[], t, gap_s, index)
    end
    @test pending(1.0, 2eps(1.0), 1)
    @test pending(nextfloat(1.0), eps(1.0), 1)
    @test !pending(prevfloat(1.0), eps(1.0), 1)
    @test !pending(1.0, 9eps(1.0), 1)
    @test !pending(1.0, 2eps(1.0), 2)
    @test !pending(1.0, -eps(1.0), 1)
    mode.region = 1
    @test !pending(1.0, 2eps(1.0), 1)

    mktempdir() do folder
        config = Dict(
            "case" => Dict("name" => "event", "solver" => "system"),
            "block" => [Dict{String, Any}("name" => "command", "type" => "step",
                "t_step" => 140.0, "before" => 140.0, "after" => 110.0, "zero_crossing" => true),
                Dict{String, Any}("name" => "area", "type" => "integrator", "x0" => 0.0)],
            "connection" => [Dict("from" => "command:1", "to" => "area:1")],
            "simulation" => Dict{String, Any}("t_end" => 200.0, "n_steps" => 400, "method" => "bdf"))
        file = joinpath(folder, "command.toml")
        open(io -> TOML.print(io, config), file, "w")
        result = run_case(load_case(file))
        @test result.t[281] == 140.0
        @test result.outputs["command"][1, 280:282] == [140.0, 110.0, 110.0]
        @test only(result.events).outputs["command"] == [140.0]
        @test last(result.outputs["area"]) ≈ 26200.0 atol=1e-7
    end
end

@testset "지연 입력의 상수 보존과 사건 전후" begin
    history = NuriSystem.SignalHistory()
    # 4차 보간의 가중치 합으로 상수 2가 2.0000000000000004까지 변한 회귀를 확인한다.
    for i in 0:4
        NuriSystem.store_history!(history, 0.25i, [2.0, -7.1, -0.0], nothing, i == 0)
    end
    for t in (0.1, 0.27, 0.36, 0.4, 0.55, 0.63, 0.97, prevfloat(1.0))
        value = NuriSystem.lookup_history(history, t)
        @test isequal(value, [2.0, -7.1, -0.0])
        value[1] = 123.0
        @test NuriSystem.lookup_history(history, 0.0)[1] == 2.0
    end
    for i in 0:4
        t = 1.0 + 0.25i
        NuriSystem.store_history!(history, t, [t^4, 2t - 3, 1.5], nothing, i == 0)
    end
    @test NuriSystem.lookup_history(history, 1.0) == [1.0, -1.0, 1.5]
    for t in (1.02, 1.21, 1.45, 1.76, 1.96)
        @test NuriSystem.lookup_history(history, t) ≈ [t^4, 2t - 3, 1.5] rtol=1e-14
    end
    # 양 끝값이 같아도 기울기를 준 Hermite 구간은 중간값이 변한다.
    curved = NuriSystem.SignalHistory()
    NuriSystem.store_history!(curved, 0.0, [2.0], [1.0], true)
    NuriSystem.store_history!(curved, 1.0, [2.0], [-1.0], false)
    @test NuriSystem.lookup_history(curved, 0.5) == [2.25]
end

end
