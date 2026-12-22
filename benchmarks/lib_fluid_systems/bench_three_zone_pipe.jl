# 512a. R2026a의 물 회로와 비교한다. 원본은 simscape_lib_fluid_systems_three_zone_pipe.m으로 생성한다.
# 회로 시험에는 포트 상태, 열량, 분율을 동시에 확인한다. 열전달식 시험에서는 기록된 내부 상태를 입력으로 쓴다.
# 상대 오차 상한은 1e-7이다. 영 신호는 절대 1e-10으로 확인한다.
module ThreeZoneReference
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case

function make_case(k, solver)
    case = load_case(joinpath(@__DIR__, "../../examples/lib_fluid_systems/three_zone_pipe_2p.toml"))
    blocks = case.params["block"]
    net = last(blocks)
    net["linear_solver"] = solver
    parts = Dict(item["name"] => item for item in net["component"])
    initial = [320, 320, 500, 500, 0.25, 0.65, 340, 0.35, 320, 500, 320, 500][k]
    parts["ambient"]["temperature"] = [390, 295, 410, 590, 430, 380, 375, 417, 530, 320, 530, 320][k]
    blocks[1]["value"] = [0.1, -0.01, 0.006, -0.008, 0.03, -0.02, 0.2, 0.01, 0.005, 0.005, 0.001, 0.001][k]
    pipe = parts["pipe"]
    for name in ("supply", "sink")
        reservoir = parts[name]
        if initial < 1
            reservoir["energy_spec"] = "quality"
            reservoir["reservoir_quality"] = initial
            pipe["energy_spec"] = "quality"
            pipe["x_init"] = initial
        else
            reservoir["reservoir_temperature"] = initial
            pipe["T_init"] = initial
        end
    end
    if k in (9, 10)
        pipe["energy_spec"] = "quality"
        pipe["x_init"] = 0.5
    elseif k in (11, 12)
        pipe["T_init"] = 820 - initial
    end
    if k in (7, 8)
        pipe["hc_ext"] = 210.0
        pipe["fin_ratio_ext"] = 3.0
        pipe["eta_fin_ext"] = 0.7
        pipe["fin_ratio_int"] = 1.0
        pipe["eta_fin_int"] = 0.6
    end
    return case
end

function replay_heat(k)
    case = make_case(k, "dense")
    blocks = case.params["block"]
    ambient = only(item["temperature"] for item in last(blocks)["component"] if item["name"] == "ambient")
    rate = abs(first(blocks)["value"])
    pipe = ThreeZonePipe2P()
    if k in (7, 8)
        pipe = ThreeZonePipe2P(external_coefficient_W_m2K=210, internal_fin_ratio=1, external_fin_ratio=3,
            internal_fin_efficiency=0.6, external_fin_efficiency=0.7)
    end
    file = "simscape_lib_fluid_systems_three_zone_state_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(ref) == (10, 101)
    @test maximum(abs, ref[1,:] - (0:0.01:1)) < 1e-12
    heat = zeros(101)
    zones = zeros(3, 101)
    for i in 1:101
        pressure, inlet, outlet = ref[2:4,i]
        heat[i], fractions = NuriNetwork.zone_transfer(pipe, pressure, outlet, inlet, rate, ambient)
        zones[:,i] .= fractions
    end
    ratio = maximum(abs, heat - ref[5,:]) / maximum(abs, ref[5,:])
    println("3Z state $k Q_H_W error=$ratio")
    @test ratio < 1e-7
    @test maximum(abs, zones - ref[6:8,:]) < 1e-10
end

function compare(k, solver)
    result = run_case(make_case(k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_three_zone_pipe_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (7, 101)
    @test size(ref) == (8, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i + 1, :]
        error = maximum(abs, y[i, :] - expected)
        amplitude = maximum(abs, expected)
        ratio = amplitude == 0 ? error : error / amplitude
        @test ratio < (amplitude == 0 ? 1e-10 : 1e-7)
        println("3Z $solver $k $signal error=$ratio")
        flush(stdout)
    end
end

@testset "512a 3구역 관" begin
    for k in 1:12
        replay_heat(k)
    end
    # 상 경계가 움직이지 않는 액체·혼합물·증기 운전을 양쪽 유량 방향과 두 행렬로 확인한다.
    for solver in ("dense", "sparse"), k in 1:12
        @testset "$solver $k" begin
            compare(k, solver)
        end
    end
end

end
