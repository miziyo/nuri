# 512a. R2026a의 물 회로와 비교한다. 원본은 simscape_lib_fluid_systems_three_zone_pipe.m으로 생성한다.
# 회로 시험에는 포트 상태, 열량, 분율을 동시에 확인한다. 열전달식 시험에서는 기록된 내부 상태를 입력으로 쓴다.
# 상대 오차 상한은 1e-7이다. 영 신호는 절대 1e-10으로 확인한다.
module ThreeZoneReference
using Test, NuriNetwork, NuriSystem
import NuriODE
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

# 이동 경계 실험. 원본 10 ms와 세분한 125 µs의 물성·허용 오차·출력 간격은 동일하다.
# 가열 한 회로와 냉각 여섯 회로의 (번호, 유량 kg/s, 주변 온도 K) 조합이다.
const moving_cases = ((10, 0.055, 320), (11, 0.007, 530), (14, 0.067, 370),
    (16, 0.075, 350), (18, 0.085, 400), (20, 0.060, 290), (22, 0.063, 350))

function moving_data(name)
    file = "simscape_lib_fluid_systems_three_zone_moving_$name.csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    return reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
end

function moving_case(k, rate, ambient, solver)
    case = make_case(k == 11 ? 11 : 10, solver)
    blocks = case.params["block"]
    first(blocks)["value"] = rate
    source = only(item for item in last(blocks)["component"] if item["name"] == "ambient")
    source["temperature"] = ambient
    return case
end

# 0인 신호에 대해서는 절대 차이를 그대로 반환한다.
function peak_error(values, expected)
    difference = maximum(abs, values - expected)
    amplitude = maximum(abs, expected)
    return amplitude == 0 ? difference : difference / amplitude
end

# 관만 연속 상태를 갖는다. 전열계수 비의 두 이력을 얻기 위해 BDF의 보간 상태를 기록한다.
# 원본 압력·입구·출구 내부 에너지는 적분이 끝난 뒤 재생용 사본에만 주입한다.
function replay_moving(case, original, rate, ambient)
    system = NuriSystem.system_from_case(case)
    network = last(system.blocks)
    index = only(findall(==("pipe"), network.names))
    component = network.components[index]
    layout = network.views[index]
    method = NuriSystem.simulation_method(case.params["simulation"])
    rhs, state = NuriSystem.prepare_simulation(system)
    NuriSystem.initialize_from_inputs!(rhs, state, 0.0)
    times = collect(0.0:0.01:1.0)
    integrator = NuriSystem.simulation_integrator(method, rhs, state, times)
    replay = zeros(4, length(times))
    algebraic = zeros(network.unknowns)
    sampled = copy(state)
    @test length(state) == length(layout.states) == 6
    for n in eachindex(times)
        t = times[n]
        if n > 1
            while NuriODE.integrator_time(integrator) < t
                NuriODE.advance_step!(integrator)
            end
            NuriSystem.interpolate_record_state!(state, integrator, t, rhs)
        end
        sampled .= state
        sampled[layout.states[1]] = original[10, n]
        sampled[layout.states[2]] = original[12, n]
        sampled[layout.states[4]] = original[11, n]
        point = NuriNetwork.NetworkPoint(algebraic, sampled, Float64[], t)
        heat, fractions = NuriNetwork.zone_network_transfer(component, layout, point, rate, -rate, ambient)
        replay[1, n] = heat
        replay[2:4, n] .= fractions
    end
    for i in 1:4
        expected = original[i+5, :]
        error = peak_error(replay[i, :], expected)
        @test error < (all(iszero, expected) ? 1e-10 : 1e-7)
    end
    println("3Z raw replay: Q=", peak_error(replay[1, :], original[6, :]),
        " zV=", peak_error(replay[4, :], original[9, :]))
end

function compare_moving(k, rate, ambient, solver, original, fine)
    case = moving_case(k, rate, ambient, solver)
    result = run_case(case)
    outputs = result.outputs["net"]
    @test size(outputs) == (7, 101)
    @test maximum(abs, result.t - original[2, :]) < 1e-12
    @test maximum(abs, result.t - fine[2, :]) < 1e-12
    signals = ("p_B_Pa", "T_B_K", "u_B_J_kg", "Q_H_W", "z_L", "z_M", "z_V")
    for (i, signal) in enumerate(signals)
        raw_error = peak_error(outputs[i, :], original[i+2, :])
        expected = fine[i+2, :]
        error = peak_error(outputs[i, :], expected)
        println("3Z moving $solver $k $signal original=$raw_error fine=$error")
        # 원본 포트 차이는 별도 진단으로 남긴다. 독립 회로 판정에는 세분한 포트 자료를 쓴다.
        @test error < (all(iszero, expected) ? 1e-10 : 1e-7)
    end
    if solver == "dense"
        replay_moving(case, original, rate, ambient)
    end
end

@testset "512a 혼합물·증기 공존" begin
    original = moving_data("original")
    fine = moving_data("fine")
    steps = moving_data("steps")
    for (k, rate, ambient) in moving_cases
        raw_case = original[:, original[1, :] .== k]
        fine_case = fine[:, fine[1, :] .== k]
        resolution = steps[:, steps[1, :] .== k]
        @test size(raw_case) == size(fine_case) == (12, 101)
        @test any(n -> raw_case[8, n] > 0 && raw_case[9, n] > 0, axes(raw_case, 2))
        @test any(n -> fine_case[8, n] > 0 && fine_case[9, n] > 0, axes(fine_case, 2))
        @test resolution[2, :] ≈ [0.01, 0.001, 0.0005, 0.00025]
        @test resolution[3, 1] ≈ maximum(abs, raw_case[11, :] - fine_case[11, :])
        @test resolution[4, 1] ≈ peak_error(raw_case[6, :], fine_case[6, :])
        @test resolution[5, 1] ≈ peak_error(raw_case[9, :], fine_case[9, :])
        # 마지막 두 MATLAB 계산(250 µs와 125 µs)의 열량·증기 분율도 같은 기준을 만족해야 한다.
        @test maximum(abs, resolution[4:5, end]) < 1e-7
        for solver in ("dense", "sparse")
            @testset "$solver $k" begin
                compare_moving(k, rate, ambient, solver, raw_case, fine_case)
            end
        end
    end
end

end
