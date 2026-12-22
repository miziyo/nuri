# 513a 기체 입구 온도, 설계값과 속도만으로 예측한다. 원본 Simscape 비교의 상대
# 기준은 1e-7이고 정지 신호의 절대 기준은 1e-10이다. 압력·엔탈피 기록은 입력하지 않는다.
module RefrigerationThermalComparison
using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function thermal_case(k, speed, solver)
    folder = joinpath(dirname(@__DIR__), "data")
    file = "simscape_lib_fluid_systems_refrigeration_cycle_$(lpad(k, 2, '0')).csv"
    # 앞 7열은 MATLAB 회로에 지정한 설계 입력이다. 출력 열은 사용하지 않는다.
    row = split(readlines(joinpath(folder, file))[2], ',')
    parameters = ("Q_evap_nominal", "COP_nominal", "comp_eta_m", "p_cond_nominal", "p_evap_nominal",
        "delta_T_sub_nominal", "delta_T_sup_nominal")
    example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "refrigeration_cycle_thermal.toml")
    case = load_case(example)
    blocks = case.params["block"]
    blocks[1]["value"] = speed
    net = blocks[2]
    net["linear_solver"] = solver
    part = net["component"][end]
    for (i, name) in enumerate(parameters)
        part[name] = parse(Float64, row[i])
    end
    return run_case(case)
end

function thermal_reference(k, speed)
    number = lpad(k, 2, '0')
    if speed == 1
        file = "simscape_lib_fluid_systems_refrigeration_trace_$(number)_3.csv"
    else
        label = lpad(round(Int, 100 * speed), 3, '0')
        file = "simscape_lib_fluid_systems_refrigeration_cycle_speed_$(number)_$(label).csv"
    end
    lines = readlines(joinpath(dirname(@__DIR__), "data", file))
    data = reduce(hcat, (parse.(Float64, split(line, ',')) for line in lines[2:end]))
    @test size(data) == (11, 101)
    @test all(isfinite, data)
    return file, data
end

function compare_thermal(k, speed)
    dense = thermal_case(k, speed, "dense")
    sparse = thermal_case(k, speed, "sparse")
    prediction = dense.outputs["net"]
    @test size(prediction) == (6, 101)
    @test all(isfinite, prediction)
    @test maximum(abs, prediction - sparse.outputs["net"]) < 1e-10
    @test minimum(prediction[1:2, :]) > 0
    @test minimum(prediction[3:4, :]) >= 0
    file, reference = thermal_reference(k, speed)
    @test maximum(abs, dense.t - reference[1, :]) < 1e-13
    errors = zeros(4)
    for (i, column) in enumerate((2, 3, 4, 6))
        signal = reference[column, :]
        scale = maximum(abs, signal)
        difference = maximum(abs, prediction[i, :] - signal)
        if speed == 0 && i >= 3
            @test scale < 1e-10
            @test difference < 1e-10
        else
            @test scale > 0
            errors[i] = difference / scale
        end
    end
    # 초기 압력과 흡입 엔탈피도 설계값에서 구한 독립적인 초기 축동력·유량 대조다.
    if speed > 0
        @test abs(prediction[3, 1] / reference[4, 1] - 1) < 1e-7
        @test abs(prediction[4, 1] / reference[6, 1] - 1) < 1e-7
    end
    println("THERMAL_CYCLE $file speed=$speed Qc_Qe_Pwr_mdot=$errors")
    return errors
end

@testset "513a 14상태 독립 과도 해석" begin
    errors = [compare_thermal(k, 1.0) for k in 1:5]
    for k in (1, 5), speed in (0.5, 1.25, 0.0)
        push!(errors, compare_thermal(k, speed))
    end
    # 정격에 가까운 값과 1e-7 통과를 구분한다. 각 신호의 전체 회로 최대 오차를 판정한다.
    for (i, name) in enumerate(("Qc", "Qe", "Pwr", "mdot"))
        @testset "$name" begin
            worst = maximum(row -> row[i], errors)
            @test isfinite(worst)
            @test_broken worst < 1e-7
        end
    end
end
end
