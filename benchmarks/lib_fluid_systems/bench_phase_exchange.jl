# 510a R2026a의 2상 유체 열교환기. 1 ms, 101시점, 설계점·전도 초기값 상대 1e-7.
# 2는 원본, 4는 원본과 별도로 두 세분 시간 간격에서 대조한다. 정격식 4종은 유로 열수지만 대조한다.
module PhaseExchangeReference
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case
const folder = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems")
const data_folder = joinpath(@__DIR__, "..", "data")

function compare510(k, name, v, solver)
    model = load_case(joinpath(folder, name * ".toml"))
    net = only(model.params["block"])
    net["linear_solver"] = solver
    machine = last(net["component"])
    physical = k in (2, 4, 6, 7)
    if physical
        temperature = (320.0, 350.0, 280.0, 420.0, 0.35)[v]
        side = k in (2, 4) ? 1 : 2
        settings = machine["side_$side"]
        if v == 5
            settings["energy_spec"] = "quality"
            settings["initial_quality"] = 0.35
            delete!(settings, "initial_temperature_K")
        else
            settings["initial_temperature_K"] = temperature
        end
        for reservoir in net["component"][2*side-1:2*side]
            if v == 5
                delete!(reservoir, "reservoir_temperature")
                reservoir["energy_spec"] = "quality"
                reservoir["reservoir_quality"] = 0.35
            else
                reservoir["reservoir_temperature"] = temperature
            end
        end
    else
        # 2상 측 출구 엔탈피를 입력하고 반대쪽 유로의 Simscape 질량유량과 Δh를 대조한다.
        machine["outlet_J_kg"] = (2.40e6, 2.44e6, 2.38e6)[v]
    end
    result = run_case(model)
    signals = result.outputs["net"]
    suffix = "$(lpad(k,2,'0'))_$(lpad(v,2,'0')).csv"
    rows = readlines(joinpath(data_folder, "simscape_lib_fluid_systems_phase_exchange_" * suffix))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
    position = k in (2, 4) ? 5 : 2
    expected = reference[position:position+1, :]
    @test size(signals) == (2,101)
    @test maximum(abs, result.t - reference[1,:]) < 1e-12
    @test all(isfinite, signals)
    @test maximum(abs, signals[1,:] + signals[2,:]) < 1e-10
    @test maximum(abs, expected[1,:] + expected[2,:]) < 1e-8
    if physical
        initial = maximum(abs, signals[:,1]-expected[:,1]) / maximum(abs,expected[:,1])
        @test initial < 1e-7
        zone = k in (2,4) ? 2 : 4
        fractions = reference[zone:zone+2,:]
        @test maximum(abs, sum(fractions, dims=1) .- 1) < 1e-10
        @test minimum(fractions) >= -1e-10
        if v <= 3
            @test maximum(abs, reference[zone,:] .- 1) < 1e-10
            @test maximum(abs, reference[zone+1:zone+2,:]) < 1e-10
        elseif v == 4
            @test fractions[3,1] ≈ 1
        else
            @test fractions[2,1] > 0.99
        end
        relative = maximum(abs, signals-expected) / maximum(abs,expected)
        if k == 2 || k == 6 || (k == 7 && v <= 3)
            @test relative < 1e-7
        end
        println("PHASE $solver $k $v initial=$initial transient=$relative")
        if k == 4
            # 습공기는 ode14x의 첫 단계 오차가 클 수 있다. 원본 비교와 세분 대조를 분리한다.
            for substeps in (20, 40)
                tag = lpad(v, 2, '0')
                file = "simscape_lib_fluid_systems_phase_refined_04_$(tag)_$(substeps).csv"
                refined = readlines(joinpath(data_folder, file))
                values = reduce(hcat, (parse.(Float64, split(row, ',')) for row in refined))
                @test size(values) == size(reference)
                @test maximum(abs, result.t - values[1,:]) < 1e-12
                heat = values[position:position+1,:]
                error = maximum(abs, signals - heat) / maximum(abs, heat)
                @test error < 1e-7
                println("MA $solver $v substeps=$substeps transient=$error")
            end
        end
    else
        file = joinpath(data_folder, "simscape_lib_fluid_systems_phase_rating_" * suffix)
        values = parse.(Float64, split(readline(file), ','))
        @test length(values) == 6
        # simlog의 자식 이름 순서에 의존하지 않고 두 유로를 각각 검사한다.
        for i in (1,4)
            rating = abs((values[i] - values[i+1]) * values[i+2])
            error = abs(signals[2,1] - rating) / rating
            @test error < 1e-7
            println("RATING $solver $k $v side=$i error=$error")
        end
        # 등압 저장조인 Nuri 예제와 정격 유량인 Simscape 회로의 순간 출력은 동등 조건이 아니다.
        difference = maximum(abs, signals[:,1]-expected[:,1]) / maximum(abs, expected[:,1])
        println("PHASE $solver $k $v instantaneous_gap=$difference")
    end
    flush(stdout)
end

const model_names = (
    "system_level_heat_exchanger_2p_2p",
    "condenser_evaporator_2p_g",
    "system_level_condenser_evaporator_2p_g",
    "condenser_evaporator_2p_ma",
    "system_level_condenser_evaporator_2p_ma",
    "condenser_evaporator_tl_2p",
    "plate_condenser_evaporator_tl_2p",
    "system_level_condenser_evaporator_2p_tl",
)

@testset "510a 2상 유체 열교환기" begin
    for k in (2,4,6,7,1,3,5,8), solver in ("dense","sparse"), v in 1:(k in (2,4,6,7) ? 5 : 3)
        @testset "$solver $k $v" begin
            compare510(k, model_names[k], v, solver)
        end
    end
end
end
