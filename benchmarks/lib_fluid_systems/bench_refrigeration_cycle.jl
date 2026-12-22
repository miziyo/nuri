# 513a MATLAB R2026a의 정격 초기화. 열교환기 냉매측 네 비엔탈피, 외부 기체측
# 질량 유량과 정적 비엔탈피 차를 이용한 정격 열량·동력·유량을 상대 1e-7 이내로 대조한다.
module RefrigerationCycleComparison
using Test
using NuriCore: load_case, run_case
using NuriNetwork: SystemLevelRefrigerationCycle2P
using NuriSystem

function compare(k, solver)
    file = "simscape_lib_fluid_systems_refrigeration_cycle_$(lpad(k, 2, '0')).csv"
    lines = readlines(joinpath(dirname(@__DIR__), "data", file))
    row = parse.(Float64, split(only(lines[2:end]), ','))
    @test length(row) == 21
    @test all(isfinite, row)
    cooling, cop, mechanical, high, low, subcooling, superheat = row[1:7]
    cycle = SystemLevelRefrigerationCycle2P(; cooling_W=cooling, cooling_cop=cop,
        mechanical_efficiency=mechanical, condenser_Pa=high, evaporator_Pa=low,
        subcooling_K=subcooling, superheat_K=superheat)
    enthalpy_error = maximum(abs, (collect(cycle.enthalpies_J_kg) .- row[8:11]) ./ row[8:11])
    @test enthalpy_error < 1e-7

    # 기체측 정격 상태로 두 열량을 독립 산출한다. 축동력은 기계 손실을 포함한다.
    condenser = row[12] * (row[14] - row[13])
    evaporator = row[15] * (row[16] - row[17])
    shaft = (condenser - evaporator) / mechanical
    flow = evaporator / (row[8] - row[11])
    reference = [condenser, evaporator, shaft, flow]
    @test minimum(reference) > 0
    @test abs(flow * (row[9] - row[10]) / condenser - 1) < 1e-7

    example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems",
        "system_level_refrigeration_cycle_2p.toml")
    case = load_case(example)
    net = only(case.params["block"])
    net["linear_solver"] = solver
    part = last(net["component"])
    part["Q_evap_nominal"] = cooling
    part["COP_nominal"] = cop
    part["comp_eta_m"] = mechanical
    part["p_cond_nominal"] = high
    part["p_evap_nominal"] = low
    part["delta_T_sub_nominal"] = subcooling
    part["delta_T_sup_nominal"] = superheat
    result = run_case(case)
    outputs = result.outputs["net"]
    @test size(outputs) == (4, 101)
    rating_error = maximum(abs, (outputs .- reference) ./ reference)
    @test rating_error < 1e-7
    # 정격값과 시각 0의 과도 포트 출력을 혼동하지 않도록 차이를 따로 출력한다.
    initial_gap = (outputs[1:3, 1] - row[18:20]) ./ row[18:20]
    println("CYCLE $solver $k enthalpy=$enthalpy_error rating=$rating_error initial_gap=$initial_gap")
end

@testset "513a 정격 냉동사이클과 Simscape 초기 조건" begin
    for k in 1:5, solver in ("dense", "sparse")
        compare(k, solver)
    end
end
end
