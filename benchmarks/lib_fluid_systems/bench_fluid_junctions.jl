# 작업 509 접합부 (T-Junction IL·TL·MA, Y-Junction IL, Cross-Junction IL)를 독립 기준해와 Simscape 탐침 기록 (PC R2026a, ode23t RelTol 1e-9)으로 검증한다.
module FluidJunctionsBenchmark

using NuriODE: BDF
using NuriSystem: simulate
using Printf
using Test
using NuriNetwork: TJunctionTL, TJunctionMA, YJunctionIL, CrossJunctionIL

include("fluid_junctions_fixtures.jl")
using .FluidJunctionsFixtures

# 정상 점의 상대 오차 = max(|Δp_A − Δp_A*|, |Δp_B − Δp_B*|)/max(|Δp_A*|, |Δp_B*|).
# 한계는 측정값 (2026-12-23)의 4배를 유효 숫자 1개로 올린 값이다. 난류 (1 kg/s)와 층류 (0.01 kg/s)를 따로 둔다.
# 층류 점은 Δp가 1e-3 Pa 정도라 Simscape 절대 허용 오차 (압력 MPa의 1e-12)와 기록 자릿수가 오차를 정한다.
const SIMSCAPE_LIMITS = (
    custom=(turbulent=6e-11, laminar=4e-7),
    crane=(turbulent=7e-11, laminar=4e-7),
    constant=(turbulent=2e-8, laminar=2e-3))
# 측정값: custom 1.3e-11, 8.4e-8; crane 1.6e-11, 8.4e-8; constant 4.2e-9, 3.6e-4 (상수 계수 층류 점은 Δp ≈ 1e-3 Pa).
# 독립 기준해 (사용자, Crane) 측정 3.9e-9: 층류 점의 Newton 절대 허용 오차 (1e-13) 수준이다.
const REFERENCE_LIMIT = 2e-8
# 계단 (t = 0.5 s) 뒤 0.49–0.52 s의 Δp_A 오차를 계단 직후 크기 33.6 Pa로 나눈 값의 한계. t = 0.5 s 점 하나는
# 계단 앞뒤 값이 섞여 기록되므로 뺀다.
# 측정값 8.7e-6.
const STEP_LIMIT = 4e-5

function steady_drops(junction, flow_a, flow_b)
    system = build_junction_system(junction, flow_a, flow_b)
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.05, n_steps=2)
    return result.outputs["net"][:, end]
end

relative_drop_error(drops, expected) = maximum(abs.(drops .- expected)) / maximum(abs.(expected))

@testset "509. T-Junction (IL)" begin
    for model in (:custom, :crane, :constant)
        probe = read_junction_probe("t_il_$(model)")
        if isnothing(probe)
            println("FLUID_JUNCTIONS $model simscape=없음")
            continue
        end
        header, rows = probe
        column(name) = findfirst(==(name), header)
        junction = junction_probe_component(model)
        worst = Dict(:turbulent => 0.0, :laminar => 0.0)
        worst_reference = 0.0
        for row in rows
            value(name) = parse(Float64, row[column(name)])
            mode = String(row[column("mode")])
            pressure_c = value("C__p_MPa") * 1e6
            expected = (value("A__p_MPa") * 1e6 - pressure_c, value("B__p_MPa") * 1e6 - pressure_c)
            drops = steady_drops(junction, value("mdot_A_in_kg_s"), value("mdot_B_in_kg_s"))
            regime = value("mdot_total_kg_s") > 0.5 ? :turbulent : :laminar
            worst[regime] = max(worst[regime], relative_drop_error(drops, expected))
            if model !== :constant
                flows = (value("mdot_A_kg_s"), value("mdot_B_kg_s"), value("mdot_C_kg_s"))
                reference = junction_reference_drops(model, mode, flows)
                worst_reference = max(worst_reference, relative_drop_error(drops, reference))
            end
        end
        limits = getproperty(SIMSCAPE_LIMITS, model)
        @printf("FLUID_JUNCTIONS %s simscape turbulent=%.3e laminar=%.3e reference=%.3e\n",
            model, worst[:turbulent], worst[:laminar], worst_reference)
        @test worst[:turbulent] <= limits.turbulent
        @test worst[:laminar] <= limits.laminar
        @test worst_reference <= REFERENCE_LIMIT
    end

    probe = read_junction_probe("t_il_step")
    if !isnothing(probe)
        header, rows = probe
        step_column(name) = findfirst(==(name), header)
        junction = junction_probe_component(:custom)
        result = simulate(junction_step_system(junction),
            BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12, maximum_step_s=1e-5); t_end=0.52, n_steps=52000)
        worst = 0.0
        for row in rows
            value(name) = parse(Float64, row[step_column(name)])
            time_s = value("t_s")
            if abs(time_s - 0.5) < 1e-9
                continue
            end
            index = argmin(abs.(result.t .- time_s))
            expected = (value("A__p_MPa") - value("C__p_MPa")) * 1e6
            worst = max(worst, abs(result.outputs["net"][1, index] - expected) / 33.6)
        end
        @printf("FLUID_JUNCTIONS step simscape=%.3e\n", worst)
        @test worst <= STEP_LIMIT
    end
end

# 509b T-Junction (TL), 사용자 계수. 탐침은 Nuri 물 표 (공기 0)를 Simscape 물성 블록에 넣었다.
# 오차: 압력은 |Δp_X − Δp_X*| [Pa] (X = A, B, C 기준), 온도는 |T_X − T_X*| [K].
# 측정값 (2026-12-23): 압력 1.2e-2 Pa (합류 모드만, 손실 Δp ≈ 2.5–40 Pa, 분기 모드는 1e-6 Pa), 온도 2.3e-9 K.
# 합류 모드의 압력 차이 원인은 아직 모른다 (밀도 평균 방식 후보 4가지 모두 같은 크기, docs/tasks/509 참고).
const TL_PRESSURE_LIMIT_PA = 5e-2
const TL_TEMPERATURE_LIMIT_K = 1e-8

@testset "509b. T-Junction (TL)" begin
    probe = read_junction_probe("t_tl_custom_nuri"; task="509b")
    if isnothing(probe)
        println("FLUID_JUNCTIONS tl simscape=없음")
    else
        header, rows = probe
        tl_column(name) = findfirst(==(name), header)
        water = junction_water()
        junction = TJunctionTL(; area_main_m2=JUNCTION_AREA_MAIN_M2, area_branch_m2=JUNCTION_AREA_BRANCH_M2,
            loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
        worst_pressure = 0.0
        worst_temperature = 0.0
        for row in rows
            value(name) = parse(Float64, row[tl_column(name)])
            system = build_junction_system_tl(junction, water, value("mdot_A_in_kg_s"), value("mdot_B_in_kg_s"))
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.05, n_steps=2)
            y = result.outputs["net"][:, end]
            p_c = value("C__p_MPa") * 1e6
            worst_pressure = max(worst_pressure, abs(y[1] - y[5] - (value("A__p_MPa") * 1e6 - p_c)),
                abs(y[3] - y[5] - (value("B__p_MPa") * 1e6 - p_c)))
            worst_temperature = max(worst_temperature, abs(y[2] - value("A__T_K")), abs(y[4] - value("B__T_K")),
                abs(y[6] - value("C__T_K")))
        end
        @printf("FLUID_JUNCTIONS tl simscape p=%.3e Pa T=%.3e K\n", worst_pressure, worst_temperature)
        @test worst_pressure <= TL_PRESSURE_LIMIT_PA
        @test worst_temperature <= TL_TEMPERATURE_LIMIT_K
    end
end

# 509b T-Junction (MA), 사용자 계수. 탐침은 Nuri 습공기 표. 오차는 상대 Δp 오차 (IL과 같은 정의)와 |T_X − T_X*| [K].
# 측정값 (2026-12-23): 0.2 kg/s (진단 기록) 압력 7.8e-4, 온도 0.042 K; 1 kg/s 압력 1.6e-2, 온도 1.05 K.
# 두 차이 모두 유량의 제곱에 비례한다. 압력은 ρ̄ 정의 (흐름이 클 때 운동 에너지·압축성 항 추정), 온도는 포트 운동
# 에너지 관례 차이로 보이며 아직 원인을 모른다 (docs/tasks/509 참고).
const MA_LIMITS = (slow=(pressure=3e-3, temperature_K=0.2), fast=(pressure=7e-2, temperature_K=4.0))

function ma_probe_errors(rows, column, junction)
    worst = Dict{Symbol, Vector{Float64}}()
    for row in rows
        value(name) = parse(Float64, row[column(name)])
        mixed = row[1] != "same"
        temperatures = mixed ? (320.0, 300.0, 310.0) : (310.0, 310.0, 310.0)
        humidities = mixed ? (0.01, 0.005, 0.008) : (0.008, 0.008, 0.008)
        system = build_junction_system_ma(junction, temperatures, humidities, value("mdot_A_in_kg_s"),
            value("mdot_B_in_kg_s"))
        result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=0.05, n_steps=2)
        y = result.outputs["net"][:, end]
        p_c = value("C__p_MPa") * 1e6
        drops = ((value("A__p_MPa") * 1e6 - p_c), (value("B__p_MPa") * 1e6 - p_c))
        pressure = max(abs(y[1] - y[5] - drops[1]), abs(y[3] - y[5] - drops[2])) / maximum(abs.(drops))
        temperature = maximum(abs.(y[[2, 4, 6]] .- (value("A__T_K"), value("B__T_K"), value("C__T_K"))))
        key = value("mdot_total_kg_s") < 0.5 ? :slow : :fast
        worst[key] = max.(get(worst, key, [0.0, 0.0]), [pressure, temperature])
    end
    return worst
end

@testset "509b. T-Junction (MA)" begin
    junction = TJunctionMA(; area_main_m2=JUNCTION_AREA_MAIN_M2, area_branch_m2=JUNCTION_AREA_BRANCH_M2,
        loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
    for name in ("t_ma_custom_nuri", "t_ma_diag")
        probe = read_junction_probe(name; task="509b")
        if isnothing(probe)
            println("FLUID_JUNCTIONS $name simscape=없음")
            continue
        end
        header, rows = probe
        ma_column(column_name) = findfirst(==(column_name), header)
        worst = ma_probe_errors(rows, ma_column, junction)
        for key in sort(collect(keys(worst)))
            @printf("FLUID_JUNCTIONS %s %s simscape p=%.3e T=%.3e K\n", name, key, worst[key]...)
            @test worst[key][1] <= MA_LIMITS[key].pressure
            @test worst[key][2] <= MA_LIMITS[key].temperature_K
        end
    end
end

# 509c Y-Junction (IL), Idelchik. 상대 오차는 IL T-Junction과 같은 정의다.
# 측정값 (2026-12-23): 넓은 기록 (45°·60°, 비 0.1–0.9) 6.5e-6, 촘촘한 기록 (0.02 간격) 1.8e-5, 매끄럽게 하기 0/0.01/0.1 8.2e-6.
# 남는 차이는 비 0.22–0.3 (포화 바로 안)에 몰린다 (늘임 식이 근사).
const Y_LIMIT = 8e-5

@testset "509c. Y-Junction (IL)" begin
    for (name, task) in (("y_il_sweep", "509"), ("y_il_fine", "509c"), ("y_il_smoothing", "509c"))
        probe = read_junction_probe(name; task)
        if isnothing(probe)
            println("FLUID_JUNCTIONS $name simscape=없음")
            continue
        end
        header, rows = probe
        y_column(column_name) = findfirst(==(column_name), header)
        worst = 0.0
        for row in rows
            value(column_name) = parse(Float64, row[y_column(column_name)])
            smoothing = isnothing(y_column("smoothing_factor_1")) ? 0.01 : value("smoothing_factor_1")
            junction = YJunctionIL(; area_main_m2=JUNCTION_AREA_MAIN_M2, area_branch_m2=JUNCTION_AREA_BRANCH_M2,
                angle_deg=value("angle_deg"), smoothing_factor=smoothing)
            drops = steady_drops(junction, value("mdot_A_in_kg_s"), value("mdot_B_in_kg_s"))
            p_c = value("C__p_MPa") * 1e6
            expected = [value("A__p_MPa") * 1e6 - p_c, value("B__p_MPa") * 1e6 - p_c]
            worst = max(worst, relative_drop_error(drops, expected))
        end
        @printf("FLUID_JUNCTIONS %s simscape=%.3e\n", name, worst)
        @test worst <= Y_LIMIT
    end
end

# Cross-Junction (IL) Custom 꼴: 14 모드 22점 (모드마다 다른 계수, A, B, C 유량 강제, D 대기압).
# 오차 = max |Δp − Δp*| / max |Δp*|. 측정값 4.7e-11 (2026-12-23), 한계는 4배를 올린 값.
const CROSS_LIMIT = 2e-10

@testset "509c. Cross-Junction (IL)" begin
    probe = read_junction_probe("cross_il_custom"; task="509c")
    if isnothing(probe)
        println("FLUID_JUNCTIONS cross_il_custom simscape=없음")
    else
        header, rows = probe
        cross_column(column_name) = findfirst(==(column_name), header)
        junction = CrossJunctionIL(; CROSS_JUNCTION_PROBE_KEYWORDS...)
        worst = 0.0
        for row in rows
            value(column_name) = parse(Float64, row[cross_column(column_name)])
            system = build_cross_junction_system(junction,
                (value("mdot_A_in_kg_s"), value("mdot_B_in_kg_s"), value("mdot_C_in_kg_s")))
            drops = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.05,
                n_steps=2).outputs["net"][:, end]
            p_d = value("D__p_MPa") * 1e6
            expected = [value("$(port)__p_MPa") * 1e6 - p_d for port in ("A", "B", "C")]
            worst = max(worst, relative_drop_error(drops, expected))
        end
        @printf("FLUID_JUNCTIONS cross_il_custom simscape=%.3e\n", worst)
        @test worst <= CROSS_LIMIT
    end
end

# Cross-Junction (IL) Idelchik 꼴: C 공통 (저장조), A, B, D 유량 강제. 모임·나뉨 각 21점 (가지 비, B/D 비).
# 측정값 4.4e-6 (2026-12-23, 작은 가지 유량 점의 ṁ_th 영향). 한계는 측정값의 4배를 올린 값.
const CROSS_IDELCHIK_LIMIT = 2e-5

@testset "509c. Cross-Junction (IL) Idelchik" begin
    probe = read_junction_probe("cross_il_idelchik"; task="509c")
    if isnothing(probe)
        println("FLUID_JUNCTIONS cross_il_idelchik simscape=없음")
    else
        header, rows = probe
        idelchik_column(column_name) = findfirst(==(column_name), header)
        junction = CrossJunctionIL(; area_main_m2=0.01, area_side_m2=0.004, loss_model=:idelchik)
        worst = 0.0
        for row in rows
            value(column_name) = parse(Float64, row[idelchik_column(column_name)])
            system = build_cross_junction_system(junction,
                (value("mdot_A_in_kg_s"), value("mdot_B_in_kg_s"), value("mdot_D_in_kg_s")); reservoir_port=3)
            drops = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.05,
                n_steps=2).outputs["net"][:, end]
            p_c = value("C__p_MPa") * 1e6
            expected = [value("$(port)__p_MPa") * 1e6 - p_c for port in ("A", "B", "D")]
            worst = max(worst, relative_drop_error(drops, expected))
        end
        @printf("FLUID_JUNCTIONS cross_il_idelchik simscape=%.3e\n", worst)
        @test worst <= CROSS_IDELCHIK_LIMIT
    end
end

end
