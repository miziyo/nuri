# 작업 509 T-Junction (IL)을 독립 기준해와 Simscape 탐침 기록 (PC R2026a, ode23t RelTol 1e-9)으로 검증한다.
module FluidJunctionsBenchmark

using NuriODE: BDF
using NuriSystem: simulate
using Printf
using Test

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

end
