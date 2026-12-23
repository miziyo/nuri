# 작업 507 E-NTU Heat Transfer, Specific Dissipation Heat Transfer를 PC Simscape 탐침 (R2026a, 2026-12-23)과 비교한다.
# 기록: benchmarks/data/simscape_lib_fluid_systems_hx_entu.csv (69행: 모든 유동 배열, 셸 1~4, 비대칭 면적·오염·벽 저항,
# 작은·음수 C, 표 방식 안·밖, 무작위 12행), simscape_lib_fluid_systems_hx_sd.csv (38행: 표 안·밖, 작은·음수 유량, 문턱).
# 회로망: 온도원 T1 → 열유량 센서 → 부품 → 온도원 T2. 센서 열유량을 기록된 Q_H1 [kW]와 비교한다.
module HeatExchangerHeatTransferBenchmark

using NuriNetwork
using NuriSystem
using Printf
using Test

# 상대 오차 한계. 측정 최대 (괄호)를 올림했다. 식은 탐침으로 맞춘 닫힌 꼴이라 기록 자릿수 (15자리)까지 맞는다.
const ENTU_LIMIT = 1e-12          # (2.8e-14)
const DISSIPATION_LIMIT = 1e-12   # (5.0e-15)

const FLOW_ARRANGEMENTS = (:parallel_counter, :shell_tube, :cross, :generic)
const CROSS_ARRANGEMENTS = (:mixed_mixed, :unmixed_unmixed, :mixed_unmixed, :unmixed_mixed)

function csv_rows(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_$name.csv")
    header, lines... = readlines(path)
    keys = Symbol.(split(header, ','))
    return [NamedTuple{Tuple(keys)}(Tuple(parse.(Float64, split(line, ',')))) for line in lines if !isempty(line)]
end

function network_heat_flow_kW(component, hot_temperature_K, cold_temperature_K, inputs)
    network = PhysicalNetwork()
    add_component!(network, "hot", TemperatureSource(; temperature_K=hot_temperature_K), "a")
    add_component!(network, "flow", HeatFlowRateSensor(), "a", "b")
    add_component!(network, "exchanger", component, "b", "c")
    add_component!(network, "cold", TemperatureSource(; temperature_K=cold_temperature_K), "c")
    block = NetworkBlock(network)
    outputs = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(outputs, block, Float64[], inputs, 0.0)
    return outputs[1] / 1000
end

relative_error(value, reference) = abs(value - reference) / max(abs(reference), 1e-12)

@testset "507. 열교환기 열전달 Simscape 탐침" begin
    @testset "E-NTU Heat Transfer" begin
        worst = 0.0
        for row in csv_rows("hx_entu")
            component = ENTUHeatTransfer(; flow_arrangement=FLOW_ARRANGEMENTS[Int(row.arrangement)],
                cross_flow_arrangement=CROSS_ARRANGEMENTS[Int(row.cross_type)], shell_passes=Int(row.shell_num),
                area_1_m2=row.A1, area_2_m2=row.A2, fouling_1_m2K_W=row.F1, fouling_2_m2K_W=row.F2,
                wall_resistance_K_W=row.R_wall, minimum_coefficient_1_W_m2K=row.hmin1,
                minimum_coefficient_2_W_m2K=row.hmin2)
            heat_flow = network_heat_flow_kW(component, row.in_T1, row.in_T2,
                [row.in_u1, row.in_u2, row.in_u3, row.in_u4])
            error = relative_error(heat_flow, row.Q_H1_kW)
            worst = max(worst, error)
            @test error <= ENTU_LIMIT
        end
        @printf("HX entu Q=%.3e\n", worst)
    end

    @testset "Specific Dissipation Heat Transfer" begin
        worst = 0.0
        for row in csv_rows("hx_sd")
            component = SpecificDissipationHeatTransfer(; threshold_mass_flow_kg_s=row.mdot_threshold)
            heat_flow = network_heat_flow_kW(component, row.in_T1, row.in_T2,
                [row.in_u1, row.in_u2, row.in_u3, row.in_u4])
            error = relative_error(heat_flow, row.Q_kW)
            worst = max(worst, error)
            @test error <= DISSIPATION_LIMIT
        end
        @printf("HX specific_dissipation Q=%.3e\n", worst)
    end
end

end
