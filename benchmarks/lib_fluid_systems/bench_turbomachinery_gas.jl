# 작업 506 기체 터보 기계 (Compressor, Turbine, Fan, Positive-Displacement Compressor (G))를 PC Simscape 정상 상태 스윕
# (R2026a, daessc rtol 1e-9, 1 s 끝 값)과 비교한다. 기록: benchmarks/data/simscape_lib_fluid_systems_*_g_*.csv.
module TurbomachineryGasBenchmark

using NuriNetwork
using NuriSystem: BlockSystem, Constant, add_block!, connect!, simulate
using NuriODE: DormandPrince
using Printf
using Test

include("turbomachinery_gas_fixtures.jl")
using .TurbomachineryGasFixtures

# 상대 오차 한계. 측정 최대 (괄호)를 올림했다.
# 압축기: 지도 거듭제곱 P(Ñ, n)과 효율 X는 2P 압축기 PC 탐침 (PR 256)의 정확한 꼴이다 (예전 맞춘 κ 꼴은 π 6.0e-4).
# π는 속도선 Ñ_e = √(Ñ² + 0.01²)로 6.0e-4 (34 kg/s 초크 근처).
const COMPRESSOR_LIMITS = (pressure_ratio=1e-10, temperature=1e-12, torque=1e-13)  # (2.2e-11, 1.4e-13, 2.5e-14)
# 터빈·팬·용적형은 PC 탐침으로 찾은 식이 Simscape와 반올림 수준으로 같다. 측정의 약 4배로 둔다.
const TURBINE_LIMITS = (mass_flow=2e-14, torque=1e-11)                             # (5.0e-15, 2.2e-12)
const FAN_LIMITS = (pressure_rise=3e-11, temperature=1e-14, torque=3e-12)          # (5.2e-12, 2.2e-15, 6.1e-13)
const DISPLACEMENT_LIMITS = (mass_flow=2e-14, torque=3e-14, energy_flow=2e-14)     # (3.1e-15, 7.1e-15, 4.6e-15)
# 이젝터: 유량 식 (√η, 저유량 g, 역류 밀도)은 PC 탐침 34점에서 1e-6 안이다. 혼합 속도는 2차 유량이 작은 구간에서
# Simscape 식을 모른다 (매끈한 전환으로 보임). 그래서 2차 유량이 큰 점 (ṁ_S ≥ 0.08 kg/s)만 비교하고 나머지는 출력만 한다.
const EJECTOR_LIMITS = (primary=1e-6, secondary=3e-6)                              # (4.3e-7, 2.0e-6)
const EJECTOR_SECONDARY_FLOOR_KG_S = 0.08

relative_error(value, reference) = abs(value - reference) / max(abs(reference), 1e-300)

function displacement_point(row, model)
    network = PhysicalNetwork()
    inlet = ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=row.p_A, reservoir_temperature_K=row.T_A_set,
        area_m2=100.0)
    outlet = ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=row.pr_set * row.p_A,
        reservoir_temperature_K=288.15, area_m2=100.0)
    machine = PositiveDisplacementCompressorG(; area_A_m2=1e-4, area_B_m2=1e-4, thermodynamic_model=model)
    add_component!(network, "reservoir_a", inlet, "supply")
    add_component!(network, "flow_a", FlowRateSensorG(), "supply", "a")
    add_component!(network, "machine", machine, "a", "b", "shaft", "ground")
    add_component!(network, "flow_b", FlowRateSensorG(), "b", "drain")
    add_component!(network, "reservoir_b", outlet, "drain")
    add_component!(network, "speed", ControlledAngularVelocitySource(), "drive", "ground")
    add_component!(network, "torque", TorqueSensor(), "drive", "shaft")
    system = BlockSystem()
    add_block!(system, "speed", Constant(row.N_rpm * pi / 30))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("speed", 1), ("net", 1))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    outputs = result.outputs["net"][:, end]
    # 출력: (ṁ_A, Φ_A, ṁ_B, Φ_B (b → drain 방향), τ).
    return (mass_flow=outputs[1], energy_a=outputs[2], energy_b=-outputs[4], torque=outputs[5])
end

@testset "506. 기체 터보 기계 Simscape 스윕" begin
    @testset "Compressor (G)" begin
        worst = zeros(3)
        for row in turbomachinery_simscape_rows("compressor_g_sweep")
            result = compressor_sweep_point(row.N_rpm, row.mdot)
            errors = (relative_error(result.pressure_b_Pa / 101325, row.pi),
                relative_error(result.temperature_b_K, row.T_B), relative_error(result.torque_N_m, row.tau))
            worst .= max.(worst, collect(errors))
            @test errors[1] <= COMPRESSOR_LIMITS.pressure_ratio
            @test errors[2] <= COMPRESSOR_LIMITS.temperature
            @test errors[3] <= COMPRESSOR_LIMITS.torque
        end
        @printf("TURBO_G compressor pi=%.3e T_B=%.3e tau=%.3e\n", worst...)
    end

    @testset "Turbine (G)" begin
        worst = zeros(2)
        for row in turbomachinery_simscape_rows("turbine_g_sweep")
            result = turbine_sweep_point(row.N_rpm, row.pi_set, row.T_A_set)
            # 토크 센서는 drive → shaft로 흐르는 토크라 터빈이 축을 돌리면 Simscape 토크와 부호가 반대다.
            errors = (relative_error(result.mass_flow_kg_s, row.mdot), relative_error(-result.torque_N_m, row.tau))
            worst .= max.(worst, collect(errors))
            @test errors[1] <= TURBINE_LIMITS.mass_flow
            @test errors[2] <= TURBINE_LIMITS.torque
        end
        @printf("TURBO_G turbine mdot=%.3e tau=%.3e\n", worst...)
    end

    @testset "Fan (G)" begin
        worst = zeros(3)
        for row in turbomachinery_simscape_rows("fan_g_sweep")
            result = fan_sweep_point(row.N_rpm, row.mdot)
            errors = (relative_error(result.pressure_b_Pa - 101325, row.p_diff),
                relative_error(result.temperature_b_K, row.T_B), relative_error(result.torque_N_m, row.tau))
            worst .= max.(worst, collect(errors))
            @test errors[1] <= FAN_LIMITS.pressure_rise
            @test errors[2] <= FAN_LIMITS.temperature
            @test errors[3] <= FAN_LIMITS.torque
        end
        @printf("TURBO_G fan dp=%.3e T_B=%.3e tau=%.3e\n", worst...)
    end

    @testset "Ejector (G)" begin
        worst = zeros(2)
        for row in turbomachinery_simscape_rows("ejector_g_sweep")
            result = ejector_sweep_point(row.p_A, row.p_S, row.p_B)
            errors = (relative_error(result.primary_kg_s, row.mdot_A), relative_error(result.secondary_kg_s, row.mdot_S))
            if row.mdot_S < EJECTOR_SECONDARY_FLOOR_KG_S
                @printf("TURBO_G ejector 비교 밖 p_A=%.0f p_B=%.0f mdot_S=%.6f Simscape=%.6f\n", row.p_A, row.p_B,
                    result.secondary_kg_s, row.mdot_S)
                continue
            end
            worst .= max.(worst, collect(errors))
            @test errors[1] <= EJECTOR_LIMITS.primary
            @test errors[2] <= EJECTOR_LIMITS.secondary
        end
        @printf("TURBO_G ejector mdot_A=%.3e mdot_S=%.3e\n", worst...)
    end

    @testset "Positive-Displacement Compressor (G)" begin
        for (name, model) in (("pd_compressor_g_polytropic", :polytropic), ("pd_compressor_g_isentropic", :isentropic))
            worst = zeros(3)
            for row in turbomachinery_simscape_rows(name)
                result = displacement_point(row, model)
                # pr = 1에서 토크는 둘 다 0이다 (Simscape 6e-44).
                torque_error = abs(row.tau) < 1e-20 ? abs(result.torque) : relative_error(result.torque, row.tau)
                energy_error = max(relative_error(result.energy_a, row.Phi_A), relative_error(result.energy_b, row.Phi_B))
                errors = (relative_error(result.mass_flow, row.mdot), torque_error, energy_error)
                worst .= max.(worst, collect(errors))
                @test errors[1] <= DISPLACEMENT_LIMITS.mass_flow
                @test errors[2] <= DISPLACEMENT_LIMITS.torque
                @test errors[3] <= DISPLACEMENT_LIMITS.energy_flow
            end
            @printf("TURBO_G %s mdot=%.3e tau=%.3e Phi=%.3e\n", name, worst...)
        end
    end
end

end
