# 작업 506b 습공기 터보 기계 (Compressor, Turbine, Fan, Positive-Displacement Compressor, Ejector (MA))를
# PC Simscape 정상 상태 탐침 (R2026a, daessc rtol 1e-9, Nuri 기본 습공기 표, 저장조 RH 0.5)과 비교한다.
# 기록: benchmarks/data/simscape_lib_fluid_systems_ma_*.csv (단위: p MPa, Phi·일률 kW (팬 일률은 W), case_args 공백 구분).
module TurbomachineryMoistAirBenchmark

using NuriNetwork
using Printf
using Test

include("turbomachinery_moist_air_fixtures.jl")
using .TurbomachineryMoistAirFixtures

# 상대 오차 한계. 측정 최대 (괄호)를 올림했다.
# 압축기: 기체 압축기와 같은 정확한 지도·효율 꼴 (예전 κ 꼴은 p_B 1.6e-4).
const MA_COMPRESSOR_LIMITS = (pressure=5e-11, temperature=1e-11, torque=5e-11) # (9.3e-12, 2.2e-12, 7.4e-12)
# 터빈·팬·용적형: 습도 보정 θ, 혼합 엔트로피 표, 공칭 습도로 정한 C가 Simscape와 같다.
const MA_TURBINE_LIMITS = (mass_flow=3e-14, torque=3e-14)                     # (7.6e-15, 7.0e-15)
const MA_FAN_LIMITS = (pressure=1e-12, temperature=5e-12, torque=3e-11)       # (2.7e-13, 1.2e-12, 8.7e-12)
const MA_DISPLACEMENT_LIMITS = (mass_flow=3e-8, torque=1e-9)                  # (8.0e-9, 3.0e-10)
# 이젝터: γ는 두 입구 흐름을 섞은 (T, x_w) 하나로 정하고 밀도는 흐름마다 자기 R_m을 쓴다.
# 2차 유량의 남은 차이는 r → 1 근처 g(1 − r) 꼴 차이로 본다 (PC 탐침에서도 1e-6~1e-5).
const MA_EJECTOR_LIMITS = (primary=1e-6, secondary=5e-5)                      # (3.0e-7, 1.5e-5)

relative_error(value, reference) = abs(value - reference) / max(abs(reference), 1e-300)

# CSV 행: 이름 → 문자열 값. case_args는 공백 구분 숫자.
function moist_air_rows(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_ma_$name.csv")
    header, lines... = readlines(path)
    keys = split(header, ',')
    return [Dict(zip(keys, split(line, ','))) for line in lines if !isempty(line)]
end

value(row, key) = parse(Float64, row[key])
case_arguments(row) = parse.(Float64, split(row["case_args"]))

@testset "506b. 습공기 터보 기계 Simscape 탐침" begin
    @testset "Compressor (MA)" begin
        worst = zeros(3)
        for row in moist_air_rows("compressor")
            speed_rpm, mass_flow = case_arguments(row)
            result = moist_air_flow_source_point(CompressorMA(), speed_rpm, mass_flow)
            errors = (relative_error(result.pressure_b_Pa, 1e6 * value(row, "B_p")),
                relative_error(result.temperature_b_K, value(row, "B_T")),
                relative_error(abs(result.torque_N_m), value(row, "torque")))
            worst .= max.(worst, collect(errors))
            @test errors[1] <= MA_COMPRESSOR_LIMITS.pressure
            @test errors[2] <= MA_COMPRESSOR_LIMITS.temperature
            @test errors[3] <= MA_COMPRESSOR_LIMITS.torque
        end
        @printf("TURBO_MA compressor p_B=%.3e T_B=%.3e tau=%.3e\n", worst...)
    end

    @testset "Turbine (MA)" begin
        worst = zeros(2)
        for row in moist_air_rows("turbine")
            speed_rpm, pressure_a, temperature_a = case_arguments(row)
            result = moist_air_pressure_point(TurbineMA(), speed_rpm, 1e6 * pressure_a, temperature_a, 101325.0)
            errors = (relative_error(result.mass_flow_kg_s, value(row, "mdot_A")),
                relative_error(abs(result.torque_N_m), value(row, "torque")))
            worst .= max.(worst, collect(errors))
            @test errors[1] <= MA_TURBINE_LIMITS.mass_flow
            @test errors[2] <= MA_TURBINE_LIMITS.torque
        end
        @printf("TURBO_MA turbine mdot=%.3e tau=%.3e\n", worst...)
    end

    @testset "Fan (MA)" begin
        worst = zeros(3)
        for row in moist_air_rows("fan")
            speed_rpm, mass_flow = case_arguments(row)
            result = moist_air_flow_source_point(FanMA(), speed_rpm, mass_flow)
            errors = (relative_error(result.pressure_b_Pa, 1e6 * value(row, "B_p")),
                relative_error(result.temperature_b_K, value(row, "B_T")),
                relative_error(abs(result.torque_N_m), value(row, "torque")))
            worst .= max.(worst, collect(errors))
            @test errors[1] <= MA_FAN_LIMITS.pressure
            @test errors[2] <= MA_FAN_LIMITS.temperature
            @test errors[3] <= MA_FAN_LIMITS.torque
        end
        @printf("TURBO_MA fan p_B=%.3e T_B=%.3e tau=%.3e\n", worst...)
    end

    @testset "Positive-Displacement Compressor (MA)" begin
        for (name, model) in (("pd_compressor_polytropic", :polytropic), ("pd_compressor_isentropic", :isentropic))
            worst = zeros(2)
            for row in moist_air_rows(name)
                speed_rpm, pressure_a, temperature_a, pressure_b = case_arguments(row)
                machine = PositiveDisplacementCompressorMA(; area_A_m2=1e-4, area_B_m2=1e-4, thermodynamic_model=model)
                result = moist_air_pressure_point(machine, speed_rpm, 1e6 * pressure_a, temperature_a, 1e6 * pressure_b)
                errors = (relative_error(result.mass_flow_kg_s, value(row, "mdot_A")),
                    relative_error(abs(result.torque_N_m), value(row, "torque")))
                worst .= max.(worst, collect(errors))
                @test errors[1] <= MA_DISPLACEMENT_LIMITS.mass_flow
                @test errors[2] <= MA_DISPLACEMENT_LIMITS.torque
            end
            @printf("TURBO_MA %s mdot=%.3e tau=%.3e\n", name, worst...)
        end
    end

    @testset "Ejector (MA)" begin
        worst = zeros(2)
        for row in moist_air_rows("ejector")
            pressure_a, pressure_s, pressure_b = case_arguments(row)
            result = moist_air_ejector_point(1e6 * pressure_a, 1e6 * pressure_s, 1e6 * pressure_b)
            errors = (relative_error(result.primary_kg_s, value(row, "mdot_A")),
                relative_error(result.secondary_kg_s, value(row, "mdot_S")))
            worst .= max.(worst, collect(errors))
            @test errors[1] <= MA_EJECTOR_LIMITS.primary
            @test errors[2] <= MA_EJECTOR_LIMITS.secondary
        end
        @printf("TURBO_MA ejector mdot_A=%.3e mdot_S=%.3e\n", worst...)
    end
end

end
