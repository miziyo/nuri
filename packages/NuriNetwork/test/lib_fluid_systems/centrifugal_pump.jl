# 작업 503e: 원심 펌프 (IL, TL)의 곡선 식 (Simscape 탐침 기록 재현), 매개변수 검사, 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "centrifugal_pump_fixtures.jl"))
using .CentrifugalPumpFixtures

# 탐침 경우마다 곡선 매개변수 (benchmarks/matlab/simscape_lib_fluid_systems_centrifugal_pump_probe.m과 같다).
const PUMP_PROBE_CASES = (
    IL_nominal_water=(; parameterization=:analytical),
    IL_nominal_oil=(; parameterization=:analytical),
    IL_nominal_ratio=(; parameterization=:analytical, diameter_ratio=1.1),
    IL_nominal_scan=(; parameterization=:analytical),
    IL_nominal_other=(; parameterization=:analytical, nominal_flow_m3_s=30e-3 / 60, nominal_head_m=45,
        nominal_power_W=600, shutoff_head_m=55, maximum_flow_m3_s=90e-3 / 60, threshold_fraction=0.05),
    IL_table1D_water=(; parameterization=:table_1d),
    IL_table1D_oil=(; parameterization=:table_1d),
    IL_table1D_scan=(; parameterization=:table_1d),
    IL_table1D_ratio=(; parameterization=:table_1d, diameter_ratio=1.1),
    IL_table2D_water=(; parameterization=:table_2d),
    IL_table2D_oil=(; parameterization=:table_2d),
    IL_table2D_scan=(; parameterization=:table_2d),
    IL_table2D_speed=(; parameterization=:table_2d),
    IL_table2D_ratio=(; parameterization=:table_2d, diameter_ratio=1.1),
    IL_table2D_negative=(; parameterization=:table_2d, orientation=:negative),
    IL_table2D_uneven=(; parameterization=:table_2d, speeds_rad_s=[2450, 2600, 3150, 3500] .* (2π / 60)),
    TL_nominal=(; parameterization=:analytical),
    TL_table1D=(; parameterization=:table_1d),
    TL_table2D=(; parameterization=:table_2d),
)

@testset "503e. 원심 펌프 (IL, TL)" begin
    @testset "1. Simscape 탐침 기록 재현 (Δp, τ)" begin
        for name in keys(PUMP_PROBE_CASES)
            path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_centrifugal_pump_probe_$name.csv")
            lines = readlines(path)
            header = split(lines[1], ',')
            column(label) = findfirst(==(label), header)
            curve = centrifugal_pump_curve(; getproperty(PUMP_PROBE_CASES, name)...)
            worst = 0.0
            for line in lines[2:end]
                values = parse.(Float64, split(line, ','))
                density = values[column("rho_A_[kg/m^3]")]
                mass_flow = values[column("mdot_A_[kg/s]")]
                speed = values[column("omega_[rad/s]")]
                sign = curve.orientation_sign
                pressure, torque = centrifugal_pump_pressure_torque(curve, mass_flow / density, sign * speed, density)
                torque *= sign
                recorded_pressure = values[column("p_diff_[Pa]")]
                recorded_torque = values[column("torque_[N*m]")]
                worst = max(worst, abs(pressure - recorded_pressure) / max(abs(recorded_pressure), 1.0))
                worst = max(worst, abs(torque - recorded_torque) / max(abs(recorded_torque), 1e-3))
            end
            @test worst < 1e-11
        end
    end
    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError CentrifugalPumpIL(; parameterization=:table_3d)
        @test_throws ArgumentError CentrifugalPumpIL(; shutoff_head_m=30)
        @test_throws ArgumentError CentrifugalPumpIL(; maximum_flow_m3_s=1e-4)
        @test_throws ArgumentError CentrifugalPumpIL(; diameter_ratio=0)
        @test_throws ArgumentError CentrifugalPumpIL(; orientation=:up)
        @test_throws ArgumentError CentrifugalPumpIL(; parameterization=:table_1d, flows_m3_s=[2e-4, 1e-4])
        @test_throws ArgumentError CentrifugalPumpIL(; parameterization=:table_2d, heads_m=ones(2, 2))
        @test_throws ArgumentError CentrifugalPumpTL(; area_m2=0)
        curve = CentrifugalPumpIL().curve
        @test curve.reference_speed_rad_s ≈ 1770 * 2π / 60
        @test CentrifugalPumpIL(; parameterization=:table_1d).curve.reference_speed_rad_s ≈ 3500 * 2π / 60
        # 해석 곡선은 정격점에서 H_n, P_n을 지난다 (ω = ω_r에서 ω_s ≈ ω_r).
        head, power = NuriNetwork.centrifugal_analytical_head_power(curve, curve.nominal_flow_m3_s)
        @test head ≈ 40
        @test power ≈ 850
    end
    @testset "3. 기준해 대조" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for name in ("C1", "C2", "C4")
            result = simulate(build_centrifugal_pump_system(name), method; t_end=CENTRIFUGAL_PUMP_END_S,
                n_steps=CENTRIFUGAL_PUMP_STEPS)
            reference = centrifugal_pump_reference(name)
            @test centrifugal_pump_relative_error(result.outputs["net"], reference.outputs) < 2e-8
        end
    end
end
