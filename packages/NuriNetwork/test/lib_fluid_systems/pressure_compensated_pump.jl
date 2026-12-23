# 작업 503g: 압력 보상 펌프 (IL)의 용량·유량·토크 식 (Simscape 탐침 기록 재현), 매개변수 검사, 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "pressure_compensated_pump_fixtures.jl"))
using .PressureCompensatedPumpFixtures

# 탐침 경우마다 펌프 매개변수 (benchmarks/matlab/simscape_lib_fluid_systems_pressure_compensated_pump_probe.m과 같다).
const COMPENSATED_PROBE_CASES = (
    control=(;),
    control_sharp=(smoothing_factor=0,),
    loss_analytical=(;),
    other=PRESSURE_COMPENSATED_PUMP.P2,
    loss_other=PRESSURE_COMPENSATED_PUMP.P2,
    loss_table_efficiency=(loss_model=:tabulated_efficiency,),
    loss_table_efficiency_minimum=(loss_model=:tabulated_efficiency, minimum_displacement_m3_rad=2e-6 / (2π)),
    loss_table_loss=(loss_model=:tabulated_loss,),
)

@testset "503g. 압력 보상 펌프 (IL)" begin
    @testset "1. Simscape 탐침 기록 재현 (D, ṁ, τ)" begin
        for name in keys(COMPENSATED_PROBE_CASES)
            lines = readlines(joinpath(REPO, "benchmarks", "data",
                "simscape_lib_fluid_systems_pressure_compensated_pump_probe_$name.csv"))
            header = split(lines[1], ',')
            rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
            column(label) = [row[findfirst(==(label), header)] for row in rows]
            pump = PressureCompensatedPumpIL(; getproperty(COMPENSATED_PROBE_CASES, name)...)
            control = column("X_p_[Pa]") .- column("Y_p_[Pa]")
            displacement = pressure_compensated_displacement.(Ref(pump), control) .* (2π * 1e6)
            recorded_displacement = column("pump_D_[cm^3/rev]")
            @test maximum(abs.(displacement .- recorded_displacement) ./ recorded_displacement) < 1e-11
            density = (column("pump_rho_A_[kg/m^3]") .+ column("pump_rho_B_[kg/m^3]")) ./ 2
            results = pressure_compensated_flows.(Ref(pump), density, column("B_p_[Pa]") .- column("A_p_[Pa]"),
                column("R_w_[rad/s]") .- column("C_w_[rad/s]"), control)
            flow = column("pump_mdot_A_[kg/s]")
            torque = column("pump_torque_[N*m]")
            @test maximum(abs.(first.(results) .- flow) ./ max.(abs.(flow), 1e-6)) < 1e-10
            # 아주 작은 토크 (1e-6 N·m 근처)에서 상대 3e-8까지 남는다.
            @test maximum(abs.(last.(results) .- torque) ./ max.(abs.(torque), 1e-6)) < 1e-7
        end
    end
    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError PressureCompensatedPumpIL(; minimum_displacement_m3_rad=0)
        @test_throws ArgumentError PressureCompensatedPumpIL(; minimum_displacement_m3_rad=40e-6 / (2π))
        @test_throws ArgumentError PressureCompensatedPumpIL(; pressure_range_Pa=0)
        @test_throws ArgumentError PressureCompensatedPumpIL(; smoothing_factor=2)
        @test_throws ArgumentError PressureCompensatedPumpIL(; loss_model=:input_loss)
        pump = PressureCompensatedPumpIL()
        @test pressure_compensated_displacement(pump, 0.0) ≈ 30e-6 / (2π)
        @test pressure_compensated_displacement(pump, 20e6) ≈ 0.1e-6 / (2π)
    end
    @testset "3. 기준해 대조" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for name in PRESSURE_COMPENSATED_PUMP_MODELS
            result = simulate(build_pressure_compensated_pump_system(name), method;
                t_end=PRESSURE_COMPENSATED_PUMP_END_S, n_steps=PRESSURE_COMPENSATED_PUMP_STEPS)
            reference = pressure_compensated_pump_reference(name)
            @test pressure_compensated_pump_relative_error(result.outputs["net"], reference.outputs) < 1e-8
        end
    end
end
