# 작업 503f: 사판 (Swash Plate)과 밸브판 오리피스 (Valve Plate Orifice (IL))의 식 (Simscape 탐침 기록 재현), 매개변수 검사, 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "pump_auxiliary_fixtures.jl"))
using .PumpAuxiliaryFixtures

# 탐침 CSV의 열을 이름으로 읽는다.
function pump_auxiliary_probe(name)
    lines = readlines(joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_$(name).csv"))
    header = split(lines[1], ',')
    rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
    return label -> [row[findfirst(==(label), header)] for row in rows]
end

pump_auxiliary_worst(values, recorded, floor) = maximum(abs.(values .- recorded) ./ max.(abs.(recorded), floor))

@testset "503f. 사판, 밸브판 오리피스 (IL)" begin
    @testset "1. 사판 탐침 기록 재현 (v_P, F_A, τ, 판 각도)" begin
        cases = (default=(;), other=(actuator_arm_m=0.08, pitch_radius_m=0.03, offset_m=0.012, viscous_friction_N_s_m=20))
        for name in keys(cases)
            plate = SwashPlate(; getproperty(cases, name)...)
            column = pump_auxiliary_probe("swash_plate_probe_$name")
            displacement = column("actuator_displacement_[m]")
            angle = column("rotor_angle_[rad]")
            speed = column("S_w_[rad/s]")
            factors = swash_plate_kinematics.(Ref(plate), angle, displacement)
            piston_velocity = [a * v + b * w for ((a, b), v, w) in zip(factors, column("A_v_[m/s]"), speed)]
            loads = swash_plate_loads.(Ref(plate), angle, displacement, speed, column("piston_force_[N]"))
            @test pump_auxiliary_worst(piston_velocity, column("P_v_[m/s]"), 1e-9) < 1e-12
            @test pump_auxiliary_worst(first.(loads), column("actuator_force_[N]"), 1e-9) < 1e-12
            @test pump_auxiliary_worst(last.(loads), column("torque_[N*m]"), 1e-9) < 1e-12
            @test pump_auxiliary_worst(swash_plate_angle.(Ref(plate), displacement), column("swash_angle_[rad]"), 1e-9) < 1e-11
        end
    end
    @testset "2. 밸브판 오리피스 탐침 기록 재현 (면적, ṁ)" begin
        oil = NuriNetwork.IsothermalLiquidFluid(; density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5)
        other = (piston_pitch_radius_m=0.04, orifice_diameter_m=0.006, pressure_angle_rad=0.1, phase_angle_rad=0.7,
            leakage_area_m2=1e-8)
        cases = (default=(;), sharp=(smoothing_factor=0,), other=(; other..., smoothing_factor=0),
            smooth=(smoothing_factor=0.2,), flow=(;))
        for name in keys(cases)
            orifice = NuriNetwork.with_domain_parameters(ValvePlateOrificeIL(; getproperty(cases, name)...), (oil,))
            column = pump_auxiliary_probe("valve_plate_orifice_probe_$name")
            area = valve_plate_orifice_area.(Ref(orifice), column("G_[rad]"))
            # 작은 면적 근처에서 acos z − z√(1 − z²)의 자리 잃음이 상대 1e-9 남짓 생긴다.
            @test pump_auxiliary_worst(area, column("orifice_area_[m^2]"), 0.0) < 1e-8
            density = (column("rho_A_[kg/m^3]") .+ column("rho_B_[kg/m^3]")) ./ 2
            difference = column("A_p_[Pa]") .- column("B_p_[Pa]")
            flow = [first(NuriNetwork.valve_plate_mass_flow(orifice, s, d, r)) for (s, d, r) in zip(area, difference, density)]
            @test pump_auxiliary_worst(flow, column("mdot_A_[kg/s]"), 1e-12) < 1e-8
        end
    end
    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError SwashPlate(; actuator_arm_m=0)
        @test_throws ArgumentError SwashPlate(; pitch_radius_m=-1)
        @test_throws ArgumentError SwashPlate(; offset_m=-0.01)
        @test_throws ArgumentError SwashPlate(; viscous_friction_N_s_m=-1)
        @test_throws ArgumentError ValvePlateOrificeIL(; orifice_diameter_m=0.2)
        @test_throws ArgumentError ValvePlateOrificeIL(; leakage_area_m2=0)
        @test_throws ArgumentError ValvePlateOrificeIL(; smoothing_factor=-0.1)
        @test_throws ArgumentError ValvePlateOrificeIL(; smoothing_factor=1.5)
        # 다 열림 면적은 S_leak + πd²/4, 닫힘은 S_leak다.
        orifice = ValvePlateOrificeIL()
        @test valve_plate_orifice_area(orifice, 1.5) ≈ 1e-10 + π * 0.005^2 / 4
        @test valve_plate_orifice_area(orifice, 4.5) ≈ 1e-10
    end
    @testset "4. 기준해 대조" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for name in PUMP_AUXILIARY_MODELS
            result = simulate(build_pump_auxiliary_system(name), method; t_end=PUMP_AUXILIARY_END_S,
                n_steps=PUMP_AUXILIARY_STEPS)
            reference = pump_auxiliary_reference(name)
            @test pump_auxiliary_relative_error(result.outputs["net"], reference.outputs) < 1e-8
        end
    end
end
