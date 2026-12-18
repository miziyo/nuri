# 작업 207b: Driveline 하중·차량 블록의 포트, 크기, 식 조각, 매개변수 검사를 시험한다.

@testset "207b Driveline 하중·차량" begin
    @testset "1. 포트와 크기" begin
        @test port_domains(VariableInertia()) == (MechanicalRotational,)
        @test port_domains(VariableMass()) == (MechanicalTranslational,)
        @test component_states(VariableInertia()) == 1
        @test component_inputs(VariableMass()) == 1
        @test component_states(UnbalancedLoad()) == 2
        @test component_inputs(RollingResistance()) == 1
        @test component_outputs(RoadProfile()) == 1
        @test component_inputs(LongitudinalVehicle()) == 3
        @test component_outputs(LongitudinalVehicle()) == 1
        tire = TireFrictionParameterized()
        @test composite_port_domains(tire) == (MechanicalRotational, MechanicalTranslational)
        @test [part[1] for part in composite_parts(tire)] == ["friction", "wheel_axle", "slip"]
        @test [part[1] for part in composite_parts(TireFrictionParameterized(; inertia=true))][1] == "inertia"
    end

    @testset "2. 식 조각" begin
        load = UnbalancedLoad(; parameterization=:elliptical, inertia_kg_m2=1, mass_kg=2, axis_offset_m=0.1,
            inline_radius_m=0.3, perpendicular_radius_m=0.2)
        @test unbalanced_inertia(load, 0.0) ≈ 1 + 2 * 0.4^2
        @test unbalanced_inertia(load, pi / 2) ≈ 1 + 2 * (0.1^2 + 0.2^2)
        circular = UnbalancedLoad(; rotation_radius_m=0.2, axis_offset_m=0)
        @test unbalanced_inertia(circular, 0.7) ≈ 1 + 0.04
        resistance = RollingResistance()
        @test rolling_resistance_force(resistance, 1000.0, 1.0)[1] ≈ 15
        @test rolling_resistance_force(resistance, 0.0, 1.0) == (0.0, 0.0)
        for model in (:constant, :pressure_velocity)
            component = RollingResistance(; model)
            step = 1e-7
            force, slope = rolling_resistance_force(component, 3000.0, 2e-4)
            plus = rolling_resistance_force(component, 3000.0, 2e-4 + step)[1]
            minus = rolling_resistance_force(component, 3000.0, 2e-4 - step)[1]
            @test isapprox(slope, (plus - minus) / (2 * step); rtol=1e-6)
        end
        road = RoadProfile(; heights_m=[0.0, 0.0, 0.0])
        @test road_incline(road, 3.0) == 0.0
        curve = SmoothCurve([0.0, 1.0, 2.0, 4.0], [0.0, 1.0, 0.0, 3.0])
        @test curve_value(curve, 1.0) ≈ 1.0
        value, slope = curve_value_slope(curve, 1.5)
        @test isapprox(slope, (curve_value(curve, 1.5 + 1e-7) - curve_value(curve, 1.5 - 1e-7)) / 2e-7;
            rtol=1e-6)
        body = ThreeAxleVehicleBody(; cg_distance_m=2)
        heave, _, pitch, _ = body.initial_state[2:5]
        forces = three_axle_forces(body, heave, 0.0, pitch, 0.0)
        @test sum(forces) ≈ 5000 * 9.81
        @test isapprox(sum(body.arms_m .* forces), 0; atol=1e-6)
        @test component_outputs(body) == 4
        vehicle = LongitudinalVehicle()
        @test longitudinal_resistance(vehicle, 0.0, 0.0, 0.0, 0.0) == 0.0
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError VariableInertia(; minimum_inertia_kg_m2=0)
        @test_throws ArgumentError UnbalancedLoad(; parameterization=:table)
        @test_throws ArgumentError RollingResistance(; model=:iso)
        @test_throws ArgumentError RollingResistance(; velocity_coefficients=[1.0, 2.0])
        @test_throws ArgumentError SmoothCurve([0.0, 1.0], [0.0, 1.0])
        @test_throws ArgumentError LongitudinalVehicle(; wheel_radius_m=0)
        @test_throws ArgumentError TireSlipOutput(; slip_output=:percent)
        @test_throws ArgumentError ThreeAxleVehicleBody(; middle_distance_m=2)
        @test_throws ArgumentError ThreeAxleVehicleBody(; wheels_per_axle=(2, 4))
        @test_throws ArgumentError TireFrictionParameterized(; kinetic_coefficient=1.0)
    end
end
