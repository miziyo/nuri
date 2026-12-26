# 작업 204: Driveline 엔진, 프로펠러, 풍력 터빈의 포트, 토크 곡선, 편미분을 검증한다.

@testset "204 Driveline 엔진·프로펠러·풍력 터빈" begin
    @testset "1. 포트와 입출력" begin
        rotational = (MechanicalRotational, MechanicalRotational)
        @test port_domains(GenericEngine()) == rotational
        @test component_inputs(GenericEngine()) == 1
        @test component_outputs(GenericEngine()) == 2
        @test port_domains(AerodynamicPropeller()) == (MechanicalRotational, MechanicalTranslational)
        @test port_domains(MarinePropeller()) == (MechanicalRotational, MechanicalTranslational)
        @test port_domains(WindTurbine()) == (MechanicalRotational,)
        @test component_inputs(WindTurbine()) == 1
    end

    @testset "2. 엔진 토크 곡선" begin
        engine = GenericEngine(; maximum_power_W=100e3, speed_at_maximum_power_rad_s=500.0,
            maximum_speed_rad_s=700.0, stall_speed_rad_s=50.0)
        # 최대 출력 속도에서 P = P_max (1 + 1 − 1) = P_max, τ = P_max/Ω₀.
        @test engine_maximum_torque(engine, 500.0)[1] ≈ 200.0
        @test engine_maximum_torque(engine, 40.0) == (0.0, 0.0)
        @test engine_maximum_torque(engine, 710.0) == (0.0, 0.0)
        step = 1e-5
        slope = engine_maximum_torque(engine, 300.0)[2]
        difference = (engine_maximum_torque(engine, 300.0 + step)[1] - engine_maximum_torque(engine, 300.0 - step)[1]) /
            (2 * step)
        @test isapprox(slope, difference; rtol=1e-8)
        diesel = GenericEngine(; maximum_power_W=100e3, speed_at_maximum_power_rad_s=500.0,
            maximum_speed_rad_s=700.0, stall_speed_rad_s=50.0, engine_type=:diesel)
        # 디젤 계수 합 0.6526 + 1.6948 − 1.3474 = 1.
        @test engine_maximum_torque(diesel, 500.0)[1] ≈ 200.0
    end

    @testset "3. 프로펠러와 풍력 터빈 편미분" begin
        step = 1e-6
        for propeller in (AerodynamicPropeller(), MarinePropeller())
            for (shaft, axial) in ((150.0, 5.0), (60.0, 2.0), (0.3, 0.1), (-80.0, 1.0))
                _, _, slopes = propeller_loads(propeller, shaft, axial)
                plus_shaft = propeller_loads(propeller, shaft + step, axial)
                minus_shaft = propeller_loads(propeller, shaft - step, axial)
                plus_axial = propeller_loads(propeller, shaft, axial + step)
                minus_axial = propeller_loads(propeller, shaft, axial - step)
                @test isapprox(slopes[1], (plus_shaft[1] - minus_shaft[1]) / (2 * step); rtol=1e-5, atol=1e-6)
                @test isapprox(slopes[2], (plus_axial[1] - minus_axial[1]) / (2 * step); rtol=1e-5, atol=1e-6)
                @test isapprox(slopes[3], (plus_shaft[2] - minus_shaft[2]) / (2 * step); rtol=1e-5, atol=1e-6)
                @test isapprox(slopes[4], (plus_axial[2] - minus_axial[2]) / (2 * step); rtol=1e-5, atol=1e-6)
            end
        end
        turbine = WindTurbine()
        torque, slope = wind_turbine_torque(turbine, 1.3, 10.0)
        difference = (wind_turbine_torque(turbine, 1.3 + step, 10.0)[1] -
            wind_turbine_torque(turbine, 1.3 - step, 10.0)[1]) / (2 * step)
        @test isapprox(slope, difference; rtol=1e-6)
        # λ ≈ 8 (λ = Ω R V/V_s², 8보다 1e-6 작다)에서 τ Ω_s = P = ½ ρ π R² V_s³ C_P(λ), V_s² = V² + 0.01², Ω_s = √(Ω² + 0.01²).
        rotor_rad_s = 8 * 10.0 / 40.0
        wind_squared = 10.0^2 + 0.01^2
        power_W = wind_turbine_torque(turbine, rotor_rad_s, 10.0)[1] * sqrt(rotor_rad_s^2 + 0.01^2)
        @test power_W ≈ 0.5 * 1.225 * pi * 40.0^2 * wind_squared^1.5 * 0.45 rtol = 1e-6
        @test wind_turbine_torque(turbine, 1.0, 0.0) == (0.0, 0.0)
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError GenericEngine(; engine_type=:rotary)
        @test_throws ArgumentError GenericEngine(; maximum_speed_rad_s=10.0, stall_speed_rad_s=20.0)
        @test_throws ArgumentError AerodynamicPropeller(; diameter_m=0)
        @test_throws ArgumentError MarinePropeller(; density_kg_m3=-1)
        @test_throws ArgumentError WindTurbine(; tip_speed_ratio=[0.0, 1.0], power_coefficient=[0.1, 0.2])
    end
end
