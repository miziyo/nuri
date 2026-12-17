# 작업 203: Driveline 차체와 타이어의 포트, Magic Formula 편미분, 미끄럼, 하중 분배를 검증한다.

@testset "203 Driveline 차체·타이어" begin
    @testset "1. 포트, 입력, 출력" begin
        body = VehicleBody()
        @test port_domains(body) == (MechanicalTranslational,)
        @test component_inputs(body) == 2
        @test component_outputs(body) == 2
        @test initial_states(VehicleBody(; initial_velocity_m_s=5.0)) == [5.0]
        wheel_ports = (MechanicalRotational, MechanicalTranslational)
        @test port_domains(TireRoadInteractionMagicFormula()) == wheel_ports
        @test component_inputs(TireRoadInteractionMagicFormula()) == 1
        @test composite_port_domains(TireMagicFormula()) == wheel_ports
        @test port_domains(TireSimple()) == wheel_ports
        @test component_internals(TireSimple()) == 1
    end

    @testset "2. Magic Formula와 미끄럼" begin
        coefficients = MagicFormulaCoefficients()
        step = 1e-7
        for slip in (-0.5, -0.05, 0.0, 0.02, 0.1, 0.8)
            value, slope = magic_formula(coefficients, slip)
            plus = magic_formula(coefficients, slip + step)[1]
            minus = magic_formula(coefficients, slip - step)[1]
            @test isapprox(slope, (plus - minus) / (2 * step); rtol=1e-6, atol=1e-8)
            # 홀함수: f(−κ) = −f(κ).
            @test magic_formula(coefficients, -slip)[1] ≈ -value
        end
        # κ = (r Ω − V)/|V|. r = 0.3, Ω = 40, V = 10 → κ = 0.2.
        slip, by_axle, by_hub = tire_slip(0.3, 0.1, 40.0, 10.0)
        @test slip ≈ 0.2
        @test by_axle ≈ 0.03
        @test by_hub ≈ -1 / 10 - 2.0 / 100
        # 정지 근처는 V_th로 나눈다.
        @test tire_slip(0.3, 0.1, 1.0, 0.0)[1] ≈ 3.0
    end

    @testset "3. 공기 저항" begin
        body = VehicleBody(; drag_coefficient=0.5, air_density_kg_m3=1.2, frontal_area_m2=2.0)
        @test vehicle_drag_force(body, 20.0, 0.0) ≈ 0.5 * 0.5 * 1.2 * 2.0 * 400
        @test vehicle_drag_force(body, 5.0, -10.0) ≈ -0.5 * 0.5 * 1.2 * 2.0 * 25
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError VehicleBody(; mass_kg=0)
        @test_throws ArgumentError VehicleBody(; cg_height_m=-1)
        @test_throws ArgumentError VehicleBody(; wheels_per_axle=0)
        @test_throws ArgumentError TireSimple(; radius_m=0)
        @test_throws ArgumentError TireRoadInteractionMagicFormula(; velocity_threshold_m_s=0)
        @test_throws ArgumentError MagicFormulaCoefficients(; peak_factor=NaN)
    end
end
