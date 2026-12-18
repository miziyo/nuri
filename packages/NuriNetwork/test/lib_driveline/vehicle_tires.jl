# 작업 203: Driveline 차체와 타이어의 포트, Magic Formula 편미분, 미끄럼, 하중 분배를 검증한다.

@testset "203 Driveline 차체·타이어" begin
    @testset "1. 포트, 입력, 출력" begin
        body = VehicleBody()
        @test port_domains(body) == (MechanicalTranslational,)
        @test component_inputs(body) == 2
        @test component_outputs(body) == 3
        @test initial_states(VehicleBody(; initial_velocity_m_s=5.0)) == [5.0]
        @test component_states(VehicleBody(; pitch=true)) == 3
        @test initial_states(VehicleBody(; initial_velocity_m_s=5.0, pitch=true)) == [5.0, 0.0, 0.0]
        wheel_ports = (MechanicalRotational, MechanicalTranslational)
        @test composite_port_domains(TireRoadInteractionMagicFormula()) == wheel_ports
        @test [part[1] for part in composite_parts(TireRoadInteractionMagicFormula())] == ["rolling_radius", "road"]
        tread = MagicFormulaTread()
        @test component_inputs(tread) == 1
        @test component_outputs(tread) == 1
        @test composite_port_domains(TireMagicFormula()) == wheel_ports
        @test [part[1] for part in composite_parts(TireMagicFormula(; compliance=true, inertia=true))] ==
            ["inertia", "rolling_radius", "spring", "damper", "road"]
        @test composite_port_domains(TireSimple()) == wheel_ports
        @test length(composite_parts(TireSimple())) == 1
        @test [part[1] for part in composite_parts(TireSimple(; compliance=true, inertia=true))] ==
            ["spring", "damper", "inertia", "wheel_axle"]
        @test component_internals(WheelAxle()) == 1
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
        # smoothSat: 가운데는 그대로, 경계 근처는 2차식, 바깥은 경계값. 경계에서 값과 기울기가 이어진다.
        @test smooth_saturation(0.3, -1.0, 1.0, 0.1) == (0.3, 1.0)
        @test smooth_saturation(2.0, -1.0, 1.0, 0.1) == (1.0, 0.0)
        for edge in (-1.05, -0.95, 0.95, 1.05)
            @test smooth_saturation(edge - 1e-12, -1.0, 1.0, 0.1)[1] ≈ smooth_saturation(edge + 1e-12, -1.0, 1.0, 0.1)[1]
        end
        # S = (V_T − V_H)/|V_H| (|V_H| > 1.05). V_T 12, V_H 10 → 0.2.
        slip, by_tread, by_hub = tire_slip(12.0, 10.0)
        @test slip ≈ 0.2
        @test by_tread ≈ 0.1
        @test by_hub ≈ -0.1 - 0.2 / 10
        # 정지 근처는 V_low = 1로 나눈다.
        @test tire_slip(0.5, 0.0)[1] ≈ 0.5
        # 세 매개변수화의 S 기울기를 중앙 차분과 비교한다.
        for parameters in (MagicFormulaCoefficients(), MagicFormulaPeak(), MagicFormulaPacejka())
            for slip_value in (-0.3, 0.01, 0.08, 0.5)
                force, slope = magic_formula_force(parameters, 3000.0, slip_value)
                plus = magic_formula_force(parameters, 3000.0, slip_value + step)[1]
                minus = magic_formula_force(parameters, 3000.0, slip_value - step)[1]
                @test isapprox(slope, (plus - minus) / (2 * step); rtol=1e-6)
            end
        end
        # peak 매개변수화: F_z = F_z1이면 최대 견인력은 F_x1 근처 (경험식의 최댓값 계수 D·F_z0 ≈ F_x0).
        peak_values = [magic_formula_force(MagicFormulaPeak(), 3000.0, k)[1] for k in range(0, 0.5; length=2001)]
        @test isapprox(maximum(peak_values), 3500; rtol=0.05)
        @test magic_formula_force(MagicFormulaPeak(), -10.0, 0.1) == (0.0, 0.0)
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
        @test_throws ArgumentError VehicleBody(; pitch=true, pitch_inertia_kg_m2=0)
        @test_throws ArgumentError TireSimple(; radius_m=0)
        @test_throws ArgumentError TireRoadInteractionMagicFormula(; transition_m_s=0)
        @test_throws ArgumentError MagicFormulaPeak(; peak_force_N=0)
        @test_throws ArgumentError MagicFormulaTread(; slip_min=2)
        @test_throws ArgumentError MagicFormulaCoefficients(; peak_factor=NaN)
    end
end
