# 작업 209: Driveline 엔진 부품의 포트, 식 조각, 점화 모드, 매개변수 검사를 시험한다.

@testset "209 Driveline 엔진 부품" begin
    rotational = (MechanicalRotational, MechanicalRotational)
    @testset "1. 포트와 크기" begin
        @test port_domains(ExhaustManifoldThermal()) == ()
        @test component_inputs(ExhaustManifoldThermal(; inputs=3)) == 3
        @test component_states(ExhaustManifoldThermal()) == 2
        @test port_domains(IgnitionTrigger()) == ()
        @test component_inputs(IgnitionTrigger(; cylinders=4)) == 6
        @test component_outputs(IgnitionTrigger(; cylinders=4)) == 4
        @test component_guards(IgnitionTrigger(; cylinders=2)) == 4
        @test port_domains(Bearing()) == rotational
        @test component_inputs(Bearing(; load=:variable)) == 1
        @test port_domains(Piston()) == rotational
        @test component_inputs(PistonEngine()) == 1
        @test port_domains(AirIntake()) == ()
        @test initial_states(AirIntake()) == [101325.0, 0.0]
    end

    @testset "2. 식 조각" begin
        # 원본 3차 맞춤식: S(3°) = S_leak, S(45°) = 11.356 cm², S(90°) = 20.413 cm².
        coefficients = throttle_area_coefficients(1e-4, 0.05, deg2rad(3))
        area(angle_deg) = sum(coefficients[k] * deg2rad(angle_deg)^(k - 1) for k in 1:4)
        @test area(3) ≈ 1e-4 rtol = 1e-12
        @test area(45) ≈ 11.356e-4 rtol = 1e-4
        @test area(90) ≈ 20.413e-4 rtol = 1e-4
        intake = AirIntake()
        @test throttle_mass_flow(intake, 1e-4, 101325.0) == 0.0
        # 초크 유량은 다기관 압력에 무관하다.
        @test throttle_mass_flow(intake, 1e-4, 1e4) ≈ throttle_mass_flow(intake, 1e-4, 3e4)
        # 층류·아음속 경계에서 이어진다.
        @test throttle_mass_flow(intake, 1e-4, 0.999 * 101325 * (1 + 1e-12)) ≈
              throttle_mass_flow(intake, 1e-4, 0.999 * 101325 * (1 - 1e-12)) rtol = 1e-6
        bearing = Bearing()
        torque, slope = bearing_torque(bearing, 10.0, 10.0)
        @test torque ≈ 0.002 * 10 * 0.03
        @test bearing_torque(bearing, -10.0, 10.0)[1] ≈ -torque
        @test bearing_friction(Bearing(; friction=:table), 5000 * pi / 30, 10.0)[1] ≈ 0.0005
        # 압력 토크: 표의 각마다 p A c 팔을 구해 보간한다. 표의 각 10°에서는 그 값 그대로다.
        piston = Piston()
        arm = NuriNetwork.piston_arm(deg2rad(10), 0.1 / 0.03)
        @test piston_torque(piston, deg2rad(10), 1.0) ≈ 50e5 * pi * 0.1^2 / 4 * 0.03 * arm
        @test piston_torque(piston, deg2rad(10), 0.5) ≈ 0.5 * piston_torque(piston, deg2rad(10), 1.0)
        @test piston_torque(piston, deg2rad(10), 1.0) > 0
        @test piston_torque(piston, deg2rad(-30), 1.0) < 0
    end

    @testset "3. 점화 모드" begin
        trigger = IgnitionTrigger(; cylinders=2)
        view = LocalView(Int[], 1:0, 1:0, 1:4, 1:2, 1:4)
        point(sw, crank1, crank2) = NetworkPoint(Float64[], Float64[], [sw, crank1, crank2, 30.0], 0.0)
        # 창 안에서 지나면 점화하고 짝을 끈다.
        mode = next_mode(trigger, 0b0010, 1, view, point(1.0, 330.05, 150.0))
        @test mode == 0b0001 | (1 << 4)
        # 창 밖 (시작할 때 이미 지남)은 지남 비트만 켠다.
        @test next_mode(trigger, 0, 2, view, point(1.0, 0.0, 500.0)) == 1 << 5
        # 감긴 뒤 지남 비트를 끈다.
        @test next_mode(trigger, (1 << 4) | 1, 1, view, point(1.0, 1.0, 150.0)) == 1
        # Sw 끄기는 fire 비트만 끈다.
        @test next_mode(trigger, (1 << 4) | 0b11, 4, view, point(0.0, 400.0, 150.0)) == 1 << 4
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError IgnitionTrigger(; cylinders=5)
        @test_throws ArgumentError ExhaustManifoldThermal(; inputs=0)
        @test_throws ArgumentError Bearing(; bearing_type=:air)
        @test_throws ArgumentError Bearing(; radius_m=0)
        @test_throws ArgumentError PistonEngine(; pistons=2)
        @test_throws ArgumentError Piston(; rod_length_m=0.02)
        @test_throws ArgumentError AirIntake(; heat_ratio=1.0)
        @test_throws ArgumentError AirIntake(; rest_angle_deg=90)
    end
end
