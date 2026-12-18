# 작업 202: Driveline 연결 블록의 포트, 속도비, 편미분, 매개변수 검사를 검증한다.

@testset "202 Driveline 연결" begin
    @testset "1. 포트와 상태" begin
        rotational = (MechanicalRotational, MechanicalRotational)
        @test port_domains(VariableRatioTransmission()) == rotational
        @test component_states(VariableRatioTransmission()) == 1
        @test component_inputs(VariableRatioTransmission()) == 1
        @test port_domains(UniversalJoint()) == rotational
        @test initial_states(UniversalJoint(; initial_angle_rad=0.5, initial_torque_N_m=2e3)) == [0.5, 2e-3]
        @test component_inputs(UniversalJoint()) == 1
        # A = 0이면 r = 1, θ_B = π/2이면 r = cos A, θ_B = 0이면 r = 1/cos A.
        @test universal_joint_ratio(0.0, 0.3) == 1.0
        @test universal_joint_ratio(0.4, pi / 2) ≈ cos(0.4)
        @test universal_joint_ratio(0.4, 0.0) ≈ 1 / cos(0.4)
        @test port_domains(TorqueConverter()) == rotational
        @test !is_linear(TorqueConverter())
        shaft = FlexibleShaft(; segments=3)
        # 관성 4개, 스프링 3개, 감쇠기 3개.
        @test length(composite_parts(shaft)) == 10
        @test composite_port_domains(shaft) == rotational
        @test length(composite_parts(FlexibleShaft(; segments=2, damping_N_m_s_rad=0))) == 5
    end

    @testset "2. 유니버설 조인트 속도비" begin
        bend_rad = 0.4
        # r = ω_F/ω_B. 한 바퀴 평균 ω_F/ω_B는 1이다.
        angles = range(0, 2pi; length=20001)[1:(end - 1)]
        mean_speed_ratio = sum(angle -> universal_joint_ratio(bend_rad, angle), angles) / length(angles)
        @test abs(mean_speed_ratio - 1) < 1e-10
    end

    @testset "3. 토크 컨버터 편미분" begin
        converter = TorqueConverter()
        step = 1e-6
        for (impeller, turbine) in ((100.0, 40.0), (100.0, 95.0), (0.5, 0.2), (-80.0, -20.0))
            _, _, slopes = torque_converter_torques(converter, impeller, turbine)
            plus_i = torque_converter_torques(converter, impeller + step, turbine)
            minus_i = torque_converter_torques(converter, impeller - step, turbine)
            plus_t = torque_converter_torques(converter, impeller, turbine + step)
            minus_t = torque_converter_torques(converter, impeller, turbine - step)
            # 중심 차분과 해석 편미분을 비교한다 (표의 꺾인 점을 피한 점들).
            @test isapprox(slopes[1], (plus_i[1] - minus_i[1]) / (2 * step); rtol=1e-6, atol=1e-9)
            @test isapprox(slopes[2], (plus_t[1] - minus_t[1]) / (2 * step); rtol=1e-6, atol=1e-9)
            @test isapprox(slopes[3], (plus_i[2] - minus_i[2]) / (2 * step); rtol=1e-6, atol=1e-9)
            @test isapprox(slopes[4], (plus_t[2] - minus_t[2]) / (2 * step); rtol=1e-6, atol=1e-9)
        end
        # 멈춘 임펠러는 토크가 없다.
        @test torque_converter_torques(converter, 0.0, 3.0)[1] == 0.0
    end

    @testset "3b. 가변비 변속 연결 가중" begin
        transmission = VariableRatioTransmission()
        @test NuriNetwork.transmission_engagement(transmission, 0.0) == 0.0
        @test NuriNetwork.transmission_engagement(transmission, 0.005) ≈ 0.5
        @test NuriNetwork.transmission_engagement(transmission, -0.02) == 1.0
        @test NuriNetwork.transmission_engagement(transmission, 0.01) == 1.0
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError VariableRatioTransmission(; ratio_threshold=0)
        @test_throws ArgumentError VariableRatioTransmission(; damping_N_m_s_rad=0)
        @test_throws ArgumentError VariableRatioTransmission(; stiffness_N_m_rad=0)
        @test_throws ArgumentError UniversalJoint(; maximum_bend_angle_rad=pi / 2)
        @test_throws ArgumentError UniversalJoint(; damping_N_m_s_rad=-1)
        @test_throws ArgumentError TorqueConverter(; capacity_factor=[1.0, 0.0, 1.0, 1.0, 1.0, 1.0])
        @test_throws ArgumentError TorqueConverter(; speed_threshold_rad_s=0)
        @test_throws ArgumentError FlexibleShaft(; segments=0)
        @test_throws ArgumentError FlexibleShaft(; segments=2.5)
        @test_throws ArgumentError FlexibleShaft(; inertia_kg_m2=0)
    end
    @testset "5. 미끄럼 제한 차동" begin
        differential = LimitedSlipDifferential()
        @test composite_port_domains(differential) == (MechanicalRotational, MechanicalRotational, MechanicalRotational)
        @test [part[1] for part in composite_parts(differential)][end] == "clutch"
        clutch = composite_parts(differential)[end][2]
        @test clutch isa SlipSpeedFriction
        @test clutch.torque_scale_N_m ≈ 156
        @test NuriNetwork.slip_kinetic_coefficient(clutch, 50.0)[1] ≈ 0.26
        @test NuriNetwork.slip_kinetic_coefficient(clutch, 50.0)[2] ≈ -0.0008
        @test_throws ArgumentError SlipSpeedFriction(; kinetic_coefficients=[0.4, 0.3, 0.2])
        @test_throws ArgumentError LimitedSlipDifferential(; friction_model=:temperature)
        @test_throws ArgumentError LimitedSlipDifferential(; preload_force_N=0)
    end
end
