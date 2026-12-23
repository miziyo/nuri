# 작업 312k: Simplified Induction Motor의 매개변수 계산, 등가 회로, 등록, 기준해 비교를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "simplified_induction_motor_fixtures.jl"))

@testset "312k Electrical Simplified Induction Motor" begin
    @testset "1. 정격 매개변수 (PC 측정 값)" begin
        motor = SimplifiedInductionMotor()
        @test motor.stator_resistance_Ohm ≈ 0.907619 rtol = 1e-6
        @test motor.rotor_resistance_Ohm ≈ 1.077797 rtol = 1e-6
        @test motor.stator_reactance_Ohm ≈ 15.88202 rtol = 1e-6
        @test isinf(motor.magnetizing_reactance_Ohm)
        # 기동 토크 0.4464 N·m (PC 측정).
        _, _, torque = NuriNetwork.ee_simplified_motor_point(motor, 0.0)
        @test torque ≈ 0.4464 rtol = 1e-4
        # 동기 속도에서는 토크와 전류가 0이다.
        slip, current, torque = NuriNetwork.ee_simplified_motor_point(motor, 2pi * 60)
        @test slip == 0
        @test abs(current) == 0
        @test torque == 0
        @test_throws ArgumentError SimplifiedInductionMotor(; rated_speed_rpm=3400)
        @test_throws ArgumentError SimplifiedInductionMotor(; connection=:star)
    end

    @testset "2. 회로 값 매개변수" begin
        motor = SimplifiedInductionMotor(; parameterization=:circuit, connection=:wye)
        @test motor.phase_voltage_V ≈ 200 / sqrt(3)
        @test motor.magnetizing_reactance_Ohm ≈ 2pi * 60 * 0.5
        # s = 1: I₁ = V/(R₁ + jX₁ + jX_m ∥ (R₂ + jX₂)).
        _, current, torque = NuriNetwork.ee_simplified_motor_point(motor, 0.0)
        rotor = complex(1.0, 2pi * 60 * 0.02)
        magnetizing = complex(0.0, 2pi * 60 * 0.5)
        expected = motor.phase_voltage_V / (complex(1.0, 2pi * 60 * 0.02) + magnetizing * rotor / (magnetizing + rotor))
        @test current ≈ expected rtol = 1e-12
        rotor_current = expected * magnetizing / (rotor + magnetizing)
        @test torque ≈ 3 * abs2(rotor_current) * 1.0 / (2pi * 60) rtol = 1e-12
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "m", "type" => "simplified_induction_motor", "nodes" => ["r", "c"],
            "parameterization" => "circuit", "R1" => 2)
        motor = NuriNetwork.network_component_from_params(params)
        @test motor.stator_resistance_Ohm == 2
    end

    @testset "4. 기준해 비교 M2 (DOPRI5)" begin
        fixtures = ElectricalSimplifiedInductionMotorFixtures
        times_s = collect(range(0.0, 0.5; length=2001))
        reference = fixtures.motor_reference_outputs("M2", times_s)
        method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
        result = simulate(fixtures.motor_case_system("M2"), method; t_end=0.5, n_steps=2000)
        @test fixtures.motor_relative_error(result.outputs["net"], reference) <= 1e-8
    end
end
