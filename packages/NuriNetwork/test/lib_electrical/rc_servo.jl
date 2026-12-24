# 작업 312u: RC Servo를 PC Simscape 기록 (docs/problems/312t-pc-probe.md 5절)에 비교한다. 전체 18사례는
# benchmarks/lib_electrical/bench_servo.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "servo_fixtures.jl"))

@testset "312u RC Servo" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)

    @testset "1. 매개변수" begin
        servo = RCServo()
        # 기본값의 모터 상수와 저항 (PC 측정 5절: k 3.521594e-3 N·m/A, R 20.17293 Ω).
        @test isapprox(servo.constant_N_m_A, 3.521594e-3; rtol=1e-6)
        @test isapprox(servo.resistance_Ohm, 20.17293; rtol=1e-6)
        @test servo.inertia_kg_m2 ≈ 3.2e-7
        @test NuriNetwork.component_outputs(servo) == 0
        @test NuriNetwork.component_outputs(RCServo(; instrumented=true)) == 3
        @test length(NuriNetwork.port_domains(servo)) == 5
        @test_throws ArgumentError RCServo(; rotation_range_deg=[180, 0])
        @test_throws ArgumentError RCServo(; resolution_deg=0)
        @test_throws ArgumentError RCServo(; gear_ratio=-1)
    end

    @testset "2. Simscape 기록: $name" for name in ("rc_step", "rc_error", "rc_inside", "rc_lost", "rc_endstop",
            "rc_unpowered")
        errors = ElectricalServoFixtures.servo_errors(name, solver)[1]
        @test errors["angle_deg"] <= 1e-3
        @test errors["demand_deg"] <= 1e-6
        @test errors["supply_A"] <= 1e-4
    end
end

@testset "312u RC Servo case file keys" begin
    servo = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "servo", "type" => "rc_servo",
        "nodes" => ["s", "p", "n", "r", "c"], "gear_ratio" => 100, "endstop_angles_deg" => Any[60, 100],
        "instrumented" => true), "rc_servo")
    @test servo isa RCServo
    @test servo.gear_ratio == 100
    @test servo.stop_high_rad ≈ deg2rad(100)
    @test servo.instrumented
end
