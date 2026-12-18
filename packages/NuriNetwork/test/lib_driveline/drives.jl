# 작업 208: Driveline 체인·벨트·막대의 포트, 부품 목록, 식 조각, 매개변수 검사를 시험한다.

@testset "208 Driveline 체인·벨트·막대·전지·전동기·크랭크" begin
    rotational = (MechanicalRotational, MechanicalRotational)
    @testset "1. 포트와 부품" begin
        @test ChainDrive() isa IdealWrapLink
        @test ChainDrive(; model=:flexible) isa FlexibleChain
        @test port_domains(ChainDrive()) == rotational
        @test component_states(ChainDrive(; model=:flexible)) == 1
        @test component_guards(ChainDrive(; model=:flexible)) == 2
        @test composite_port_domains(BeltDrive()) == rotational
        @test [part[1] for part in composite_parts(BeltDrive(; inertia=true))] == ["belt", "inertia_a", "inertia_b"]
        rod = Rod(; segments=3)
        names = [part[1] for part in composite_parts(rod)]
        @test count(name -> startswith(name, "mass"), names) == 4
        @test count(name -> startswith(name, "spring"), names) == 3
        @test "end_damper1" in [part[1] for part in composite_parts(Rod(; end_damping_N_s_m=[1, 0]))]
    end

    @testset "2. 식 조각" begin
        chain = FlexibleChain()
        @test chain_spring_force(chain, 0.03, 1) ≈ -1e5 * 0.005
        @test chain_spring_force(chain, -0.03, -1) ≈ 1e5 * 0.005
        @test chain_spring_force(chain, 0.01, 0) == 0.0
        @test initial_mode(FlexibleChain(; initial_extension_m=0.03)) == 1
        @test next_mode(chain, 0, 2) == -1
        @test next_mode(chain, 1, 1) == 0
        geometry = Rod(; parameterization=:geometry)
        spring = composite_parts(geometry)[3][2]
        @test spring.stiffness_N_m ≈ 200e9 * pi / 4 * 0.075^2
        battery = SystemLevelBattery(; capacity=:finite)
        @test component_states(battery) == 1
        @test component_states(SystemLevelBattery()) == 0
        @test battery.shape_factor ≈ (1 - 12 * 0.5 / 11.5) / 0.5
        @test battery_voltage(battery, 3600 * 25) ≈ 11.5
        @test battery_voltage(battery, 3600 * 50) ≈ 12
        motor = MotorDrive()
        @test port_domains(motor) == (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
        @test motor_torque_limit(motor, 100.0) == 400
        @test motor_torque_limit(motor, 1000.0) ≈ 200
        @test motor.loss_coefficient == 0
        @test MotorDrive(; efficiency=0.5).loss_coefficient ≈ 3750 * pi / 30 / 100
        crank = Crankshaft(; cylinders=3)
        @test component_inputs(crank) == 3
        @test component_outputs(crank) == 4
        @test crank.offsets_deg == [0, 240, 480]
        @test crank_torque(crank, 100.0, 10.0) == (10.0, -1.0)
        @test crank_torque(crank, 100.0, 0.0)[1] ≈ 2000
        @test crank_torque(crank, 100.0, 0.1)[1] ≈ crank_torque(crank, 100.0, 0.1 - 1e-12)[1] atol = 1e-6
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError ChainDrive(; model=:breakable)
        @test_throws ArgumentError BeltDrive(; drive_type=:twisted)
        @test_throws ArgumentError IdealWrapLink(; radius_a_m=0.1, radius_b_m=0.1, direction=2)
        @test_throws ArgumentError Rod(; segments=0)
        @test_throws ArgumentError SystemLevelBattery(; capacity=:large)
        @test_throws ArgumentError MotorDrive(; efficiency=1.2)
        @test_throws ArgumentError Crankshaft(; cylinders=6)
        @test_throws ArgumentError SystemLevelBattery(; measured_voltage_V=13)
        @test_throws ArgumentError Rod(; parameterization=:geometry, hollow=true, inner_diameter_m=0.1)
    end
end
