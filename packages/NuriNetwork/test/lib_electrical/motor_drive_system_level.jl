# 작업 313d: Motor & Drive (System Level)를 PC Simscape 기록 (docs/problems/313c-pc-probe.md 6절)에 비교한다.
# 전체 10사례는 benchmarks/lib_electrical/bench_motor_drive_system_level.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "motor_drive_fixtures.jl"))

@testset "313d Motor & Drive (System Level)" begin
    @testset "1. 매개변수" begin
        drive = MotorDriveSystemLevel()
        # 효율 100 %, 손실 0이면 k = 0이다.
        @test drive.loss_coefficient == 0
        @test NuriNetwork.component_inputs(drive) == 1
        @test NuriNetwork.component_outputs(drive) == 1
        @test NuriNetwork.component_inputs(MotorDriveSystemLevel(; enable_switch=true)) == 2
        @test NuriNetwork.component_guards(drive) == 0
        @test NuriNetwork.component_guards(MotorDriveSystemLevel(; overtorque=true)) == 1
        single = MotorDriveSystemLevel(; efficiency_percent=80, efficiency_speed_rad_s=300, efficiency_torque_N_m=0.05,
            iron_loss_W=0.4, base_loss_W=0.3)
        @test single.loss_coefficient ≈ (0.05 * 300 * 0.25 - 0.7) / 0.05^2
        @test_throws ArgumentError MotorDriveSystemLevel(; limit_model=:other)
        @test_throws ArgumentError MotorDriveSystemLevel(; loss_model=:other)
        @test_throws ArgumentError MotorDriveSystemLevel(; limit_torques_N_m=[0.1, 0.05])
        @test_throws ArgumentError MotorDriveSystemLevel(; limit_speeds_rad_s=[0, 500, 200, 800])
        @test_throws ArgumentError MotorDriveSystemLevel(; efficiency_percent=120)
        @test_throws ArgumentError MotorDriveSystemLevel(; efficiency_percent=80, base_loss_W=100)
        @test_throws ArgumentError MotorDriveSystemLevel(; time_constant_s=0)
        @test_throws ArgumentError MotorDriveSystemLevel(; losses_W=zeros(2, 2), loss_model=:loss_table)
        @test_throws ArgumentError MotorDriveSystemLevel(; loss_model=:efficiency_table, efficiencies_percent=zeros(5, 4))
    end

    @testset "2. 한계와 손실" begin
        drive = MotorDriveSystemLevel()
        @test NuriNetwork.motor_drive_torque_limit(drive, -100.0, 24.0, false) ≈ 0.09
        @test NuriNetwork.motor_drive_torque_limit(drive, 900.0, 24.0, false) == 0
        @test NuriNetwork.motor_drive_torque_limit(drive, 100.0, 24.0, true) ≈ 0.27
        power = MotorDriveSystemLevel(; limit_model=:torque_power, max_torque_N_m=0.1, max_power_W=30)
        @test NuriNetwork.motor_drive_torque_limit(power, 600.0, 24.0, false) ≈ 0.05
        @test NuriNetwork.motor_drive_torque_limit(power, 0.0, 24.0, false) ≈ 0.1
        envelope = MotorDriveSystemLevel(; limit_model=:table_2d)
        @test NuriNetwork.motor_drive_torque_limit(envelope, 100.0, 13.0, false) ≈ 0.07
        @test NuriNetwork.motor_drive_torque_limit(envelope, 0.0, 40.0, false) ≈ 0.12
        # 지연 뒤에 자른다.
        @test NuriNetwork.motor_drive_torque(drive, -0.2, 100.0, 24.0, 1) == (0.09, -0.09)
        table = MotorDriveSystemLevel(; loss_model=:loss_table)
        # ω' = sign(T) ω: T < 0, ω = 100에서 ω' = −100 행 (T = 0.03: 1.2 W).
        @test NuriNetwork.motor_drive_loss(table, -0.03, 100.0) ≈ 1.2
        @test NuriNetwork.motor_drive_loss(table, 0.0, -1300.0) ≈ 0.5
        # 아래쪽 속도 끝도 끝 값으로 고정한다 (Simscape는 거울로 접는다).
        @test NuriNetwork.motor_drive_loss(table, 0.03, -1000.0) ≈ 2.5
        @test NuriNetwork.motor_drive_loss(table, 0.2, 1000.0) ≈ 4.5
        losses = NuriNetwork.motor_drive_efficiency_losses([-100.0, 100.0], [0.0, 0.1], [50 50; 80 80])
        @test losses ≈ [0 5; 0 2.5]
    end

    @testset "3. 야코비안 (차분 비교)" begin
        view = NuriNetwork.LocalView([1, 2, 3, 4], 5:6, 1:2, 1:2, 1:0, 1:0)
        for device in (MotorDriveSystemLevel(; efficiency_percent=80, iron_loss_W=0.2, series_resistance_Ohm=0.5),
                MotorDriveSystemLevel(; limit_model=:table_2d, loss_model=:loss_table, enable_switch=true))
            x = [0.04, 150.0]
            u = [0.05, 0.0]
            function residual_at(unknowns)
                local_residual = zeros(6)
                local_jacobian = zeros(6, 6)
                NuriNetwork.evaluate!(local_residual, local_jacobian, device, view,
                    NuriNetwork.NetworkPoint(unknowns, x, u, 0.0), 1)
                return local_residual, local_jacobian
            end
            unknowns = [21.0, -1.5, 150.0, 3.0, 0.002, 0.3]
            residual, jacobian = residual_at(unknowns)
            for column in 1:6
                step = 1e-6
                shifted = copy(unknowns)
                shifted[column] += step
                @test (residual_at(shifted)[1] .- residual) ./ step ≈ jacobian[:, column] rtol = 1e-5 atol = 1e-8
            end
        end
    end

    @testset "4. Simscape 기록: $name" for name in ("md_step", "md_power", "md_loss", "md_efficiency",
            "md_overtorque", "md_switch")
        solver = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
        errors = ElectricalMotorDriveFixtures.motor_drive_errors(name, solver)[1]
        for column in keys(errors)
            if column == "speed_rad_per_s" || column == "limit_Nm"
                limit = 1e-9
            elseif column == "i_A"
                limit = 5e-7
            elseif column == "loss_W"
                limit = 5e-6
            else
                limit = 1e-7
            end
            @test errors[column] <= limit
        end
    end
end

@testset "313d Motor & Drive case file keys" begin
    drive = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "a",
        "type" => "motor_drive_system_level", "nodes" => ["p", "n", "r", "c"], "limit_model" => "torque_power",
        "loss_model" => "loss_table", "losses_W" => Any[Any[1, 2], Any[3, 4]], "loss_speeds_rad_s" => Any[0, 100],
        "loss_torques_N_m" => Any[0, 0.1], "enable_switch" => true, "time_constant_s" => 0.01), "motor_drive_system_level")
    @test drive isa MotorDriveSystemLevel
    @test drive.limit_model === :torque_power
    @test drive.loss_model === :loss_table
    @test drive.losses_W == [1.0 2.0; 3.0 4.0]
    @test drive.enable_switch
    @test drive.time_constant_s == 0.01
end

@testset "내부 관성이 없는 전동기의 축 반력과 전력 보존" begin
    @test_throws ArgumentError MotorDriveSystemLevel(; inertia_kg_m2=-1.0)
    for direction in (-1, 1)
        # ω = ±(20 + 100t), 한계 T = 5 − 0.1|ω|, 감쇠 λ = 0.01 N·m·s/rad.
        # 입력 6 N·m가 항상 한계보다 크다. 전동과 회생을 같은 회로로 검산한다.
        motor = MotorDriveSystemLevel(; inertia_kg_m2=0.0, damping_N_m_s_rad=0.01, instrumented=true,
            initial_torque_N_m=6.0, limit_speeds_rad_s=[0, 10, 30, 50], limit_torques_N_m=[5, 4, 2, 0])
        @test NuriNetwork.component_states(motor) == 1
        @test isempty(NuriNetwork.momentum_states(motor))
        network = PhysicalNetwork()
        add_component!(network, "supply", DCVoltageSource(; voltage_V=24), "supply", "ground")
        add_component!(network, "current", CurrentSensor(), "supply", "p")
        add_component!(network, "motor", motor, "p", "ground", "shaft", "ground")
        drive = ElectricalMotorDriveFixtures.DriveRampAcrossSource(20.0 * direction, 100.0 * direction)
        add_component!(network, "drive", drive, "drive", "ground")
        add_component!(network, "load", TorqueSensor(), "drive", "shaft")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "order", Constant(6.0))
        connect!(system, ("order", 1), ("net", 1))
        result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
            t_end=0.2, n_steps=20)
        values = result.outputs["net"]
        speeds = direction .* (20 .+ 100 .* result.t)
        torque = 5 .- 0.1 .* abs.(speeds)
        @test values[2, :] ≈ speeds
        @test values[5, :] ≈ torque
        @test values[7, :] ≈ 0.01 .* speeds .- torque
        @test values[6, :] ≈ 0.01 .* speeds.^2
        @test 24 .* values[1, :] ≈ torque .* speeds
        @test 24 .* values[1, :] .+ values[7, :] .* speeds ≈ values[6, :]
    end
end

@testset "선택한 토크 표와 속도 축의 점 수" begin
    for count in (3, 5)
        speeds = collect(range(0.0, 40.0; length=count))
        torques = collect(range(10.0, 0.0; length=count))
        drive = MotorDriveSystemLevel(; limit_speeds_rad_s=speeds, limit_torques_N_m=torques)
        @test NuriNetwork.motor_drive_torque_limit(drive, -15.0, 24.0, false) ≈ 6.25
        @test_throws ArgumentError NuriNetwork.motor_drive_torque_limit(drive, 15.0, 24.0, true)

        params = Dict{String, Any}("name" => "drive", "limit_speeds_rad_s" => speeds, "limit_torques_N_m" => torques)
        loaded = NuriNetwork.lane_component_from_params(params, "motor_drive_system_level")
        @test NuriNetwork.motor_drive_torque_limit(loaded, 15.0, 24.0, false) ≈ 6.25
        @test_throws ArgumentError MotorDriveSystemLevel(; limit_speeds_rad_s=speeds, limit_torques_N_m=torques,
            overtorque=true)
        boosted = MotorDriveSystemLevel(; limit_speeds_rad_s=speeds, limit_torques_N_m=torques,
            overtorque=true, intermittent_torques_N_m=2 .* torques)
        @test NuriNetwork.motor_drive_torque_limit(boosted, 15.0, 24.0, true) ≈ 12.5

        # 전압별 토크 표는 1차원 표와 관계없이 속도와 전압 축에 맞아야 한다.
        envelope = MotorDriveSystemLevel(; limit_model=:table_2d, limit_speeds_rad_s=speeds,
            limit_voltages_V=[12, 24], limit_torques_2d_N_m=hcat(torques, 2 .* torques))
        @test NuriNetwork.motor_drive_torque_limit(envelope, 15.0, 18.0, false) ≈ 9.375
        @test_throws ArgumentError MotorDriveSystemLevel(; limit_model=:table_2d, limit_speeds_rad_s=speeds)
        @test_throws ArgumentError MotorDriveSystemLevel(; limit_speeds_rad_s=speeds)
    end
end
