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
