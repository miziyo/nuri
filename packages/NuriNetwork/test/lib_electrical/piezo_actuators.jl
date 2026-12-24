# 작업 313a: Piezo Linear·Rotary Actuator를 PC Simscape 기록 (docs/problems/312z-pc-probe.md 5절)에 비교한다.
# 전체 11사례는 benchmarks/lib_electrical/bench_piezo_actuator.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "piezo_actuator_fixtures.jl"))

@testset "313a Piezo Actuator" begin
    @testset "1. 매개변수" begin
        linear = PiezoLinearActuator()
        # 기본 직선형은 b = 0, a = F_m/v_m = 1 N·s/m.
        @test abs(linear.quadratic_coefficient) <= 1e-12
        @test linear.linear_coefficient ≈ 1.0
        @test NuriNetwork.component_inputs(linear) == 2
        @test NuriNetwork.component_outputs(linear) == 2
        @test NuriNetwork.port_domains(linear)[1] == MechanicalTranslational
        rotary = PiezoRotaryActuator()
        rated = 100 * pi / 30
        maximum_speed = 160 * pi / 30
        quadratic = (1 * (1 - rated / maximum_speed) - 0.5) / (rated * (rated - maximum_speed))
        @test rotary.quadratic_coefficient ≈ quadratic
        @test rotary.linear_coefficient ≈ 1 / maximum_speed - quadratic * maximum_speed
        @test NuriNetwork.port_domains(rotary)[2] == MechanicalRotational
        @test_throws ArgumentError PiezoLinearActuator(; rated_speed_m_s=0.2)
        @test_throws ArgumentError PiezoLinearActuator(; mass_kg=0)
        @test_throws ArgumentError PiezoRotaryActuator(; threshold_speed_rad_s=0)
        @test_throws ArgumentError NuriNetwork.piezo_drive(linear, 0.0, 5.7, 0.0)
    end

    @testset "2. 구동력, 전류, 마찰 식" begin
        linear = PiezoLinearActuator()
        # 공진, 정격 전압, v = −0.1 m/s: F_e = 0.15 + 0.1 = 0.25 N은 한계 0.15 N에서 잘린다.
        force, current_A = NuriNetwork.piezo_drive(linear, 92e3, 5.7, -0.1)
        @test force ≈ 0.15
        motional_A = 0.25 * 0.15 / (2 * 5.7)
        @test current_A ≈ hypot(motional_A, 2pi * 92e3 * 5e-9 * 5.7)
        # 음의 전압은 방향을 바꾼다.
        @test NuriNetwork.piezo_drive(linear, 92e3, -5.7, 0.05)[1] ≈ -NuriNetwork.piezo_drive(linear, 92e3, 5.7, -0.05)[1]
        # 마찰: v_th 위는 Stribeck꼴 + 점성, 아래는 원점까지 직선 (v_th에서 이어진다).
        @test NuriNetwork.piezo_friction(linear, -0.05) ≈ -(0.15 + 0.15 * exp(-5) + 0.01 * 0.05)
        threshold = linear.threshold_speed
        @test NuriNetwork.piezo_friction(linear, threshold / 2) ≈ NuriNetwork.piezo_friction(linear, threshold) / 2
        @test NuriNetwork.piezo_friction(linear, prevfloat(threshold)) ≈ NuriNetwork.piezo_friction(linear, threshold)
        @test NuriNetwork.piezo_friction(linear, 0.0) == 0
    end

    @testset "3. 야코비안 (차분 비교)과 모드" begin
        device = PiezoRotaryActuator()
        view = NuriNetwork.LocalView([1, 2], 3:3, 1:1, 1:2, 1:2, 1:1)
        x = [3.0]
        u = [40e3, 100.0]
        function residual_at(z)
            local_residual = zeros(3)
            local_jacobian = zeros(3, 3)
            NuriNetwork.evaluate!(local_residual, local_jacobian, device, view, NuriNetwork.NetworkPoint(z, x, u, 0.0), 0)
            return local_residual, local_jacobian
        end
        z = [5.0, 1.0, 0.3]
        residual, jacobian = residual_at(z)
        for j in 1:3
            step = 1e-6
            shifted = copy(z)
            shifted[j] += step
            @test (residual_at(shifted)[1] .- residual) ./ step ≈ jacobian[:, j] rtol = 1e-6 atol = 1e-9
        end
        point = NuriNetwork.NetworkPoint(z, x, u, 0.0)
        @test NuriNetwork.settled_mode(device, view, point, 1) == 0
        @test NuriNetwork.settled_mode(device, view, NuriNetwork.NetworkPoint(z, x, [40e3, 0.0], 0.0), 0) == 1
        # 전압 1 mV만 있어도 마찰은 없다 (구동 식, 아주 작은 힘).
        @test NuriNetwork.settled_mode(device, view, NuriNetwork.NetworkPoint(z, x, [40e3, 1e-3], 0.0), 1) == 0
        @test abs(NuriNetwork.piezo_drive(device, 40e3, 1e-3, 0.0)[1]) < 1e-4
    end

    @testset "4. Simscape 기록: $name" for name in ("pz_l_speed", "pz_l_hold", "pz_r_voltage", "pz_r_free")
        solver = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
        errors, values, record = ElectricalPiezoActuatorFixtures.piezo_actuator_errors(name, solver)
        for column in keys(errors)
            limit = 1e-9
            if name == "pz_r_free"
                limit = startswith(column, "speed") ? 5e-7 * maximum(abs, record[column]) : 1e-8
            end
            @test errors[column] <= limit
        end
    end
end

@testset "313a Piezo Actuator case file keys" begin
    linear = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "p", "type" => "piezo_linear_actuator",
        "nodes" => ["r", "c"], "resonance_frequency_Hz" => 50e3, "mass_kg" => 1e-3), "piezo_linear_actuator")
    @test linear isa EEPiezoActuator
    @test linear.resonance_Hz == 50e3
    @test linear.inertia == 1e-3
    rotary = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "p", "type" => "piezo_rotary_actuator",
        "nodes" => ["r", "c"], "holding_torque_N_m" => 2, "rated_voltage_V" => 100), "piezo_rotary_actuator")
    @test !rotary.linear
    @test rotary.holding_force == 2
    @test rotary.rated_voltage_V == 100
end
