# 작업 313a: Generic Rotary·Linear Actuator를 PC Simscape 기록 (docs/problems/312z-pc-probe.md 4절)에 비교한다.
# 전체 7사례는 benchmarks/lib_electrical/bench_generic_actuator.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "generic_actuator_fixtures.jl"))

@testset "313a Generic Actuator" begin
    @testset "1. 매개변수" begin
        rotary = GenericRotaryActuator()
        # k = ((1/η − 1) T₁ ω₁ − P_b)/T₁², T₁ = T₀(2000 rpm) = 0.005 N·m.
        speed_rad_s = 2000 * pi / 30
        @test rotary.loss_coefficient ≈ ((1 / 0.8 - 1) * 0.005 * speed_rad_s - 0.1) / 0.005^2
        @test rotary.pwm
        @test NuriNetwork.port_domains(rotary)[3] == MechanicalRotational
        @test NuriNetwork.component_guards(rotary) == 1
        @test NuriNetwork.component_guards(GenericRotaryActuator(; current_model=:average)) == 0
        linear = GenericLinearActuator()
        @test linear.loss_coefficient ≈ ((1 / 0.7 - 1) * 0.5 * 20 - 2) / 0.5^2
        @test NuriNetwork.port_domains(linear)[4] == MechanicalTranslational
        @test linear.inertia == 0.1
        @test_throws ArgumentError GenericRotaryActuator(; current_model=:other)
        @test_throws ArgumentError GenericRotaryActuator(; speeds_rad_s=[1, 0])
        @test_throws ArgumentError GenericRotaryActuator(; speeds_rad_s=[0, 1, 2])
        @test_throws ArgumentError GenericRotaryActuator(; efficiency_percent=100)
        @test_throws ArgumentError GenericRotaryActuator(; base_power_W=10)
        @test_throws ArgumentError GenericLinearActuator(; mass_kg=0)
    end

    @testset "2. 전류와 토크 식" begin
        average = GenericRotaryActuator(; current_model=:average)
        pwm = GenericRotaryActuator()
        rated_torque = 0.025 - 1e-5 * (-50 * 30 / pi)
        torque, power_W = NuriNetwork.generic_actuator_torque(average, -20.0, 50.0)
        # s = −1: T = −T₀(−ω) |V|/V_r, P₀ = −ω T₀(−ω) + k T₀(−ω)².
        @test torque ≈ -rated_torque * 20 / 12
        @test power_W ≈ -50 * rated_torque + average.loss_coefficient * rated_torque^2
        @test NuriNetwork.generic_actuator_current(average, -20.0, 50.0, 0)[1] ≈ -(power_W + 0.1) / 12
        @test NuriNetwork.generic_actuator_current(average, 0.0, 50.0, 0)[1] == 0
        @test NuriNetwork.generic_actuator_current(pwm, -20.0, 50.0, 0)[1] ≈ -power_W / 12 - 0.1 * 20 / 144
        @test NuriNetwork.generic_actuator_current(pwm, 3.0, 50.0, 1)[1] ≈ 0.1 * 3 / 144
        # 표 밖은 끝 구간 기울기로 늘린다.
        table = GenericRotaryActuator(; speeds_rad_s=[0, 100], torques_N_m=[1, 0.5], efficiency_speed_rad_s=50)
        @test NuriNetwork.generic_actuator_torque(table, 12.0, 200.0)[1] ≈ 0.0
        @test NuriNetwork.generic_actuator_torque(table, 12.0, -100.0)[1] ≈ 1.5
    end

    @testset "3. 야코비안 (차분 비교)" begin
        view = NuriNetwork.LocalView([1, 2, 3, 4], 5:5, 1:1, 1:0, 1:0, 1:1)
        for (device, mode) in ((GenericRotaryActuator(), 0), (GenericRotaryActuator(), 1),
                (GenericLinearActuator(; current_model=:average), 0))
            x = [37.0]
            function residual_at(z)
                local_residual = zeros(5)
                local_jacobian = zeros(5, 5)
                NuriNetwork.evaluate!(local_residual, local_jacobian, device, view,
                    NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), mode)
                return local_residual, local_jacobian
            end
            z = [mode == 0 ? 9.0 : 4.0, -1.5, 40.0, 3.0, 0.02]
            residual, jacobian = residual_at(z)
            for j in 1:5
                step = 1e-6
                shifted = copy(z)
                shifted[j] += step
                @test (residual_at(shifted)[1] .- residual) ./ step ≈ jacobian[:, j] rtol = 1e-5 atol = 1e-9
            end
        end
    end

    @testset "4. Simscape 기록: $name" for name in ("ga_r_pwm", "ga_r_voltage_pwm", "ga_l_speed", "ga_r_free")
        solver = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
        errors = ElectricalGenericActuatorFixtures.generic_actuator_errors(name, solver)[1]
        for column in keys(errors)
            limit = (name == "ga_r_free" && startswith(column, "speed")) ? 2e-8 : 1e-9
            @test errors[column] <= limit
        end
    end
end

@testset "313a Generic Actuator case file keys" begin
    rotary = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "a",
        "type" => "generic_rotary_actuator", "nodes" => ["p", "n", "r", "c"], "rated_voltage_V" => 24,
        "current_model" => "average", "inertia_kg_m2" => 2e-4), "generic_rotary_actuator")
    @test rotary isa EEGenericActuator
    @test rotary.rated_voltage_V == 24
    @test !rotary.pwm
    @test rotary.inertia == 2e-4
    linear = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "a",
        "type" => "generic_linear_actuator", "nodes" => ["p", "n", "r", "c"], "mass_kg" => 0.5,
        "speeds_m_s" => Any[0, 10], "forces_N" => Any[3, 0], "efficiency_speed_m_s" => 5), "generic_linear_actuator")
    @test linear.linear
    @test linear.inertia == 0.5
    @test linear.torques == [3.0, 0.0]
end
