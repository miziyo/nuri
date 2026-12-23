# 작업 502d: 회전 관, 원심 힘, 회전 단동 작동기 (IL)의 매개변수, 식, 펼친 회로, 독립 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "rotating_actuators_fixtures.jl"))
using .RotatingActuatorsFixtures

@testset "502d. 회전 단동 작동기 (IL)" begin
    fluid = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
    @testset "1. 매개변수" begin
        channel = RotatingChannelIL(; radius_B_m=0.04)
        @test channel.radius_B_m == 0.04
        @test channel.channel_area_m2 == 1e-3
        @test_throws ArgumentError RotatingChannelIL(; channel_area_m2=0)
        force = RotatingCylinderForceIL(; orientation=:negative)
        @test force.orientation == -1.0
        @test_throws ArgumentError RotatingCylinderForceIL(; fluid_radius_m=0.2)
        # r_p는 √((r_i² + r_o²)/2) ≈ 0.0791 m보다 작아야 한다.
        @test_throws ArgumentError RotatingCylinderForceIL(; fluid_radius_m=0.08)
        @test_throws ArgumentError RotatingCylinderForceIL(; inner_radius_m=0.1)
        actuator = RotatingSingleActingActuatorIL(; stroke_m=0.2)
        @test actuator.actuator.chambers[1].displacement_factor ≈ π * (0.1^2 - 0.05^2)
        @test actuator.actuator.hard_stop.upper_bound == 0.2
        @test actuator.rotation.channel.radius_B_m == 0.06
    end

    @testset "2. 식" begin
        # 흐름이 없으면 B 압력은 A보다 ρ(p_A) W² r_B²/2 높다. 저항은 p_A + P와 p_B 사이다.
        speed = 200.0
        radius = 0.05
        p_a = 2e5
        lift = NuriNetwork.liquid_density(fluid, p_a) * speed^2 * radius^2 / 2
        flow, slope_a, slope_b = NuriNetwork.rotating_channel_flow(fluid, 1e-4, 0.64, 150, radius, p_a, p_a + lift, speed)
        @test abs(flow) < 1e-12
        # 기울기는 수치 미분과 같다.
        step = 1.0
        flow_plus, _, _ = NuriNetwork.rotating_channel_flow(fluid, 1e-4, 0.64, 150, radius, p_a + step, p_a, speed)
        flow_minus, _, _ = NuriNetwork.rotating_channel_flow(fluid, 1e-4, 0.64, 150, radius, p_a - step, p_a, speed)
        _, slope_center, _ = NuriNetwork.rotating_channel_flow(fluid, 1e-4, 0.64, 150, radius, p_a, p_a, speed)
        @test (flow_plus - flow_minus) / (2 * step) ≈ slope_center rtol = 1e-6
        force, _ = NuriNetwork.rotating_cylinder_force(fluid, 0.1, 0.05, 0.06, 101325, 100.0)
        density = NuriNetwork.liquid_density(fluid, 101325)
        @test force ≈ density * π * 100.0^2 / 4 * (0.1^4 - 0.05^4 - 2 * 0.06^2 * (0.1^2 - 0.05^2))
    end

    @testset "3. 펼친 회로" begin
        network = PhysicalNetwork()
        indices = add_component!(network, "act", RotatingSingleActingActuatorIL(), "a", "r", "c")
        @test network.names[indices] == ["act/rotation", "act/actuator/A", "act/actuator/stop"]
    end

    @testset "4. 독립 기준해" begin
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for name in ROTATING_ACTUATORS_MODELS
            reference = rotating_actuators_reference(name)
            result = simulate(build_rotating_actuators_system(name), method; t_end=ROTATING_ACTUATORS_END_S,
                n_steps=ROTATING_ACTUATORS_STEPS)
            @test rotating_actuators_relative_error(result.outputs["net"], reference.outputs) < 2e-9
        end
    end
end
