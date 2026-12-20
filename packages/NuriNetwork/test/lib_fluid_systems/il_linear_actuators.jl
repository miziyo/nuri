# 502e 양 끝에서 챔버 체적을 확인하고, 쿠션 전후의 마찰·누설 연결과 힘의 부호를 검사한다.
@testset "502e 직선 작동기 (IL)" begin
    for model in (SingleActingActuatorIL, DoubleActingActuatorIL)
        @test_throws ArgumentError model(; orientation=:unknown)
        @test_throws ArgumentError model(; stroke_m=0)
        @test_throws ArgumentError model(; initial_position_m=-0.01)
        @test_throws ArgumentError model(; orientation=:negative, initial_position_m=0.01)
        @test_throws ArgumentError model(; initial_position_m=0.101)
        @test_throws ArgumentError model(; stiffness_N_m=-1)
        @test_throws ArgumentError model(; damping_N_s_m=-1)
        @test_throws ArgumentError model(; transition_m=0)
        @test_throws ArgumentError model(; environment_pressure_Pa=-1)
        @test_throws ArgumentError model(; leakage=true, clearance_m=0)
        @test_throws ArgumentError model(; leakage=true, piston_length_m=-1)
        @test_throws ArgumentError model(; friction=true, preload_force_N=-1)
        @test_throws ArgumentError model(; leakage=1)
        @test_throws ArgumentError model(; unknown_key=1)
        @test model().parts[1][2].dynamic_compressibility
    end
    @test_throws ArgumentError SingleActingActuatorIL(; piston_area_m2=0)
    @test_throws ArgumentError SingleActingActuatorIL(; cushion=true, plunger_area_m2=0)
    @test_throws ArgumentError DoubleActingActuatorIL(; cushion_b=true, b_smoothing_factor=-1)
    @test_throws ArgumentError DoubleActingActuatorIL(; piston_area_b_m2=Inf)
    @test_throws ArgumentError DoubleActingActuatorIL(; dead_volume_a_m3=0)
    @test_throws ArgumentError DoubleActingActuatorIL(; initial_pressure_b_Pa=0)
    @test_throws ArgumentError DoubleActingActuatorIL(; same_fluid=false, leakage=true)
    for orientation in (:positive, :negative), travel in (0.0, 0.03, 0.1)
        direction = orientation === :positive ? 1.0 : -1.0
        start = travel * direction
        single = SingleActingActuatorIL(; orientation, initial_position_m=start)
        double = DoubleActingActuatorIL(; orientation, initial_position_m=start,
            piston_area_b_m2=0.007, initial_pressure_a_Pa=3e6, initial_pressure_b_Pa=1.2e6)
        @test length(single.parts) == 3
        @test length(double.parts) == 5
        @test single.parts[2][2].lower_bound == min(0.0, direction * 0.1)
        @test single.parts[2][2].upper_bound == max(0.0, direction * 0.1)
        @test initial_states(double.parts[4][2]) == [start]
        @test initial_states(double.parts[5][2]) == [start]
        chamber_a, chamber_b = double.parts[1][2], double.parts[2][2]
        @test initial_states(chamber_a) == [3e6, start]
        @test initial_states(chamber_b) == [1.2e6, start - direction * 0.1]
        @test chamber_a.interface.gain == direction * 0.01
        @test chamber_b.interface.gain == -direction * 0.007
        for (chamber, swept) in ((chamber_a, 0.01 * travel), (chamber_b, 0.007 * (0.1 - travel)))
            volume = chamber.dead_volume_m3 + chamber.interface.gain * chamber.initial_displacement
            @test volume ≈ 1e-5 + swept
            volume_rate = chamber.interface.gain * 0.02
            pressure = chamber.liquid_pressure_Pa
            density = NuriNetwork.liquid_density(chamber.fluid, pressure)
            view = LocalView([1, 2, 3], 4:4, 1:2, 1:0, 1:0, 1:0)
            point = NetworkPoint([pressure, 0.02, 0.0, density * volume_rate], initial_states(chamber), Float64[], 0.0)
            derivative = zeros(2)
            state_derivatives!(derivative, chamber, view, point, nothing)
            @test abs(derivative[1]) < 1e-8
            @test derivative[2] == 0.02
            residual = zeros(4)
            evaluate!(residual, zeros(4, 4), chamber, view, point, nothing)
            @test residual[2] == -residual[3]
            @test residual[2] * 0.02 ≈ -(pressure - 101325) * volume_rate
        end
        # 쿠션 양쪽의 독립적인 치수와 반대쪽 기계 방향을 검증한다.
        both = DoubleActingActuatorIL(; orientation, initial_position_m=start, friction=true, leakage=true,
            cushion_a=true, cushion_b=true, a_plunger_length_m=0.002, b_plunger_length_m=0.003)
        parts = Dict(name => (part, nodes) for (name, part, nodes) in both.parts)
        @test parts["cushion_a"][1].geometry.length_m == 0.002
        @test parts["cushion_b"][1].geometry.length_m == 0.003
        @test parts["cushion_a"][1].direction == direction
        @test parts["cushion_b"][1].direction == -direction
        @test parts["cushion_b"][1].start_m == start - direction * 0.1
        @test parts["friction"][2] == ("fluid_a", "fluid_b", 3, 4)
        @test parts["leakage"][2] == ("fluid_a", "fluid_b")
        @test parts["chamber_a"][2][1] == parts["cushion_a"][2][2]
        @test parts["chamber_b"][2][1] == parts["cushion_b"][2][2]
    end
    separate = DoubleActingActuatorIL(; same_fluid=false)
    @test length(separate.parts) == 4
    network = PhysicalNetwork()
    add_component!(network, "pair", separate, "a", "b", "rod", "ground")
    @test length(network.components) == 4
    @test_throws ArgumentError add_component!(network, "single", SingleActingActuatorIL(), "a", "b")
end
