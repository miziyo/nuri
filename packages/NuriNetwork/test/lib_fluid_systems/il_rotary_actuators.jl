# 회전 작동기의 방향, 압력 부호, 반대쪽 챔버 체적과 물성 연결을 검증한다.
@testset "502d 회전 작동기" begin
    for model in (SingleActingRotaryActuatorIL, DoubleActingRotaryActuatorIL)
        @test_throws ArgumentError model(; orientation=:left)
        @test_throws ArgumentError model(; stroke_rad=0)
        @test_throws ArgumentError model(; initial_angle_rad=-1)
        @test_throws ArgumentError model(; orientation=:negative, initial_angle_rad=1)
        @test_throws ArgumentError model(; stroke_rad=4, initial_angle_rad=4.001)
        @test_throws ArgumentError model(; stiffness_N_m_rad=-1)
        @test_throws ArgumentError model(; damping_N_m_s_rad=-1)
        @test_throws ArgumentError model(; transition_rad=0)
        @test_throws ArgumentError model(; environment_pressure_Pa=-1)
        @test_throws ArgumentError model(; stop_model=:unknown)
        @test model().chambers[1].dynamic_compressibility
    end
    @test_throws ArgumentError SingleActingRotaryActuatorIL(; volume_displacement_m3_rad=0)
    @test_throws ArgumentError DoubleActingRotaryActuatorIL(; displacement_b_m3_rad=Inf)
    @test_throws ArgumentError DoubleActingRotaryActuatorIL(; dead_volume_a_m3=0)
    @test_throws ArgumentError DoubleActingRotaryActuatorIL(; initial_pressure_b_Pa=0)
    for orientation in (:positive, :negative), angle in (0.0, 1.0, 5.0)
        direction = orientation === :positive ? 1.0 : -1.0
        start = angle * direction
        single = SingleActingRotaryActuatorIL(; orientation, initial_angle_rad=start)
        double = DoubleActingRotaryActuatorIL(; orientation, initial_angle_rad=start,
            displacement_b_m3_rad=7e-5, initial_pressure_a_Pa=3e6, initial_pressure_b_Pa=1.2e6)
        @test length(NuriNetwork.composite_parts(single)) == 3
        @test length(NuriNetwork.composite_parts(double)) == 5
        @test single.stop.lower_bound == min(0.0, direction * 5)
        @test single.stop.upper_bound == max(0.0, direction * 5)
        @test initial_states(double.stop) == [start]
        chamber_a, chamber_b = double.chambers
        @test initial_states(chamber_a) == [3e6, start]
        @test initial_states(chamber_b) == [1.2e6, start - direction * 5]
        @test chamber_a.interface.gain == direction * 1e-4
        @test chamber_b.interface.gain == -direction * 7e-5
        @test chamber_b.dead_volume_m3 + chamber_b.interface.gain * chamber_b.initial_displacement ≈
            1e-5 + 7e-5 * (5 - angle)
        for chamber in double.chambers
            # 누설이 없고 유입 질량과 체적 변화가 같으면 압력은 일정하다.
            speed = 0.2
            pressure = chamber.liquid_pressure_Pa
            density = NuriNetwork.liquid_density(chamber.fluid, pressure)
            # 체적 변화율을 먼저 한 번 반올림한 뒤 밀도를 곱해 정확히 같은 질량 유량을 공급한다.
            swept_rate = chamber.interface.gain * speed
            flow = density * swept_rate
            view = LocalView([1, 2, 3], 4:4, 1:2, 1:0, 1:0, 1:0)
            point = NetworkPoint([pressure, speed, 0.0, flow], initial_states(chamber), Float64[], 0.0)
            derivative = zeros(2)
            state_derivatives!(derivative, chamber, view, point, nothing)
            @test abs(derivative[1]) < 1e-8
            @test derivative[2] == speed
            # 축을 고정하면 유입 질량은 전부 압력 상승에 쓰인다.
            fixed = NetworkPoint([pressure, 0.0, 0.0, abs(flow)], initial_states(chamber), Float64[], 0.0)
            state_derivatives!(derivative, chamber, view, fixed, nothing)
            volume = chamber.dead_volume_m3 + chamber.interface.gain * chamber.initial_displacement
            slope = NuriNetwork.liquid_density_derivative(chamber.fluid, pressure)
            @test derivative[1] > 0
            @test volume * slope * derivative[1] ≈ abs(flow)
            @test derivative[2] == 0
            residual = zeros(4)
            evaluate!(residual, zeros(4, 4), chamber, view, point, nothing)
            @test residual[2] == -residual[3]
            @test residual[2] * speed ≈ -(pressure - 101325) * flow / density
        end
    end
    separate = DoubleActingRotaryActuatorIL(; same_fluid=false)
    @test length(NuriNetwork.composite_parts(separate)) == 4
    network = PhysicalNetwork()
    add_component!(network, "pair", separate, "a", "b", "rotor", "ground")
    @test length(network.components) == 4
    @test_throws ArgumentError add_component!(network, "single", SingleActingRotaryActuatorIL(), "a", "b")
end
