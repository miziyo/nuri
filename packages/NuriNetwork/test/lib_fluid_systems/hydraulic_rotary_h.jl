# 502q 회전 작동기의 압력 토크, 설치 방향, 누설 유량·동력과 하우징 기준을 확인한다.
using NuriNetwork: LocalView, NetworkPoint, composite_parts, initial_states, evaluate!

@testset "502q 유압 회전 작동기" begin
    @test_throws ArgumentError SingleActingRotaryActuatorH(; displacement_m3_rad=0)
    @test_throws ArgumentError DoubleActingRotaryActuatorH(; dead_volume_b_m3=0)
    for make in (SingleActingRotaryActuatorH, DoubleActingRotaryActuatorH)
        @test_throws ArgumentError make(; initial_distance_rad=-0.01)
        @test_throws ArgumentError make(; initial_distance_rad=6.0)
        @test_throws ArgumentError make(; leakage_m3_Pa_s=-1e-14)
        @test_throws ArgumentError make(; leakage_m3_Pa_s=NaN)
        @test_throws ArgumentError make(; specific_heat_ratio=0.8)
        @test_throws ArgumentError make(; damping_N_m_s_rad=-1.0)
        @test_throws ArgumentError make(; transition_rad=0)
        @test_throws ArgumentError make(; orientation=:bad)
        single = make === SingleActingRotaryActuatorH
        count = single ? 1 : 2
        for (orientation, direction) in ((:positive, 1.0), (:negative, -1.0))
            actuator = make(; orientation, initial_distance_rad=1.2, stroke_rad=2.0)
            @test length(NuriNetwork.composite_port_domains(actuator)) == count + 1
            @test length(composite_parts(actuator)) == count + 3
            @test actuator.stop.initial_position ≈ direction * 1.2
            @test length(actuator.chambers) == count
            @test composite_parts(actuator)[end][3] == ("case",)
            for (k, chamber) in enumerate(actuator.chambers)
                sign = k == 1 ? direction : -direction
                @test chamber.compressibility
                @test chamber.orientation == sign
                @test initial_states(chamber) ≈ [0.0, k == 1 ? 1.2 : 0.8]
                view = LocalView([1, 2, 3], 4:4, 1:2, 1:0, 1:0, 1:0)
                point = NetworkPoint([2e6, 0.2, 0.0, 0.0], [2e6, 0.3], Float64[], 0.0)
                residual = zeros(4)
                evaluate!(residual, zeros(4, 4), chamber, view, point, nothing)
                @test residual[2] ≈ -sign * 90
                @test residual[2] == -residual[3]
            end
        end
        for gain in (0.0, 1e-14, 3e-12)
            part = make(; leakage_m3_Pa_s=gain)
            leak = composite_parts(part)[count + 1][2]
            for (pa, pb) in ((0.0, 0.0), (1e6, 3e6), (2e6, 2e6), (3e6, 1e6), (-3e4, 2e5))
                values = single ? [pa] : [pa, pb]
                view = LocalView(collect(1:count), 1:0, 1:0, 1:0, 1:0, 1:0)
                point = NetworkPoint(values, Float64[], Float64[], 0.0)
                flow = zeros(count)
                jacobian = zeros(count, count)
                evaluate!(flow, jacobian, leak, view, point, nothing)
                drop = single ? pa : pa - pb
                @test flow[1] ≈ gain * drop
                @test jacobian * values ≈ flow atol=1e-20
                @test sum(flow .* values) ≈ gain * drop^2
                @test sum(flow .* values) >= 0
                if !single
                    @test sum(flow) == 0
                    @test jacobian[1, :] == -jacobian[2, :]
                end
            end
        end
    end
end
