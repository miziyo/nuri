# 502p 압축성 실린더의 두 챔버 초기 체적과 압력 변화, 반대 방향 설치를 검사한다.
using NuriNetwork: LocalView, NetworkPoint, initial_states, composite_parts, state_derivatives!

@testset "502p 압축성 실린더" begin
    @test_throws ArgumentError SingleActingHydraulicCylinder(; area_m2=0)
    @test_throws ArgumentError DoubleActingHydraulicCylinder(; area_b_m2=Inf)
    @test_throws ArgumentError DoubleActingHydraulicCylinder(; dead_volume_b_m3=0)
    @test_throws ArgumentError DoubleActingHydraulicCylinder(; initial_pressure_b_Pa=-2e5)
    for make in (SingleActingHydraulicCylinder, DoubleActingHydraulicCylinder)
        @test_throws ArgumentError make(; initial_distance_m=-0.01)
        @test_throws ArgumentError make(; initial_distance_m=0.15)
        @test_throws ArgumentError make(; stroke_m=0.0)
        @test_throws ArgumentError make(; specific_heat_ratio=0)
        @test_throws ArgumentError make(; transition_m=0.0)
        @test_throws ArgumentError make(; stiffness_N_m=-1.0)
        @test_throws ArgumentError make(; orientation=:bad)
        single = make === SingleActingHydraulicCylinder
        for (orientation, direction) in ((:positive, 1.0), (:negative, -1.0))
            part = make(; orientation, initial_distance_m=0.03)
            @test length(NuriNetwork.composite_port_domains(part)) == (single ? 3 : 4)
            @test length(composite_parts(part)) == (single ? 3 : 4)
            @test part.stop.initial_position ≈ direction * 0.03
            @test part.stop.upper_bound - part.stop.lower_bound ≈ 0.1
            @test length(part.chambers) == (single ? 1 : 2)
            if single
                @test only(initial_states(composite_parts(part)[end][2])) ≈ direction * 0.03
            else
                @test sum(chamber.initial_displacement for chamber in part.chambers) ≈ 0.1
                @test part.chambers[1].orientation == -part.chambers[2].orientation
            end
            for (k, chamber) in enumerate(part.chambers)
                sign = k == 1 ? direction : -direction
                distance = k == 1 ? 0.03 : 0.07
                @test chamber.compressibility
                @test !chamber.displacement_input
                @test chamber.orientation == sign
                @test initial_states(chamber) ≈ [0.0, distance]
                view = LocalView([1, 2, 3], 4:4, 1:2, 1:0, 1:0, 1:0)
                for speed in (-0.025, 0.0, 0.025), pressure in (0.0, 1.3e6)
                    ratio, slope = NuriNetwork.hydraulic_density_ratio(chamber.fluid, pressure, 0.0, 1.4)
                    flow = ratio * (sign * chamber.displacement_factor) * speed
                    volume = 1e-4 + chamber.displacement_factor * distance
                    for extra in (-1e-5, 0.0, 1e-5)
                        point = NetworkPoint([pressure, speed, 0.0, flow + extra], [pressure, distance], Float64[], 0.0)
                        dx = zeros(2)
                        state_derivatives!(dx, chamber, view, point, nothing)
                        @test dx[2] == sign * speed
                        @test dx[1] * volume * slope ≈ extra atol=1e-18
                    end
                end
            end
        end
    end
end
