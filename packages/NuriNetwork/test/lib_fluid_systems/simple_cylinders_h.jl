# 502o 비탄성 끝단, 반대 방향 설치, 포트 유량과 동력 수지를 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, component_outputs!, state_derivatives!

function simple_hydraulic_values(component, values, x)
    nodes = collect(eachindex(values))
    view = LocalView(nodes, 1:0, 1:1, 1:0, 1:1, 1:0)
    point = NetworkPoint(values, [x], Float64[], 0.0)
    residual = zeros(length(nodes))
    jacobian = zeros(length(nodes), length(nodes))
    evaluate!(residual, jacobian, component, view, point, nothing)
    dx = zeros(1)
    state_derivatives!(dx, component, view, point, nothing)
    if component isa SingleActingHydraulicCylinderSimple
        output = zeros(1)
        component_outputs!(output, component, view, point, nothing)
        @test only(output) == x
    end
    return residual, jacobian, only(dx)
end

@testset "502o 단순 실린더" begin
    @test_throws ArgumentError SingleActingHydraulicCylinderSimple(; area_m2=0)
    @test_throws ArgumentError DoubleActingHydraulicCylinderSimple(; area_b_m2=-0.01)
    for make in (SingleActingHydraulicCylinderSimple, DoubleActingHydraulicCylinderSimple)
        @test_throws ArgumentError make(; initial_distance_m=-0.1)
        @test_throws ArgumentError make(; initial_distance_m=0.11)
        @test_throws ArgumentError make(; stroke_m=0)
        @test_throws ArgumentError make(; penetration_N_s_m2=0)
        @test_throws ArgumentError make(; penetration_N_s_m2=Inf)
        @test_throws ArgumentError make(; orientation=:bad)
        single = make === SingleActingHydraulicCylinderSimple
        pressures = single ? [2.5e6] : [2.5e6, 3.0e6]
        for (orientation, direction) in ((:positive, 1.0), (:negative, -1.0))
            component = make(; orientation, initial_distance_m=0.05, penetration_N_s_m2=2e6)
            @test NuriNetwork.initial_states(component) == [0.05 * direction]
            @test NuriNetwork.component_states(component) == 1
            @test NuriNetwork.component_outputs(component) == (single ? 1 : 0)
            @test length(NuriNetwork.port_domains(component)) == length(pressures) + 2
            @test !NuriNetwork.is_linear(component)
            for (distance, speed, depth) in ((0.0, -0.02, 0.0), (0.03, 0.04, 0.0),
                    (0.10, 0.01, 0.0), (0.11, -0.03, 0.0), (0.11, 0.05, 0.01),
                    (-0.02, 0.03, 0.0), (-0.02, -0.05, 0.02))
                values = [pressures; direction * speed + 0.13; 0.13]
                x = direction * distance
                flows, jacobian, dx = simple_hydraulic_values(component, values, x)
                @test dx ≈ speed * direction
                @test flows[end] == -flows[end - 1]
                @test flows[1] ≈ speed * (single ? 5e-4 : 1e-3)
                if !single
                    @test flows[2] ≈ -speed * 5e-4
                end
                @test sum(values .* flows) ≈ 2e6 * depth * speed^2 atol=1e-10
                @test jacobian * values ≈ flows
                @test jacobian[end - 1, end - 1] ≈ 2e6 * depth
                @test jacobian[end - 1, :] == -jacobian[end, :]
            end
        end
    end
end
