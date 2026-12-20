# 502n 마찰력과 쿠션의 동력 수지, 압력·속도 편미분, 간극 외삽을 확인한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, state_derivatives!

function hydraulic_cylinder_aux_system(component, values, x)
    view = LocalView([1, 2, 3, 4], 1:0, 1:1, 1:0, 1:0, 1:0)
    point = NetworkPoint(values, [x], Float64[], 0.0)
    residual = zeros(4)
    jacobian = zeros(4, 4)
    evaluate!(residual, jacobian, component, view, point, nothing)
    dx = zeros(1)
    if component isa CylinderCushionH
        state_derivatives!(dx, component, view, point, nothing)
    end
    return residual, jacobian, only(dx)
end

@testset "502n 실린더 마찰과 쿠션" begin
    @test_throws ArgumentError CylinderFrictionH(; preload_N=-1)
    @test_throws ArgumentError CylinderFrictionH(; coefficient_N_Pa=-1)
    @test_throws ArgumentError CylinderFrictionH(; breakaway_ratio=0.9)
    @test_throws ArgumentError CylinderFrictionH(; viscous_N_s_m=Inf)
    @test_throws ArgumentError CylinderFrictionH(; transition_s_m=NaN)
    @test_throws ArgumentError CylinderFrictionH(; threshold_m_s=0)
    @test_throws ArgumentError CylinderCushionH(; orientation=:bad)
    @test_throws ArgumentError CylinderCushionH(; orientation=:negative, initial_position_m=0.001)
    @test_throws ArgumentError CylinderCushionH(; initial_position_m=-0.001)
    @test_throws ArgumentError CylinderCushionH(; check_area_m2=1e-12)
    @test_throws ArgumentError CylinderCushionH(; opening_pressure_Pa=5e4)
    @test_throws ArgumentError CylinderCushionH(; variable_reynolds=0)
    @test_throws ArgumentError CylinderCushionH(; piston_area_m2=-1)
    @test_throws ArgumentError CylinderCushionH(; opening_m=[0.0, 0.01])
    @test_throws ArgumentError CylinderCushionH(; opening_m=[0, 0], area_m2=[1e-6, 2e-6])
    @test_throws ArgumentError CylinderCushionH(; opening_m=[0, 1], area_m2=[-1e-6, 2e-6])
    friction = CylinderFrictionH(; breakaway_ratio=1.5)
    cushion = CylinderCushionH()
    reverse = CylinderCushionH(; orientation=:negative, initial_position_m=-0.01)
    @test NuriNetwork.initial_states(reverse) == [-0.01]
    @test NuriNetwork.with_domain_parameters(cushion, (cushion.fluid,)) == cushion
    @test NuriNetwork.hydraulic_cushion_opening(cushion, -0.04) == 1e-12
    @test NuriNetwork.hydraulic_cushion_opening(cushion, -0.008) ≈ 3e-7
    @test NuriNetwork.hydraulic_cushion_opening(cushion, 0.0105) ≈ (9e-4 + 6e-7) / 2
    @test NuriNetwork.hydraulic_cushion_opening(cushion, 0.12) ≈ 9e-4
    for part in (friction, cushion, reverse)
        @test length(NuriNetwork.port_domains(part)) == 4
        @test !NuriNetwork.is_linear(part)
        @test NuriNetwork.component_states(part) == (part === friction ? 0 : 1)
        for (pa, pb, speed, x) in ((-1e4, 3e5, 0.02, -0.01), (2e6, -3e4, -0.1, 0.01),
                (3.01e6, 3e6, -2e-5, 0.0104), (3.1e6, 3e6, 3e-5, 0.002),
                (2e6, 2e6, 0.0, 0.012), (1.2e6, 1e6, 0.05, 0.09))
            values = [pa, pb, speed + 0.04, 0.04]
            flows, jacobian, dx = hydraulic_cylinder_aux_system(part, values, x)
            @test flows[3] == -flows[4]
            @test jacobian[3, :] == -jacobian[4, :]
            power = sum(flows .* values)
            @test power >= -1e-10
            if part isa CylinderCushionH
                @test dx ≈ speed
                @test isapprox(flows[1] + flows[2], part.signed_area_m2 * speed; atol=1e-15)
                @test flows[3] ≈ -part.signed_area_m2 * pa
                @test isapprox(power, -flows[2] * (pa - pb); atol=1e-10, rtol=1e-10)
            else
                @test all(iszero, flows[1:2])
                @test flows[3] * speed >= 0
                @test all(iszero, jacobian[1:2, :])
            end
            for i in 1:4
                delta = zeros(4)
                step = i <= 2 ? 0.02 : 1e-8
                delta[i] = step
                plus = first(hydraulic_cylinder_aux_system(part, values + delta, x))
                minus = first(hydraulic_cylinder_aux_system(part, values - delta, x))
                finite = (plus - minus) / (2 * step)
                for row in 1:4
                    @test isapprox(finite[row], jacobian[row, i]; atol=1e-12, rtol=2e-5)
                end
            end
        end
    end
end
