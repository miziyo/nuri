# 501e 저압 관의 마찰 역함수, 높이 차 보상, 물성 전달과 미분을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function lp_pipe_system(c, pa, pb, heights=Float64[])
    inputs = 1:length(heights)
    view = LocalView([1, 2], 1:0, 1:0, inputs, 1:0, 1:0)
    point = NetworkPoint([pa, pb], Float64[], heights, 0.0)
    residual = zeros(2)
    jacobian = zeros(2, 2)
    evaluate!(residual, jacobian, c, view, point, nothing)
    return residual, jacobian
end

@testset "501e 저압 관" begin
    for model in (ResistivePipeLP, VariableElevationResistivePipeLP)
        @test_throws ArgumentError model(; gravity_m_s2=0)
        @test_throws ArgumentError model(; length_m=-1)
        @test_throws ArgumentError model(; diameter_m=0)
        @test_throws ArgumentError model(; added_length_m=-1)
        @test_throws ArgumentError model(; roughness_m=-1e-6)
        @test_throws ArgumentError model(; laminar_reynolds=4000)
        @test_throws ArgumentError model(; cross_section=:noncircular, shape_factor=0)
        @test_throws ArgumentError model(; cross_section=:noncircular, area_m2=NaN)
        @test NuriNetwork.with_domain_parameters(model(), (model().tube.fluid,)) == model()
        @test !NuriNetwork.is_linear(model())
        @test length(NuriNetwork.port_domains(model())) == 2
    end
    @test_throws ArgumentError ResistivePipeLP(; height_a_m=Inf)
    @test_throws ArgumentError ResistivePipeLP(; height_b_m=NaN)
    @test NuriNetwork.component_inputs(ResistivePipeLP()) == 0
    @test NuriNetwork.component_inputs(VariableElevationResistivePipeLP()) == 2
    variable = VariableElevationResistivePipeLP()
    for (za, zb) in ((0.0, 0.0), (-0.25, 1.5), (2.0, 0.5))
        fixed = ResistivePipeLP(; height_a_m=za, height_b_m=zb)
        head = fixed.tube.fluid.density_kg_m3 * fixed.gravity_m_s2 * (zb - za)
        @test first(lp_pipe_system(fixed, head, 0.0)) == zeros(2)
        for dp in (-1e6, -1.0, 0.0, 0.5, 1e6)
            pa = 2e6 + dp
            pb = 2e6
            flow, jacobian = lp_pipe_system(fixed, pa, pb)
            @test (flow, jacobian) == lp_pipe_system(variable, pa, pb, [za, zb])
            @test (flow, jacobian) == lp_pipe_system(variable, pa, pb, [za + 100, zb + 100])
            @test flow[1] == -flow[2]
            @test flow[1] * (dp - head) >= 0
            @test jacobian[1, :] == -jacobian[2, :]
            @test jacobian[1, 1] == -jacobian[1, 2] > 0
            plus = first(lp_pipe_system(fixed, pa + 0.01, pb))
            minus = first(lp_pipe_system(fixed, pa - 0.01, pb))
            @test isapprox((plus - minus) / 0.02, jacobian[:, 1]; rtol=1e-6)
        end
    end
    other = ResistivePipeLP(; cross_section=:noncircular, area_m2=2.3e-4, hydraulic_diameter_m=0.014,
        shape_factor=78, laminar_reynolds=1600, turbulent_reynolds=3600)
    for tube in (ResistivePipeLP().tube, other.tube)
        transition = tube.laminar_reynolds
        turbulent = tube.turbulent_reynolds
        scale = tube.area_m2 * tube.fluid.kinematic_viscosity_m2_s / tube.hydraulic_diameter_m
        for reynolds in (-1e5, -turbulent, -transition, -1, 0, 1e-6, 1, transition,
                (transition + turbulent) / 2, turbulent, 1e5)
            flow = scale * reynolds
            drop, slope = NuriNetwork.hydraulic_pipe_pressure(tube, flow)
            recovered, derivative = NuriNetwork.hydraulic_pipe_flow(tube, drop)
            @test isapprox(recovered, flow; rtol=1e-12)
            @test isapprox(derivative * slope, 1.0; rtol=1e-12)
            @test derivative > 0
        end
    end
end
