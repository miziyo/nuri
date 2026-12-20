# 500j 압력 반전과 층류 천이를 지나는 유량·기울기 및 굽은 관의 역함수를 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function hydraulic_fitting_system(component, pa, pb)
    view = LocalView([1, 2], 1:0, 1:0, 1:0, 1:0, 1:0)
    point = NetworkPoint([pa, pb], Float64[], Float64[], 0.0)
    residual = zeros(2)
    jacobian = zeros(2, 2)
    evaluate!(residual, jacobian, component, view, point, nothing)
    return residual, jacobian
end

@testset "500j 구형 유압 이음" begin
    for model in (LocalResistanceH, ElbowH, SuddenAreaChangeH, GradualAreaChangeH)
        @test_throws ArgumentError model(; laminar_spec=:bad)
        @test_throws ArgumentError model(; laminar_pressure_ratio=1)
        @test_throws ArgumentError model(; laminar_spec=:reynolds, critical_reynolds=0)
        @test NuriNetwork.with_domain_parameters(model(), (model().fluid,)) == model()
    end
    for model in (GradualAreaChangeH, SuddenAreaChangeH)
        @test_throws ArgumentError model(; large_diameter_m=0.01)
        @test_throws ArgumentError model(; small_diameter_m=0.03)
        @test_throws ArgumentError model(; correction=0)
    end
    @test_throws ArgumentError LocalResistanceH(; area_m2=0)
    @test_throws ArgumentError LocalResistanceH(; forward_loss=Inf)
    @test_throws ArgumentError LocalResistanceH(; reverse_loss=-1)
    @test_throws ArgumentError GradualAreaChangeH(; angle_deg=0)
    @test_throws ArgumentError ElbowH(; angle_deg=95)
    @test_throws ArgumentError ElbowH(; elbow_type=:other)
    @test_throws ArgumentError PipeBendH(; radius_m=0)
    @test_throws ArgumentError PipeBendH(; roughness_m=-1)
    @test_throws ArgumentError PipeBendH(; angle_deg=181)
    @test_throws ArgumentError PipeBendH(; critical_reynolds=0)
    @test SuddenAreaChangeH().forward_loss ≈ 0.75^2
    @test SuddenAreaChangeH().reverse_loss ≈ 0.5 * 0.75^0.75
    @test GradualAreaChangeH(; angle_deg=45).forward_loss ≈ 0.75^2 * 2.6 * sind(22.5)
    @test ElbowH(; elbow_type=:miter).forward_loss ≈ 0.029 * 60

    fittings = (LocalResistanceH(; forward_loss=1.4, reverse_loss=2.75), ElbowH(), SuddenAreaChangeH(),
        GradualAreaChangeH(), GradualAreaChangeH(; laminar_spec=:reynolds, angle_deg=76),
        ElbowH(; elbow_type=:miter, laminar_spec=:reynolds), PipeBendH())
    for component in fittings
        @test length(NuriNetwork.port_domains(component)) == 2
        @test !NuriNetwork.is_linear(component)
        for drop in (-8e5, -2100.0, -50.0, 0.0, 12.0, 1300.0, 1.5e6)
            pa = 2e6 + drop
            pb = 2e6
            residual, jacobian = hydraulic_fitting_system(component, pa, pb)
            @test residual[1] == -residual[2]
            @test sign(residual[1]) == sign(drop)
            @test jacobian[1, :] == -jacobian[2, :]
            @test jacobian[1, 1] > 0
            @test jacobian[1, 2] < 0
            for i in 1:2
                step = max(0.001, abs(drop) * 1e-6)
                da = i == 1 ? step : 0.0
                db = i == 2 ? step : 0.0
                plus = first(hydraulic_fitting_system(component, pa + da, pb + db))
                minus = first(hydraulic_fitting_system(component, pa - da, pb - db))
                @test isapprox((plus - minus) / (2 * step), jacobian[:, i]; rtol=1e-6)
            end
        end
    end
    for bend in (PipeBendH(), PipeBendH(; radius_m=0.09, diameter_m=0.02, angle_deg=105, roughness_m=5e-5))
        @test NuriNetwork.with_domain_parameters(bend, (bend.tube.fluid,)) == bend
        scale = bend.tube.area_m2 * bend.tube.fluid.kinematic_viscosity_m2_s / bend.tube.hydraulic_diameter_m
        for reynolds in (-2e5, -4000, -3000, -2000, -1, 0, 1e-8, 1, 2000, 3000, 4000, 2e5)
            flow = reynolds * scale
            drop, slope = NuriNetwork.hydraulic_bend_pressure(bend, flow)
            recovered, derivative = NuriNetwork.hydraulic_bend_flow(bend, drop)
            @test recovered ≈ flow rtol=1e-12
            @test derivative * slope ≈ 1.0 rtol=1e-12
            @test drop * flow >= 0
        end
    end
end
