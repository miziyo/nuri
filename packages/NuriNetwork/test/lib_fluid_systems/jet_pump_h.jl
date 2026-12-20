# 503m 노즐, 흡입부, 디퓨저의 원래 압력식과 유량, 야코비안을 검증한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, with_domain_parameters, component_outputs!,
    JacobianPatternRecorder

@testset "503m 유압 제트 펌프" begin
    @test_throws ArgumentError JetPumpH(; model=:unknown)
    @test_throws ArgumentError JetPumpH(; nozzle_area_m2=4e-4)
    @test_throws ArgumentError JetPumpH(; throat_area_m2=0)
    @test_throws ArgumentError JetPumpH(; throat_loss=-1)
    @test_throws ArgumentError JetPumpH(; diffuser_ratio=1.01)
    fluid = HydraulicFluid(; density_kg_m3=870, air_fraction=0)
    pump = with_domain_parameters(JetPumpH(), [fluid, fluid, fluid])
    view = LocalView([1, 2, 3], 1:0, 1:0, 1:0, 1:0, 1:0)
    z = fill(3e5, 3)
    point = NetworkPoint(z, Float64[], Float64[], 0.0)
    residual = zeros(3)
    pattern = JacobianPatternRecorder(Int[], Int[])
    evaluate!(residual, pattern, pump, view, point, nothing)
    @test iszero(residual)
    @test length(Set(zip(pattern.rows, pattern.columns))) == 9
    @test isnothing(component_outputs!(Float64[], pump, view, point, nothing))
    for (pa, ps, pp) in ((2e5, 3e5, 3e5), (3e5, 2e5, 3e5), (1e6, 2.9e5, 3e5), (2e6, 2.5e5, 3e5))
        z .= (pa, ps, pp)
        @test_throws DomainError component_outputs!(Float64[], pump, view, point, nothing)
    end
    for (pa, ps) in ((5e5, 3e5), (4e5, 3.1e5), (4e5, 2.1e5), (4e5, 1e5), (4e5, 0.0), (3.00005e5, 3e5))
        z .= (pa, ps, 3e5)
        jacobian = zeros(3, 3)
        fill!(residual, 0.0)
        evaluate!(residual, jacobian, pump, view, point, nothing)
        @test isnothing(component_outputs!(Float64[], pump, view, point, nothing))
        qa, qs, qp = residual
        @test qa + qs + qp == 0
        @test qa > 0
        @test sign(qs) == (ps < 2.5e5 ? -1 : 1)
        @test sum(z .* residual) >= 0
        dynamic = 870 / 2 * (qa / 1e-4)^2
        throat = pa - 1.05 * dynamic
        @test ps - throat ≈ 1.005 * 870 / 2 * qs * abs(qs) / (3e-4)^2 atol=1e-8
        ratio = qs / qa
        recovery = (8 + (8 / 3) * ratio^2 - (1 + ratio)^2 * (1.2 + 0.224^2)) / 16
        @test 3e5 - throat ≈ recovery * dynamic atol=1e-8
        for j in 1:3
            plus = zeros(3)
            minus = zeros(3)
            original = z[j]
            h = pa < 3.1e5 ? 1e-4 : 0.1
            z[j] = original + h
            evaluate!(plus, zeros(3, 3), pump, view, point, nothing)
            z[j] = original - h
            evaluate!(minus, zeros(3, 3), pump, view, point, nothing)
            z[j] = original
            for i in 1:3
                @test jacobian[i, j] ≈ (plus[i] - minus[i]) / (2h) rtol=2e-6 atol=1e-14
            end
        end
    end
end
