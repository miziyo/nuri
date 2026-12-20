# 500k 세 포트의 순유량과 각 압력에 대한 편미분을 확인한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function tee_system(tee, pressures, nodes=[1, 2, 3])
    view = LocalView(nodes, 1:0, 1:0, 1:0, 1:0, 1:0)
    point = NetworkPoint(pressures, Float64[], Float64[], 0.0)
    residual = zeros(length(pressures))
    jacobian = zeros(length(pressures), length(pressures))
    evaluate!(residual, jacobian, tee, view, point, nothing)
    return residual, jacobian
end

@testset "500k 유압 티" begin
    @test_throws ArgumentError TJunctionH(; main_diameter_m=0)
    @test_throws ArgumentError TJunctionH(; branch_diameter_m=-1)
    @test_throws ArgumentError TJunctionH(; loss_ab=NaN)
    @test_throws ArgumentError TJunctionH(; loss_a1b=0)
    @test_throws ArgumentError TJunctionH(; loss_ba1=-1)
    @test_throws ArgumentError TJunctionH(; laminar_pressure_ratio=1)
    @test_throws ArgumentError TJunctionH(; laminar_spec=:reynolds, critical_reynolds=0)
    tee = TJunctionH()
    @test NuriNetwork.with_domain_parameters(tee, (tee.main.fluid,)) == tee
    @test length(NuriNetwork.port_domains(tee)) == 3
    @test !NuriNetwork.is_linear(tee)
    @test all(iszero, first(tee_system(tee, fill(3e5, 3))))
    for model in (tee, TJunctionH(; main_diameter_m=0.015, branch_diameter_m=0.009, laminar_spec=:reynolds))
        for p in ([3e6, 1e6, 2e6], [2e6, 2e6, 2e6], [1e6, 3e6, 2e6], [2e6 + 15, 2e6 - 6, 2e6 + 3],
                [2e6, 1e6, 3e6], [1e6, 2e6, 3e6], [2e6, 3e6, 1e6], [3e6, 2e6, 1e6])
            flow, jacobian = tee_system(model, p)
            @test abs(sum(flow)) < 1e-16
            @test maximum(abs, sum(jacobian; dims=1)) < 1e-18
            @test sum(flow .* p) >= 0
            @test flow[argmax(p)] >= 0
            @test flow[argmin(p)] <= 0
            for i in 1:3
                step = 0.001
                offsets = zeros(3)
                offsets[i] = step
                plus = first(tee_system(model, p + offsets))
                minus = first(tee_system(model, p - offsets))
                @test isapprox((plus - minus) / (2 * step), jacobian[:, i]; rtol=1e-6)
            end
        end
        # 기준 절점과 서로 묶인 포트가 있어도 같은 보존식을 준다.
        full, deriv = tee_system(model, [1e6, 0.0, 2e6])
        grounded, reduced = tee_system(model, [1e6, 2e6], [1, 0, 2])
        @test full[[1, 3]] == grounded
        @test deriv[[1, 3], [1, 3]] == reduced
        tied, combined = tee_system(model, [1e6, 2e6], [1, 2, 1])
        @test tied[1] ≈ -tied[2]
        @test maximum(abs, sum(combined; dims=1)) < 1e-18
    end
end
