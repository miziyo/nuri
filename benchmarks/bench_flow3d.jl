# 104. 3D 비압축성 유동 (빠른 검사): Kovasznay 유동 (정확한 정상 Navier–Stokes 해)의 격자 수렴 차수.
# 긴 벤치마크 (뚜껑 공동, 구, DFG 3D)는 long_flow3d_*.jl에 있다.
module Flow3DFastBenchmark

using NuriFlow3D
using Printf
using Test

# Kovasznay (1948): λ = Re/2 − √(Re²/4 + 4π²),
# u = 1 − e^{λx} cos 2πy, v = λ/(2π) e^{λx} sin 2πy, w = 0. 영역 [−0.5, 1] × [−0.5, 1.5], z는 미끄럼 벽 (두께 4칸).
# 정상 해는 시간 간격과 무관하므로 정확해에서 시작해 정상까지 전진하고 최대 오차를 잰다.
function kovasznay_error(reynolds, cells_per_unit)
    lambda = reynolds / 2 - sqrt(reynolds^2 / 4 + 4 * pi^2)
    exact(x, t) = (1 - exp(lambda * x[1]) * cos(2 * pi * x[2]), lambda / (2 * pi) * exp(lambda * x[1]) * sin(2 * pi * x[2]), 0.0)
    grid = StaggeredGrid((-0.5, -0.5, 0.0), 1 / cells_per_unit, (3 * cells_per_unit ÷ 2, 2 * cells_per_unit, 4))
    condition = VelocityBC(exact)
    boundaries = DomainBoundaries((condition, condition, SlipBC()), (condition, condition, SlipBC()))
    simulation = FlowSimulation(grid, boundaries; nu=1 / reynolds, scheme=QuickScheme(), initial_velocity=x -> exact(x, 0.0))
    status = run_until_steady!(simulation; end_time=10.0, steady_tolerance=1e-5, check_every=10)
    worst = 0.0
    for cell in interior_cells(grid)
        for d in 1:2
            worst = max(worst, abs(simulation.u[cell, d] - exact(face_center(grid, cell, d), 0.0)[d]))
        end
    end
    return (worst, status.steady, max_divergence(simulation))
end

@testset "104. 3D 유동 Kovasznay 수렴" begin
    errors = Float64[]
    # 칸 8개는 아직 점근 구간이 아니다 (8 → 16의 차수 1.68). 그래서 12개부터 잰다. 까닭은 보고서 195b에 있다.
    grids = (12, 20, 32)
    for cells in grids
        error, steady, divergence = kovasznay_error(40, cells)
        @printf("FLOW3D kovasznay Re=40 h=1/%d max_error=%.4e steady=%s max_divergence=%.2e\n", cells, error, steady, divergence)
        push!(errors, error)
    end
    orders = [log(errors[n] / errors[n + 1]) / log(grids[n + 1] / grids[n]) for n in 1:2]
    @printf("FLOW3D kovasznay observed_orders=%.3f %.3f\n", orders[1], orders[2])
    # QUICK 면값 (3차) + 2차 확산·투영: 관측 차수 ≥ 1.7
    @test all(orders .>= 1.7)
    # 가장 가는 격자 오차 ≤ 1% (최대 속도 약 3.5 m/s의 0.2%)
    @test errors[end] <= 0.01
end

end
