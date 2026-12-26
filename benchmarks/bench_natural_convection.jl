# 195. 상자 유동의 자연 대류: 옆벽을 데우고 식힌 정사각형 공동 (Pr 0.71).
# 기준: G. de Vahl Davis (1983), Int. J. Numer. Methods Fluids 3, 249–264의 표. 길이 L, 온도 차이 ΔT, 열확산율 α로 무차원.
#   Ra 10⁴: 평균 Nu 2.243, 세로 가운데 선의 가장 큰 수평 속도 16.178, 가로 가운데 선의 가장 큰 수직 속도 19.617
#   Ra 10⁵: 평균 Nu 4.519, 34.73, 68.59
# 한계 (칸 32개): Ra 10⁴에서 1 %, 가는 두 격자의 관측 차수 1.7 이상. Ra 10⁵에서 Nu와 수평 속도 1 %, 봉우리가 벽 옆의 칸 서너 개뿐인 수직 속도 3 %. 약 20초.
module NaturalConvectionBenchmark

using NuriFlow3D
using Printf
using Test

const PRANDTL = 0.71

# 가장 큰 값과 양옆 값을 지나는 2차식의 꼭짓점. 봉우리가 칸 사이에 있어도 맞게 읽는다.
function peak_value(values)
    middle = clamp(argmax(values), 2, length(values) - 1)
    before, top, after = values[middle - 1], values[middle], values[middle + 1]
    return top + (after - before)^2 / (8 * (2 * top - before - after))
end

function heated_cavity(rayleigh, cells; end_time)
    grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / cells, (cells, 2, cells))
    insulated = SideHeat(:gradient, 0.0)
    heat = BoxHeat(grid; diffusivity=1.0, expansion=1.0, reference_temperature=0.0, gravity=(0.0, 0.0, -rayleigh * PRANDTL),
                   initial_temperature=0.0, lower=(SideHeat(:temperature, 0.5), insulated, insulated),
                   upper=(SideHeat(:temperature, -0.5), insulated, insulated))
    wall, mirror = VelocityBC((0.0, 0.0, 0.0)), SlipBC()
    simulation = FlowSimulation(grid, DomainBoundaries((wall, mirror, wall), (wall, mirror, wall)); nu=PRANDTL,
                                reference_velocity=buoyant_speed(heat, grid), heat=heat)
    status = run_until_steady!(simulation; end_time=end_time, steady_tolerance=1e-5, check_every=50)
    middle = grid.h
    nusselt = side_heat_flow(simulation, 1, :lower) / (2 * grid.h)
    centers = [(k - 0.5) / cells for k in 1:cells]
    horizontal = peak_value([abs(velocity_at(simulation, (0.5, middle, z))[1]) for z in centers])
    vertical = peak_value([abs(velocity_at(simulation, (x, middle, 0.5))[3]) for x in centers])
    @printf("NATURAL_CONVECTION Ra=%.0e cells=%d Nu=%.4f u_max=%.3f w_max=%.3f steady=%s\n",
            rayleigh, cells, nusselt, horizontal, vertical, status.steady)
    return (nusselt=nusselt, horizontal=horizontal, vertical=vertical, steady=status.steady)
end

@testset "195. 자연 대류, de Vahl Davis Ra 10⁴" begin
    results = [heated_cavity(1e4, cells; end_time=0.6) for cells in (8, 16, 32)]
    @test all(result.steady for result in results)
    errors = [abs(result.nusselt - 2.243) for result in results]
    orders = log2.(errors[1:end-1] ./ errors[2:end])
    @printf("NATURAL_CONVECTION observed_orders=%.3f %.3f\n", orders...)
    @test orders[end] >= 1.7
    @test results[end].nusselt ≈ 2.243 rtol = 0.01
    @test results[end].horizontal ≈ 16.178 rtol = 0.01
    @test results[end].vertical ≈ 19.617 rtol = 0.01
end

@testset "195. 자연 대류, de Vahl Davis Ra 10⁵" begin
    result = heated_cavity(1e5, 32; end_time=0.3)
    @test result.steady
    @test result.nusselt ≈ 4.519 rtol = 0.01
    @test result.horizontal ≈ 34.73 rtol = 0.01
    @test result.vertical ≈ 68.59 rtol = 0.03
end

end
