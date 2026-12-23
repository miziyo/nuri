# 126. 유체와 고체를 이은 열전달: 두꺼운 벽을 가진 관을, 유체와 벽을 함께 푸는 2차원 축대칭 기준해와 비교한다.
# 관 안지름 D = 10 mm, 바깥지름 1.6 D, 길이 4 D. 층류, 바깥 면의 온도가 고르다. 벽의 축 방향 전도도 기준해에 들어 있다.
module ConjugateHeatBenchmark

using LinearAlgebra
import NuriFlow3D
import NuriHeat3D
using NuriCoupling3D
using NuriGeometry
using Printf
using Test

const DIAMETER = 0.01
const LENGTH = 0.04
const VISCOSITY = 1e-6
const DENSITY = 1000.0
const CONDUCTIVITY = 0.6
const REYNOLDS = 5.0
const VELOCITY = REYNOLDS * VISCOSITY / DIAMETER

include("thick_pipe_reference.jl")

# 열전도율 비, 페클레 수, 출구의 섞인 온도, 안쪽 벽의 평균 온도
const OPENFOAM_THICK_PIPE = ((0.3, 20.0, 0.54441, 0.46579),
                             (0.3, 200.0, 0.08170, 0.19953),
                             (3.0, 20.0, 0.91323, 0.91020),
                             (3.0, 200.0, 0.28085, 0.72495),
                             (300.0, 20.0, 0.95579, 0.99906),
                             (300.0, 200.0, 0.37241, 0.99635))

step_file(name) = read_step(joinpath(@__DIR__, "..", "examples", "step", name); tolerance_m=2e-6)

function solve_flow(cells)
    pipe = boundary_faces(step_file("straight_pipe.step"))
    ports = [NuriFlow3D.FlowPort("in", pipe, [3]; velocity=VELOCITY, profile=:developed), NuriFlow3D.FlowPort("out", pipe, [2]; pressure=0.0)]
    simulation = NuriFlow3D.InternalFlowSimulation(NuriFlow3D.FluidRegion(pipe, ports), DIAMETER / cells; nu=VISCOSITY, density=DENSITY,
                                                   reference_velocity=VELOCITY, reference_length=DIAMETER)
    status = NuriFlow3D.run_until_steady!(simulation; end_time=400.0, steady_tolerance=1e-3)
    return simulation, status.steady
end

# 고체의 격자: 벽 두께 3 mm에 요소 `across`개
function solid_mesh(problem, across)
    tree = NuriHeat3D.uniform_heat_octree(problem.shape, 0; root_size_m=0.003 / across)
    return NuriHeat3D.Q1Space(problem, tree)
end

function solid_problem(ratio)
    wall = step_file("pipe_wall.step")
    outside = NuriHeat3D.RegionSelector(FaceRegion(boundary_faces(wall), [1]); tolerance_cells=0.0)
    return NuriHeat3D.HeatProblem3D(wall; conductivity_W_mK=ratio * CONDUCTIVITY, boundary_conditions=[NuriHeat3D.TemperatureBC(outside, 1.0)])
end

function couple(simulation, problem, space, peclet)
    heat = peclet / REYNOLDS * CONDUCTIVITY / (DENSITY * VISCOSITY)
    return solve_conjugate_heat(simulation, NuriFlow3D.HeatBoundary[], touching_faces(simulation, problem.shape), problem, space;
                                conductivity=CONDUCTIVITY, specific_heat=heat, port_temperatures=[0.0, nothing])
end

# log |오차|와 log 칸 수를 잇는 직선의 기울기 (최소 제곱)
function observed_order(cells, errors)
    across, sizes = log.(collect(cells)), log.(abs.(collect(errors)))
    across = across .- sum(across) / length(across)
    return -dot(across, sizes) / dot(across, across)
end

@testset "126. 유체와 고체를 이은 열전달" begin
    @test thick_pipe_reference(1.0, 200.0)[1] ≈ thick_pipe_reference(1.0, 200.0; fluid_rings=70, solid_rings=30, smallest=0.0028)[1] rtol = 2e-3

    # 기준해 자체의 확인: OpenFOAM 1912 chtMultiRegionSimpleFoam (benchmarks/openfoam/thick_pipe.sh, 칸 0.25 mm)과 0.5 % 안.
    for (ratio, peclet, openfoam_outlet, openfoam_wall) in OPENFOAM_THICK_PIPE
        outlet, wall = thick_pipe_reference(ratio, peclet)
        @printf("CONJUGATE_HEAT reference ks/kf=%g Pe=%g outlet=%.5f openfoam=%.5f wall=%.5f openfoam=%.5f\n",
                ratio, peclet, outlet, openfoam_outlet, wall, openfoam_wall)
        @test abs(outlet - openfoam_outlet) <= 0.005 * openfoam_outlet
        @test abs(wall - openfoam_wall) <= 0.005 * openfoam_wall
    end

    # 합격 기준: 지름에 칸 16개일 때 출구 온도 오차 Pe 20에서 0.5 %, Pe 200에서 2 % 안, 격자 3개의 관측 차수 1.5 이상,
    # 안쪽 벽의 평균 온도 오차가 전체 온도 차이의 1 % 안, 고체의 열 균형 1e-6 안, 벽에서 두 온도의 차이 1e-4 안.
    # 고체의 열전도율이 유체의 0.3배 (벽의 저항이 큼), 3배, 300배 (물과 알루미늄쯤)
    grids = ((8, 2), (12, 3), (16, 4))
    flows = [solve_flow(cells) for (cells, _) in grids]
    @test all(last, flows)
    for ratio in (0.3, 3.0, 300.0)
        problem = solid_problem(ratio)
        spaces = [solid_mesh(problem, across) for (_, across) in grids]
        for peclet in (20.0, 200.0)
            outlet, wall = thick_pipe_reference(ratio, peclet)
            results = [couple(simulation, problem, space, peclet) for ((simulation, _), space) in zip(flows, spaces)]
            errors = [result.fluid.port_temperatures_K[2] / outlet - 1 for result in results]
            last_result = results[end]
            wall_error = last_result.fluid.wall_temperatures_K[end][1] - wall
            order = observed_order(first.(grids), errors)
            @printf("CONJUGATE_HEAT ks/kf=%g Pe=%g outlet=%.4f error=%.4f %.4f %.4f order=%.2f wall=%.4f wall_error=%.4f balance=%.1e gap=%.1e solves=%d\n",
                    ratio, peclet, outlet, errors..., order, wall, wall_error, last_result.solid_balance_W / last_result.interface_heat_W,
                    last_result.temperature_gap_K, last_result.iterations)
            @test abs(errors[end]) < (peclet == 20 ? 0.005 : 0.02)
            @test order > 1.5
            @test abs(wall_error) < 0.01
            @test abs(last_result.solid_balance_W) < 1e-6 * last_result.interface_heat_W
            @test abs(last_result.fluid.balance_W) < 1e-5 * last_result.interface_heat_W
            @test last_result.temperature_gap_K < 1e-4
        end
    end
end

end
