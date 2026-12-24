# 137b. 난류와 온도: 난류가 흐르는 둥근 관의 벽에서 유체로 가는 열을 공개된 식 (Gnielinski)과 OpenFOAM에 비교한다.
# 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다 (이름이 bench_로 시작하지 않음).
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_turbulent_heat.jl [2e4 | 1e5 | 1e6 | slanted | entrance | solid ...]   (기본은 모두)
#
# 기준 1: 발달한 구간의 누셀 수. Gnielinski (1976) Nu = (f/8)(Re − 1000) Pr / (1 + 12.7 √(f/8) (Pr^⅔ − 1)), f는 매끈한 관의 Prandtl 마찰 식.
#         실험과 ±10 %쯤 다른 식이다.
# 기준 2: 입구부터 벽이 뜨거운 길이 10 D인 관의 출구 온도. 축대칭 쐐기 격자의 buoyantSimpleFoam realizableKE (Ubuntu 24.04의 OpenFOAM 1912).
#         다시 만드는 명령: python3 benchmarks/openfoam/turbulent_pipe_heat.py <작업 폴더> 1e5 <Pr> [격자 배율, 기본 1]
# 기준 3: 두꺼운 벽을 가진 관에서 유체와 고체를 함께 푼 온도. 축대칭 쐐기 격자의 chtMultiRegionSimpleFoam realizableKE (같은 OpenFOAM).
#         다시 만드는 명령: python3 benchmarks/openfoam/turbulent_thick_pipe.py <작업 폴더> 1e5 <Pr> <열전도율 비>
# 판정 (docs/tasks/137b-turbulent-heat.md): 모두 10 %. 기준 3의 벽 온도는 전체 온도 차이의 5 % (Nuri로 풀기 전에 정함).
module TurbulentHeatBenchmark

using NuriCoupling3D
using NuriFlow3D
using NuriGeometry
import NuriHeat3D
using Printf
using Test

const VELOCITY = 1.0
const DIAMETER = 0.01
const CELLS = 16
const LIMIT = 0.10
const INLET_K, WALL_K = 300.0, 310.0
# OpenFOAM의 (출구 온도 − 유입 온도)/(벽 온도 − 유입 온도), Re 10만, 길이 10 D
const OPENFOAM_RISE = Dict(0.7 => 0.10337, 7.0 => 0.03163)

# (Pr, 고체와 유체의 열전도율 비, 출구의 섞인 온도, 안쪽 벽의 평균 온도). 온도는 유입 0, 바깥 면 1로 나눈 값이다.
const OPENFOAM_THICK_PIPE = ((0.7, 42.0, 0.02225, 0.45513), (7.0, 140.0, 0.00674, 0.50529), (7.0, 35.0, 0.00271, 0.20337))
const WALL_TEMPERATURE_LIMIT = 0.05

function gnielinski(reynolds, prandtl)
    share = NuriFlow3D.smooth_pipe_friction(reynolds) / 8
    return share * (reynolds - 1000) * prandtl / (1 + 12.7 * sqrt(share) * (cbrt(prandtl)^2 - 1))
end

# STEP의 관을 x 방향으로 `stretch`배 늘린 형상
function pipe(name; stretch=1)
    faces = boundary_faces(read_step(joinpath(@__DIR__, "..", "examples", "step", name); tolerance_m=5e-6))
    return stretch == 1 ? faces : boundary_faces(TriangleMesh([(stretch * v[1], v[2], v[3]) for v in faces.vertices], faces.triangles))
end

function solve_flow(catalog, axis, reynolds; end_time)
    # 관 축을 따라 처음과 끝에 있는 평면이 포트다.
    along = [sum(face.center .* axis) for face in catalog.faces]
    planes = [face.number for face in catalog.faces if face.kind == "plane"]
    inlet, outlet = planes[argmin(along[planes])], planes[argmax(along[planes])]
    ports = [FlowPort("in", catalog, [inlet]; velocity=VELOCITY, profile=:developed), FlowPort("out", catalog, [outlet]; pressure=0.0)]
    simulation = InternalFlowSimulation(FluidRegion(catalog, ports), DIAMETER / CELLS; nu=VELOCITY * DIAMETER / reynolds,
                                        reference_velocity=VELOCITY, reference_length=DIAMETER, turbulence=true)
    status = run_until_steady!(simulation; end_time=end_time * DIAMETER / VELOCITY)
    @test status.steady
    return simulation, setdiff(1:length(catalog.faces), [inlet, outlet])
end

# 벽의 온도가 고를 때의 온도. 유체의 밀도와 비열은 1이고 전도율로 프란틀 수를 맞춘다.
function solve_heat(simulation, wall, prandtl)
    boundary = HeatBoundary("wall", wall, FixedWallTemperature(WALL_K))
    solution = solve_internal_heat(simulation, [boundary]; conductivity=simulation.nu / prandtl, specific_heat=1.0, port_temperatures=[INLET_K, nothing])
    @test abs(solution.balance_W) < 1e-4 * solution.wall_heat_W[1]
    return solution
end

# 관 축을 따라 `from` D부터 `to` D까지의 누셀 수. 유체의 평균 온도는 그 앞의 벽에서 받은 열로 구한다.
function nusselt(solution, axis, from, to)
    place(sample) = sum(sample.center .* axis) / DIAMETER
    flow = VELOCITY * pi * DIAMETER^2 / 4
    inside = [sample for sample in solution.wall if from <= place(sample) < to]
    before = sum(sample.flux_W_m2 * sample.area_m2 for sample in solution.wall if place(sample) < from; init=0.0)
    heat = sum(sample.flux_W_m2 * sample.area_m2 for sample in inside)
    bulk = INLET_K + (before + heat / 2) / flow
    return heat / sum(sample.area_m2 for sample in inside) * DIAMETER / solution.conductivity / (WALL_K - bulk)
end

function pipe_case(name, catalog, axis, reynolds, from, to; end_time)
    elapsed = @elapsed (simulation, wall) = solve_flow(catalog, axis, reynolds; end_time=end_time)
    for prandtl in (0.7, 7.0)
        seconds = @elapsed solution = solve_heat(simulation, wall, prandtl)
        value, theory = nusselt(solution, axis, from, to), gnielinski(reynolds, prandtl)
        @printf("TURBULENT_HEAT %s Re=%.0e Pr=%.1f D/h=%d Nu=%.1f theory=%.1f error=%.4f limit=%.2f flow_s=%.0f heat_s=%.1f\n",
                name, reynolds, prandtl, CELLS, value, theory, value / theory - 1, LIMIT, elapsed, seconds)
        flush(stdout)
        @test abs(value / theory - 1) < LIMIT
    end
end

function entrance_case()
    simulation, wall = solve_flow(pipe("long_pipe.step"), (1.0, 0.0, 0.0), 1e5; end_time=40)
    for prandtl in (0.7, 7.0)
        rise = (solve_heat(simulation, wall, prandtl).port_temperatures_K[2] - INLET_K) / (WALL_K - INLET_K)
        reference = OPENFOAM_RISE[prandtl]
        @printf("TURBULENT_HEAT entrance Re=1e5 Pr=%.1f D/h=%d outlet_rise=%.5f openfoam=%.5f error=%.4f limit=%.2f\n",
                prandtl, CELLS, rise, reference, rise / reference - 1, LIMIT)
        flush(stdout)
        @test abs(rise / reference - 1) < LIMIT
    end
end

# 안지름 D, 바깥지름 1.6 D, 길이 4 D인 관 벽의 바깥 면 온도가 고르다. 벽 두께 3 mm에 요소 4개
function solid_case()
    simulation, _ = solve_flow(pipe("straight_pipe.step"), (1.0, 0.0, 0.0), 1e5; end_time=40)
    wall = read_step(joinpath(@__DIR__, "..", "examples", "step", "pipe_wall.step"); tolerance_m=2e-6)
    outside = NuriHeat3D.RegionSelector(FaceRegion(boundary_faces(wall), [1]); tolerance_cells=0.0)
    for (prandtl, ratio, outlet, inner) in OPENFOAM_THICK_PIPE
        conductivity = simulation.nu / prandtl
        problem = NuriHeat3D.HeatProblem3D(wall; conductivity_W_mK=ratio * conductivity, boundary_conditions=[NuriHeat3D.TemperatureBC(outside, 1.0)])
        space = NuriHeat3D.Q1Space(problem, NuriHeat3D.uniform_heat_octree(wall, 0; root_size_m=0.003 / 4))
        result = solve_conjugate_heat(simulation, HeatBoundary[], touching_faces(simulation, wall), problem, space;
                                      conductivity=conductivity, specific_heat=1.0, port_temperatures=[0.0, nothing])
        rise, inner_K = result.fluid.port_temperatures_K[2], result.fluid.wall_temperatures_K[end][1]
        @printf("TURBULENT_HEAT solid Re=1e5 Pr=%.1f ks/kf=%g outlet=%.5f openfoam=%.5f error=%.4f wall=%.4f openfoam=%.4f difference=%.4f balance=%.1e solves=%d\n",
                prandtl, ratio, rise, outlet, rise / outlet - 1, inner_K, inner, inner_K - inner, result.solid_balance_W / result.interface_heat_W, result.iterations)
        flush(stdout)
        @test abs(rise / outlet - 1) < LIMIT
        @test abs(inner_K - inner) < WALL_TEMPERATURE_LIMIT
        @test abs(result.solid_balance_W) < 1e-6 * result.interface_heat_W
    end
end

chosen = isempty(ARGS) ? ["2e4", "1e5", "1e6", "slanted", "entrance", "solid"] : ARGS

@testset "137b. 난류와 온도" begin
    for reynolds in ("2e4", "1e5", "1e6")
        if reynolds in chosen
            pipe_case("straight", pipe("long_pipe.step"; stretch=2), (1.0, 0.0, 0.0), parse(Float64, reynolds), 15, 19; end_time=80)
        end
    end
    if "slanted" in chosen
        pipe_case("slanted", pipe("slanted_pipe.step"), (0.8, 0.48, 0.36), 1e5, 6, 9; end_time=40)
    end
    if "entrance" in chosen
        entrance_case()
    end
    if "solid" in chosen
        solid_case()
    end
end

end
