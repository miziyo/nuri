# 126. 유체와 고체를 이은 열전달: 두꺼운 벽을 가진 관을, 유체와 벽을 함께 푸는 2차원 축대칭 기준해와 비교한다.
# 관 안지름 D = 10 mm, 바깥지름 1.6 D, 길이 4 D. 층류, 바깥 면의 온도가 고르다. 벽의 축 방향 전도도 기준해에 들어 있다.
module ConjugateHeatBenchmark

using LinearAlgebra
import NuriFlow3D
import NuriHeat3D
using NuriCoupling3D
using NuriGeometry
using Printf
using SparseArrays
using Test

const DIAMETER = 0.01
const LENGTH = 0.04
const VISCOSITY = 1e-6
const DENSITY = 1000.0
const CONDUCTIVITY = 0.6
const REYNOLDS = 5.0
const VELOCITY = REYNOLDS * VISCOSITY / DIAMETER
const OUTER_RADIUS = 0.8        # D로 나눈 값

"""
    thick_pipe_reference(ratio, peclet) -> (출구의 평균 온도, 안쪽 벽의 평균 온도)

축대칭 기준해. 길이는 D, 온도는 0 (들어오는 유체)에서 1 (바깥 면)이고, `ratio`는 고체와 유체의 열전도율 비다.
유체는 속도 2U (1 − 4r²)로 흐르고 앞뒤에 단열인 관을 0.3 D씩 잇는다. 고체는 0 < x < 4 D에만 있고 양 끝은 단열이다.
"""
function thick_pipe_reference(ratio::Real, peclet::Real; fluid_rings=50, solid_rings=20, smallest=0.004, extension=0.3, total=LENGTH / DIAMETER)
    fluid_edges = 0.5 .* tanh.(1.8 .* range(0, 1; length=fluid_rings + 1)) ./ tanh(1.8)
    edges = [fluid_edges; range(0.5, OUTER_RADIUS; length=solid_rings + 1)[2:end]]
    rings = length(edges) - 1
    middles = (edges[1:end-1] .+ edges[2:end]) ./ 2
    up, half = growing_steps(extension, smallest), growing_steps(total / 2, smallest)
    stations = [-reverse(up); half[2:end]; (total .- reverse(half))[2:end]; (total .+ up)[2:end]]
    places = (stations[1:end-1] .+ stations[2:end]) ./ 2
    columns_count = length(places)
    number(i, j) = (j - 1) * columns_count + i
    is_fluid(j) = j <= fluid_rings
    exists(i, j) = is_fluid(j) || 0 < places[i] < total
    area = edges[2:end] .^ 2 .- edges[1:end-1] .^ 2
    speed = [is_fluid(j) ? 2 * (area[j] - 2 * (edges[j+1]^4 - edges[j]^4)) / area[j] : 0.0 for j in 1:rings]
    diffusivity(j) = (is_fluid(j) ? 1.0 : ratio) / peclet
    rows, columns, entries = Int[], Int[], Float64[]
    source = zeros(columns_count * rings)
    add(row, column, value) = (push!(rows, row); push!(columns, column); push!(entries, value))
    for j in 1:rings, i in 1:columns_count
        own = number(i, j)
        if !exists(i, j)
            add(own, own, 1.0)
            continue
        end
        if i > 1 && exists(i - 1, j)
            share = (stations[i] - places[i-1]) / (places[i] - places[i-1])
            conductance = diffusivity(j) * area[j] / (places[i] - places[i-1])
            add(own, own, conductance - speed[j] * area[j] * share)
            add(own, number(i - 1, j), -conductance - speed[j] * area[j] * (1 - share))
        end
        if i < columns_count && exists(i + 1, j)
            share = (stations[i+1] - places[i]) / (places[i+1] - places[i])
            conductance = diffusivity(j) * area[j] / (places[i+1] - places[i])
            add(own, own, conductance + speed[j] * area[j] * (1 - share))
            add(own, number(i + 1, j), speed[j] * area[j] * share - conductance)
        elseif i == columns_count
            add(own, own, speed[j] * area[j])
        end
        step = stations[i+1] - stations[i]
        for (other, edge) in ((j - 1, j), (j + 1, j + 1))
            if 1 <= other <= rings && exists(i, other)
                resistance = abs(edges[edge] - middles[j]) / diffusivity(j) + abs(edges[edge] - middles[other]) / diffusivity(other)
                add(own, own, 2 * edges[edge] * step / resistance)
                add(own, number(i, other), -2 * edges[edge] * step / resistance)
            end
        end
        if j == rings
            conductance = 2 * edges[end] * step * diffusivity(j) / (edges[end] - middles[end])
            add(own, own, conductance)
            source[own] += conductance
        end
    end
    temperature = reshape(sparse(rows, columns, entries) \ source, columns_count, rings)
    inner = 1:fluid_rings
    outlet = dot(temperature[end, inner], area[inner] .* speed[inner]) / sum(area[inner] .* speed[inner])
    # 안쪽 벽의 온도: 두 고리 사이의 열저항으로 나눈다.
    a, b = fluid_rings, fluid_rings + 1
    from_fluid, from_solid = (0.5 - middles[a]) / diffusivity(a), (middles[b] - 0.5) / diffusivity(b)
    along = findall(x -> 0 < x < total, places)
    wall = [(temperature[i, a] * from_solid + temperature[i, b] * from_fluid) / (from_fluid + from_solid) for i in along]
    lengths = [stations[i+1] - stations[i] for i in along]
    return outlet, dot(wall, lengths) / sum(lengths)
end

function growing_steps(total, smallest)
    places, step = [0.0], smallest
    while places[end] < total
        push!(places, places[end] + step)
        step = min(1.06 * step, 0.03)
    end
    return places .* (total / places[end])
end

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
