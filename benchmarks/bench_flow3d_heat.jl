# 125. 내부 유동의 온도: 관을 지나며 데워지는 층류 (Graetz 문제)를 따로 만든 2차원 축대칭 기준해, 이론의 누셀 수와 비교한다.
# 관의 벽은 격자와 맞지 않는다. 온도는 흐름을 바꾸지 않으므로 흐름은 한 번만 푼다.
module InternalHeatBenchmark

using LinearAlgebra
using NuriFlow3D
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

"""
    pipe_reference(kind, peclet) -> 출구의 평균 온도

축대칭 기준해. 길이는 D, 온도는 0 (들어오는 유체)에서 1 (벽 또는 바깥)이다. 속도는 2U (1 − 4r²), 길이는 4 D이고 앞뒤에 단열인
관을 0.3 D씩 잇는다. 벽과 관 입구에 촘촘한 칸을 쓰고 (벽에서 0.003 D, 입구에서 0.004 D), 축 방향 전도도 넣는다.
`kind`는 `:temperature` 또는 `:convection` (h D/k = 4)이다.
"""
function pipe_reference(kind::Symbol, peclet::Real; rings=50, smallest=0.004, extension=0.3, total=LENGTH / DIAMETER)
    edges = 0.5 .* tanh.(1.8 .* range(0, 1; length=rings + 1)) ./ tanh(1.8)
    middles = (edges[1:end-1] .+ edges[2:end]) ./ 2
    up, half = growing_steps(extension, smallest), growing_steps(total / 2, smallest)
    stations = [-reverse(up); half[2:end]; (total .- reverse(half))[2:end]; (total .+ up)[2:end]]
    places = (stations[1:end-1] .+ stations[2:end]) ./ 2
    columns_count = length(places)
    number(i, j) = (j - 1) * columns_count + i
    rows, columns, entries = Int[], Int[], Float64[]
    source = zeros(columns_count * rings)
    add(row, column, value) = (push!(rows, row); push!(columns, column); push!(entries, value))
    area = edges[2:end] .^ 2 .- edges[1:end-1] .^ 2
    speed = 2 .* (area .- 2 .* (edges[2:end] .^ 4 .- edges[1:end-1] .^ 4)) ./ area
    for j in 1:rings, i in 1:columns_count
        own = number(i, j)
        if i > 1
            share = (stations[i] - places[i-1]) / (places[i] - places[i-1])
            conductance = area[j] / (peclet * (places[i] - places[i-1]))
            add(own, own, conductance - speed[j] * area[j] * share)
            add(own, number(i - 1, j), -conductance - speed[j] * area[j] * (1 - share))
        end
        if i < columns_count
            share = (stations[i+1] - places[i]) / (places[i+1] - places[i])
            conductance = area[j] / (peclet * (places[i+1] - places[i]))
            add(own, own, conductance + speed[j] * area[j] * (1 - share))
            add(own, number(i + 1, j), speed[j] * area[j] * share - conductance)
        else
            add(own, own, speed[j] * area[j])
        end
        step = stations[i+1] - stations[i]
        for (other, edge) in ((j - 1, j), (j + 1, j + 1))
            if 1 <= other <= rings
                conductance = 2 * edges[edge] * step / (peclet * abs(middles[other] - middles[j]))
                add(own, own, conductance)
                add(own, number(i, other), -conductance)
            end
        end
        if j == rings && 0 < places[i] < total
            resistance = edges[end] - middles[end] + (kind == :convection ? 1 / 4 : 0.0)
            conductance = 2 * edges[end] * step / (peclet * resistance)
            add(own, own, conductance)
            source[own] += conductance
        end
    end
    temperature = reshape(sparse(rows, columns, entries) \ source, columns_count, rings)
    return dot(temperature[end, :], area .* speed) / sum(area .* speed)
end

function growing_steps(total, smallest)
    places, step = [0.0], smallest
    while places[end] < total
        push!(places, places[end] + step)
        step = min(1.06 * step, 0.03)
    end
    return places .* (total / places[end])
end

straight_pipe() = (boundary_faces(read_step(joinpath(@__DIR__, "..", "examples", "step", "straight_pipe.step"); tolerance_m=2e-6)), [3, 2], [1])

# 축이 `direction`이고 양 끝이 축에 수직인 관 (정96각형 단면). 포트 면은 격자에 비스듬하다.
function slanted_pipe(direction)
    axis = normalize(collect(Float64, direction))
    side = normalize(cross(axis, abs(axis[3]) < 0.9 ? [0.0, 0.0, 1.0] : [1.0, 0.0, 0.0]))
    other = cross(axis, side)
    count = 96
    corner(k, s) = Tuple(s .* axis .+ DIAMETER / 2 .* (cos(2 * pi * k / count) .* side .+ sin(2 * pi * k / count) .* other))
    path = tempname() * ".stl"
    open(path, "w") do io
        println(io, "solid pipe")
        for k in 1:count
            start, finish = (0.0, 0.0, 0.0), Tuple(LENGTH .* axis)
            for triangle in ((corner(k, 0.0), corner(k + 1, 0.0), corner(k + 1, LENGTH)), (corner(k, 0.0), corner(k + 1, LENGTH), corner(k, LENGTH)),
                             (start, corner(k + 1, 0.0), corner(k, 0.0)), (finish, corner(k, LENGTH), corner(k + 1, LENGTH)))
                println(io, "facet normal 0 0 0\nouter loop")
                foreach(point -> println(io, "vertex ", join(point, " ")), triangle)
                println(io, "endloop\nendfacet")
            end
        end
        println(io, "endsolid pipe")
    end
    catalog = boundary_faces(read_stl(path))
    ends = [findfirst(face -> face.kind == "plane" && sign * dot(collect(face.direction), axis) > 0.99, catalog.faces) for sign in (-1, 1)]
    return catalog, ends, setdiff(1:length(catalog.faces), ends)
end

function solve_flow((catalog, ends, wall), cells; octree=false)
    ports = [FlowPort("in", catalog, ends[1:1]; velocity=VELOCITY, profile=:developed), FlowPort("out", catalog, ends[2:2]; pressure=0.0)]
    region = FluidRegion(catalog, ports)
    settings = (nu=VISCOSITY, density=DENSITY, reference_velocity=VELOCITY, reference_length=DIAMETER)
    if octree
        # 가운데 12 mm의 칸은 절반 크기다.
        tree = internal_octree(region, DIAMETER / cells; cells_across=cells)
        refine_box!(tree, (0.014, -0.006, -0.006), (0.026, 0.006, 0.006); level=maximum(key.level for key in tree.leaves) + 1)
        simulation = InternalOctreeSimulation(region, tree; settings...)
    else
        simulation = InternalFlowSimulation(region, DIAMETER / cells; settings...)
    end
    status = run_until_steady!(simulation; end_time=400.0, steady_tolerance=1e-3)
    return simulation, collect(Int, wall), status.steady
end

heat(simulation, wall, condition, peclet) =
    solve_internal_heat(simulation, [HeatBoundary("wall", wall, condition)]; conductivity=CONDUCTIVITY,
                        specific_heat=peclet / REYNOLDS * CONDUCTIVITY / (DENSITY * VISCOSITY), port_temperatures=[0.0, nothing])

const CONDITIONS = Dict(:temperature => FixedWallTemperature(1.0), :convection => WallConvection(4 * CONDUCTIVITY / DIAMETER, 1.0))

function outlet_error(simulation, wall, kind, peclet, reference)
    solution = heat(simulation, wall, CONDITIONS[kind], peclet)
    return (error=solution.port_temperatures_K[2] / reference - 1, balance=abs(solution.balance_W) / solution.wall_heat_W[1],
            layer_cells=thermal_layer_cells(solution, 1))
end

# 관 가운데 (x = 16~24 mm)의 누셀 수 q D/(k (T_벽 − T_평균)). 평균 온도는 그 앞의 벽에서 들어온 열로 센다.
function local_nusselt(simulation, wall, condition, peclet)
    solution = heat(simulation, wall, condition, peclet)
    capacity_flow = peclet * CONDUCTIVITY / DIAMETER * port_flow_area(simulation)
    flux, difference = 0.0, 0.0
    for sample in solution.wall
        if 0.016 < sample.center[1] < 0.024
            bulk = sum(other.flux_W_m2 * other.area_m2 for other in solution.wall if other.center[1] < sample.center[1]) / capacity_flow
            flux += sample.flux_W_m2 * sample.area_m2
            difference += (sample.temperature_K - bulk) * sample.area_m2
        end
    end
    return flux * DIAMETER / (CONDUCTIVITY * difference)
end

# log |오차|와 log 칸 수를 잇는 직선의 기울기 (최소 제곱)
function observed_order(cells, errors)
    across, sizes = log.(collect(cells)), log.(abs.(collect(errors)))
    across = across .- sum(across) / length(across)
    return -dot(across, sizes) / dot(across, across)
end

port_flow_area(simulation) = port_flow_rate(simulation, 1) / VELOCITY

@testset "125. 내부 유동의 온도" begin
    references = Dict((kind, peclet) => pipe_reference(kind, peclet) for kind in (:temperature, :convection), peclet in (20.0, 200.0))
    @test references[(:temperature, 200.0)] ≈ pipe_reference(:temperature, 200.0; rings=70, smallest=0.0028) rtol = 1e-3
    limits = Dict(20.0 => 0.005, 200.0 => 0.02)

    # H1: 곧은 관. 칸을 반으로 줄이면 오차가 2.5배 넘게 준다. 격자 3개 (칸 8, 16, 24개)로 센 관측 차수는 1.5보다 크다.
    coarse, wall, coarse_steady = solve_flow(straight_pipe(), 8)
    fine, _, fine_steady = solve_flow(straight_pipe(), 16)
    finest, _, finest_steady = solve_flow(straight_pipe(), 24)
    @test coarse_steady && fine_steady && finest_steady
    for kind in (:temperature, :convection), peclet in (20.0, 200.0)
        reference = references[(kind, peclet)]
        first_result, result = outlet_error(coarse, wall, kind, peclet, reference), outlet_error(fine, wall, kind, peclet, reference)
        last_result = outlet_error(finest, wall, kind, peclet, reference)
        order = observed_order((8, 16, 24), (first_result.error, result.error, last_result.error))
        @printf("INTERNAL_HEAT H1 %s Pe=%g D/h=8, 16, 24 error=%.4f %.4f %.4f order=%.2f layer_cells=%.2f balance=%.1e\n",
                kind, peclet, first_result.error, result.error, last_result.error, order, result.layer_cells, result.balance)
        @test order > 1.5
        @test abs(result.error) < limits[peclet]
        @test abs(result.error) < abs(first_result.error) / 2.5
        @test result.balance < 1e-5
    end

    # H2: 발달한 누셀 수. 벽 온도가 고르면 3.657, 열유속이 고르면 4.364 (Shah와 London 1978). 관 가운데는 x/(D Pe) = 0.1이다.
    for (name, condition, exact) in (("temperature", FixedWallTemperature(1.0), 3.657), ("flux", WallHeatFlux(1000.0), 4.364))
        nusselt = local_nusselt(fine, wall, condition, 20.0)
        @printf("INTERNAL_HEAT H2 %s Nu=%.3f (exact %.3f)\n", name, nusselt, exact)
        @test nusselt ≈ exact rtol = 0.03
    end

    # H3: 옥트리, H4: 비스듬한 관과 포트
    for (name, pipe, octree) in (("H3 octree", straight_pipe(), true), ("H4 slanted (1, 1, 0)", slanted_pipe((1, 1, 0)), false),
                                 ("H4 slanted (1, 2, 3)", slanted_pipe((1, 2, 3)), false))
        simulation, walls, steady = solve_flow(pipe, 16; octree=octree)
        @test steady
        for kind in (:temperature, :convection), peclet in (20.0, 200.0)
            result = outlet_error(simulation, walls, kind, peclet, references[(kind, peclet)])
            @printf("INTERNAL_HEAT %s %s Pe=%g error=%.4f balance=%.1e\n", name, kind, peclet, result.error, result.balance)
            @test abs(result.error) < limits[peclet]
            @test result.balance < 1e-5
        end
    end
end

end
