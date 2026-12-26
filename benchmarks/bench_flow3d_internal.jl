# 115, 117, 119, 120, 121. 내부 유동: 관의 압력 강하, 벽 마찰력, 맥동 흐름, 도는 축의 토크를 해석해와, 갈라진 관을 OpenFOAM과 비교한다.
# 관의 벽은 격자와 맞지 않는다. 포트는 STEP 면 번호로 고른다.
module InternalFlowBenchmark

using LinearAlgebra
using NuriFlow3D
using NuriGeometry
using Printf
using Test

const DIAMETER = 0.01
const VISCOSITY = 1e-6
const DENSITY = 1000.0
step_faces(name; tolerance_m=2e-6) = boundary_faces(read_step(joinpath(@__DIR__, "..", "examples", "step", name); tolerance_m=tolerance_m))

# 원형 관의 압력 기울기 dp/ds = 32 μ U/D² (Pa/m)
poiseuille_gradient(velocity) = 32 * DENSITY * VISCOSITY * velocity / DIAMETER^2

function solve_ports(catalog, ports, cells, velocity)
    region = FluidRegion(catalog, ports)
    simulation = InternalFlowSimulation(region, DIAMETER / cells; nu=VISCOSITY, density=DENSITY,
                                        reference_velocity=velocity, reference_length=DIAMETER)
    status = run_until_steady!(simulation; end_time=400.0)
    return simulation, status
end

# I1: 축이 x인 관, Re 5
function straight_pipe(catalog, cells)
    velocity = 5 * VISCOSITY / DIAMETER
    ports = [FlowPort("in", catalog, [3]; velocity=velocity, profile=:developed), FlowPort("out", catalog, [2]; pressure=0.0)]
    simulation, status = solve_ports(catalog, ports, cells, velocity)
    drop = port_pressure(simulation, 1) - port_pressure(simulation, 2)
    exact = poiseuille_gradient(velocity) * 0.04
    friction = wall_force(simulation, WallForceSampler(simulation)).friction[1]
    return (steady=status.steady, error=drop / exact - 1, friction_error=friction / (exact * pi * DIAMETER^2 / 4) - 1)
end

# I2: 축이 (2, 1, 0) 방향인 관, Re 2. 가운데 부분의 압력 기울기를 축 위의 두 점에서 잰다.
function tilted_pipe(catalog, cells)
    velocity = 2 * VISCOSITY / DIAMETER
    cosine = 2 / sqrt(5)
    port_face(side) = findfirst(face -> face.kind == "plane" && side * face.direction[1] > 0.9, catalog.faces)
    ports = [FlowPort("in", catalog, [port_face(-1)]; velocity=velocity * cosine, profile=:developed),
             FlowPort("out", catalog, [port_face(1)]; pressure=0.0)]
    simulation, status = solve_ports(catalog, ports, cells, velocity)
    drop = DENSITY * (pressure_at(simulation, (0.013, 0.0065, 0.0)) - pressure_at(simulation, (0.027, 0.0135, 0.0)))
    return (steady=status.steady, error=drop / (poiseuille_gradient(velocity) * 0.014 / cosine) - 1)
end

# I3: 갈라진 관, Re 100, 두 출구의 압력이 같다. 기준: OpenFOAM icoFoam (`benchmarks/openfoam/tee.sh`, 칸 0.33 mm)
const TEE_PRESSURE_DROP = 0.10933
const TEE_BRANCH_SHARE = 0.26059

function pipe_tee(catalog, cells)
    velocity = 100 * VISCOSITY / DIAMETER
    ports = [FlowPort("in", catalog, [2]; velocity=velocity, profile=:developed), FlowPort("main", catalog, [3]; pressure=0.0),
             FlowPort("branch", catalog, [5]; pressure=0.0)]
    simulation, status = solve_ports(catalog, ports, cells, velocity)
    flow_rates = [port_flow_rate(simulation, number) for number in 1:3]
    force = wall_force(simulation, WallForceSampler(simulation))
    force_error = norm(force.pressure .+ force.friction .- momentum_balance(simulation)) / norm(momentum_balance(simulation))
    return (force_error=force_error, steady=status.steady, drop=port_pressure(simulation, 1) - port_pressure(simulation, 2),
            share=-flow_rates[3] / flow_rates[1], balance=abs(sum(flow_rates)) / flow_rates[1])
end

# I10: 갈라진 관에서 들어오는 속도가 시간에 따라 변하는 흐름. 가장 빠를 때 Re 200이고, 시각 0의 정상 흐름에서 시작한다.
# 기준: OpenFOAM icoFoam 1912 (openfoam/tee.sh로 정상 흐름, 이어서 openfoam/tee_ramp.sh). 칸 크기 0.33 mm (칸 185216개), 시간 간격 5 ms.
const RAMP_TIMES = [0.0, 0.5, 1.5, 2.0, 3.0]
const RAMP_FACTORS = [1.0, 2.0, 2.0, 0.5, 0.5]
# 시각 (s), 들어오는 곳과 곧은 끝의 압력 차 (Pa), 가지로 나가는 몫. 1.75 s부터는 흐름을 늦추므로 압력 차가 음수다.
# tee_ramp.sh의 압력은 포트 옆 칸 중심의 값이다. 칸 중심 사이는 59.67 mm이므로 60/59.67을 곱했다.
const RAMP_OPENFOAM = [(0.0, 0.1096, 0.2614), (0.25, 1.1173, 0.3488), (0.5, 1.1398, 0.3833), (0.75, 0.1760, 0.3637), (1.0, 0.1606, 0.3403),
    (1.25, 0.1625, 0.314), (1.5, 0.1697, 0.2867), (1.75, -1.3103, 0.1106), (2.0, -1.4268, -0.4962), (2.25, 0.0314, -0.4793),
    (2.5, 0.0568, -0.4197), (2.75, 0.0677, -0.3535), (3.0, 0.0726, -0.2874)]

# OpenFOAM의 유입은 모든 시각에 포물선이므로 Nuri도 그렇게 준다 (`steady_developed`).
function ramped_tee(cells)
    table(pairs...) = Dict{String, Any}(pairs...)
    signal = table("type" => "table", "times" => RAMP_TIMES, "factors" => RAMP_FACTORS)
    inflow = table("name" => "in", "faces" => [2], "type" => "inflow", "velocity" => 100 * VISCOSITY / DIAMETER, "profile" => "steady_developed", "time_profile" => signal)
    result = run_flow3d(table("fluid" => table("viscosity" => VISCOSITY, "density" => DENSITY),
        "geometry" => table("step" => joinpath(@__DIR__, "..", "examples", "step", "pipe_tee.step")), "grid" => table("cell_size" => DIAMETER / cells),
        "port" => Any[inflow, table("name" => "main", "faces" => [3], "type" => "pressure"), table("name" => "branch", "faces" => [5], "type" => "pressure")]))
    history = port_histories(result.history, 3)
    times = result.history.times
    # 표의 시각에는 꼭 단계가 끝난다. 압력은 그 시각에 꺾이므로, 앞쪽 단계 두 개 사이를 직선으로 읽는다.
    function at_moment(values, time)
        row = clamp(searchsortedfirst(times, time - 1e-9), 2, length(times))
        return values[row-1] + (values[row] - values[row-1]) * (time - times[row-1]) / (times[row] - times[row-1])
    end
    drops = [at_moment(history.pressures[:, 1] .- history.pressures[:, 2], time) for (time, _, _) in RAMP_OPENFOAM]
    shares = [at_moment(-history.flow_rates[:, 3] ./ history.flow_rates[:, 1], time) for (time, _, _) in RAMP_OPENFOAM]
    # 압력 차는 0을 지나므로, 오차를 가장 큰 압력 차로 나눈다.
    drop_errors = (drops .- getindex.(RAMP_OPENFOAM, 2)) ./ maximum(abs, getindex.(RAMP_OPENFOAM, 2))
    return (; drops, shares, drop_errors, share_errors=shares .- last.(RAMP_OPENFOAM))
end

# I11: 정한 유량이 맥동하는 곧은 관 (Womersley 수 4, 평균 Re 50, 흔들리는 폭 50%). 압력 강하를 Womersley의 해와 견준다.
function pulsating_inflow(cells, grid_type)
    table(pairs...) = Dict{String, Any}(pairs...)
    velocity, length_m = 50 * VISCOSITY / DIAMETER, 0.04
    omega = 16 * VISCOSITY / (DIAMETER / 2)^2
    z = 4 * im^1.5
    period = 2 * pi / omega
    signal = table("type" => "sine", "frequency_hz" => 1 / period, "amplitude" => 0.5)
    result = run_flow3d(table("fluid" => table("viscosity" => VISCOSITY, "density" => DENSITY),
        "geometry" => table("step" => joinpath(@__DIR__, "..", "examples", "step", "straight_pipe.step")),
        "grid" => table("cell_size" => DIAMETER / cells, "type" => grid_type), "time" => table("end_time" => 2 * period),
        "port" => Any[table("name" => "in", "faces" => [3], "type" => "inflow", "velocity" => velocity, "time_profile" => signal),
                      table("name" => "out", "faces" => [2], "type" => "pressure")]))
    times = result.history.times
    selected = findall(>(period), times)
    pressures = port_histories(result.history, 2).pressures
    matrix = [part(omega * time) for time in times[selected], part in (sin, cos, one)]
    sine, cosine, mean = matrix \ (pressures[selected, 1] .- pressures[selected, 2])
    exact = 0.5 * velocity * DENSITY * length_m * im * omega / (1 - 2 * bessel(1, z) / (z * bessel(0, z)))
    amplitude = complex(sine, cosine) / exact
    return (mean=mean / (32 * VISCOSITY * DENSITY * velocity * length_m / DIAMETER^2) - 1, amplitude=abs(amplitude) - 1, phase=rad2deg(angle(amplitude)))
end

# 포트로 드나드는 운동량과 포트의 압력에서 구한 벽의 힘: F = −Σ (p A + ρ ∫u_n² dA) n (n은 유체 바깥 법선)
function momentum_balance(simulation)
    force = zeros(3)
    rings, spokes = 24, 48
    for (number, opening) in enumerate(simulation.openings)
        port = opening.port
        normal = zeros(3)
        normal[port.axis] = port.side
        first_tangent, second_tangent = [circshift(abs.(normal), shift) for shift in 1:2]
        radius = sqrt(port.area_m2 / pi)
        squared = 0.0
        for ring in 1:rings, spoke in 1:spokes
            distance = radius * sqrt((ring - 0.5) / rings)
            angle = 2 * pi * spoke / spokes
            point = collect(port.center) .+ distance .* (cos(angle) .* first_tangent .+ sin(angle) .* second_tangent)
            squared += velocity_at(simulation, Tuple(point))[port.axis]^2 / (rings * spokes)
        end
        force .-= (port_pressure(simulation, number) + DENSITY * squared) * port.area_m2 .* normal
    end
    return Tuple(force)
end

# 사각형 목록 (꼭짓점 네 개, 유체 바깥에서 볼 때 반시계 방향)을 STL로 쓰고 면을 읽는다.
function faces_from_quads(quads)
    path = tempname() * ".stl"
    open(path, "w") do io
        println(io, "solid shape")
        for (a, b, c, d) in quads, triangle in ((a, b, c), (a, c, d))
            println(io, "facet normal 0 0 0\nouter loop")
            foreach(corner -> println(io, "vertex ", join(corner, " ")), triangle)
            println(io, "endloop\nendfacet")
        end
        println(io, "endsolid shape")
    end
    return boundary_faces(read_stl(path))
end

# 축 방향이 `direction`이고 양 끝이 축에 수직인 관 (길이 40 mm). 포트 면은 격자에 비스듬하다.
function slanted_pipe(direction)
    axis = normalize(collect(Float64, direction))
    side = normalize(cross(axis, abs(axis[3]) < 0.9 ? [0.0, 0.0, 1.0] : [1.0, 0.0, 0.0]))
    other = cross(axis, side)
    count = 96
    corner(k, s) = Tuple(s .* axis .+ DIAMETER / 2 .* (cos(2 * pi * k / count) .* side .+ sin(2 * pi * k / count) .* other))
    quads = []
    for k in 1:count
        push!(quads, (corner(k, 0.0), corner(k + 1, 0.0), corner(k + 1, 0.04), corner(k, 0.04)))
    end
    for k in 1:2:count
        push!(quads, ((0.0, 0.0, 0.0), corner(k + 2, 0.0), corner(k + 1, 0.0), corner(k, 0.0)))
        push!(quads, (Tuple(0.04 .* axis), corner(k, 0.04), corner(k + 1, 0.04), corner(k + 2, 0.04)))
    end
    catalog = faces_from_quads(quads)
    ends = [findfirst(face -> face.kind == "plane" && sign * dot(collect(face.direction), axis) > 0.99, catalog.faces) for sign in (-1, 1)]
    return catalog, ends, axis
end

# I4: 비스듬한 관, Re 5. 압력 강하와 벽 마찰력 (= Δp A)
# I8: 같은 관을 옥트리로 푼다. 가운데 12 mm 상자의 칸은 절반 크기다.
function slanted_port_pipe(direction, cells; octree=false)
    catalog, ends, axis = slanted_pipe(direction)
    velocity = 5 * VISCOSITY / DIAMETER
    ports = [FlowPort("in", catalog, ends[1:1]; velocity=velocity, profile=:developed), FlowPort("out", catalog, ends[2:2]; pressure=0.0)]
    if octree
        region = FluidRegion(catalog, ports)
        tree = internal_octree(region, DIAMETER / cells; cells_across=cells)
        refine_box!(tree, Tuple(0.02 .* axis .- 0.006), Tuple(0.02 .* axis .+ 0.006); level=1)
        simulation = InternalOctreeSimulation(region, tree; nu=VISCOSITY, density=DENSITY, reference_velocity=velocity, reference_length=DIAMETER)
        status = run_until_steady!(simulation; end_time=400.0)
    else
        simulation, status = solve_ports(catalog, ports, cells, velocity)
    end
    exact = poiseuille_gradient(velocity) * 0.04
    drop = port_pressure(simulation, 1) - port_pressure(simulation, 2)
    friction = dot(collect(wall_force(simulation, WallForceSampler(simulation)).friction), axis)
    return (steady=status.steady, drop_error=drop / exact - 1, friction_error=friction / (exact * pi * DIAMETER^2 / 4) - 1)
end

bessel(order, z) = sum((-1)^k * (z / 2)^(2k + order) / (factorial(k) * factorial(k + order)) for k in 0:18)

# I5: 맥동 흐름 (Womersley 수 4). 압력 차이 ρ G L sin(ωt)에 대한 유량과 마찰력의 크기와 늦음 (도)
function womersley_pipe(cells)
    catalog = step_faces("straight_pipe.step")
    omega = 16 * VISCOSITY / (DIAMETER / 2)^2
    area = pi * DIAMETER^2 / 4
    z = 4 * im^1.5
    response = area / (im * omega) * (1 - 2 * bessel(1, z) / (z * bessel(0, z)))
    velocity = VISCOSITY / DIAMETER
    acceleration = velocity * area / abs(response)
    period = 2 * pi / omega
    ports = [FlowPort("in", catalog, [3]; pressure=acceleration * 0.04, time_factor=SineSignal(1 / period, 1.0; mean=0.0)),
             FlowPort("out", catalog, [2]; pressure=0.0)]
    simulation = InternalFlowSimulation(FluidRegion(catalog, ports), DIAMETER / cells; nu=VISCOSITY, density=DENSITY,
                                        reference_velocity=velocity, reference_length=DIAMETER)
    recorder = InternalFlowRecorder(["wall" => WallForceSampler(simulation)])
    run_internal_transient!(simulation; end_time=2 * period, recorder=recorder, largest_step=period / 100)
    selected = findall(>=(period), recorder.times)
    matrix = [part(omega * time) for time in recorder.times[selected], part in (sin, cos, one)]
    amplitude(name) = begin
        column = findfirst(==(name), recorder.names)
        sine, cosine = matrix \ [recorder.values[row][column] for row in selected]
        complex(sine, cosine)
    end
    flow = amplitude("in_flow_rate_m3_s") / (response * acceleration)
    friction = amplitude("wall_friction_force_x_N") / (DENSITY * 0.04 * acceleration * (area - im * omega * response))
    return (flow=abs(flow) - 1, flow_phase=rad2deg(angle(flow)), friction=abs(friction) - 1, friction_phase=rad2deg(angle(friction)))
end

# I6: 안쪽 원통이 도는 고리 틈 (4 mm와 8 mm, 길이 10 mm). 토크 4π μ Ω r₁² r₂²/(r₂² − r₁²) L
function rotating_cylinder(cells)
    inner, outer, length = 0.004, 0.008, 0.01
    count = 96
    corner(r, k, x) = (x, r * cos(2 * pi * k / count), r * sin(2 * pi * k / count))
    quads = []
    for k in 1:count
        push!(quads, (corner(outer, k, 0.0), corner(outer, k + 1, 0.0), corner(outer, k + 1, length), corner(outer, k, length)))
        push!(quads, (corner(inner, k, 0.0), corner(inner, k, length), corner(inner, k + 1, length), corner(inner, k + 1, 0.0)))
        push!(quads, (corner(inner, k, 0.0), corner(inner, k + 1, 0.0), corner(outer, k + 1, 0.0), corner(outer, k, 0.0)))
        push!(quads, (corner(inner, k, length), corner(outer, k, length), corner(outer, k + 1, length), corner(inner, k + 1, length)))
    end
    catalog = faces_from_quads(quads)
    curved = sort(findall(face -> face.kind == "curved", catalog.faces); by=face -> catalog.faces[face].area_m2)
    ends = findall(face -> face.kind == "plane", catalog.faces)
    speed = 5 * VISCOSITY / (inner * (outer - inner))
    region = FluidRegion(catalog, [FlowPort("a", catalog, ends[1:1]; pressure=0.0), FlowPort("b", catalog, ends[2:2]; pressure=0.0)],
                         [SlidingWall(catalog, curved[1:1]; angular_velocity=(speed, 0.0, 0.0))])
    simulation = InternalFlowSimulation(region, (outer - inner) / cells; nu=VISCOSITY, density=DENSITY,
                                        reference_velocity=speed * inner, reference_length=outer - inner)
    run_until_steady!(simulation; end_time=12.0, steady_tolerance=2e-3)
    exact = 4 * pi * DENSITY * VISCOSITY * speed * inner^2 * outer^2 / (outer^2 - inner^2) * length
    torque(face) = wall_force(simulation, WallForceSampler(simulation, [face])).moment[1]
    return (inner=-torque(curved[1]) / exact - 1, outer=torque(curved[2]) / exact - 1)
end

# I7: 가는 관 (지름 4 mm)이 큰 통 (지름 16 mm)을 지나는 형상, Re 10. 옥트리 답을 같은 칸 크기의 균일 격자와 비교한다.
# 균일 격자 D/h = 12의 값을 적어 둔다 (작업 133의 식): 압력 강하 0.131920 Pa, 압력을 푸는 칸 101024개. 풀이 식을 고치면 다시 구한다.
const TANK_UNIFORM_DROP = 0.131920
const TANK_UNIFORM_CELLS = 101024

# I9: 같은 형상, Re 100, 관 지름에 칸 8개. 풀이 결과로 칸을 더 나눈다. 균일 격자 값: 1.529541 Pa, 칸 30768개.
const TANK_JET_UNIFORM_DROP = 1.529541
const TANK_JET_UNIFORM_CELLS = 30768

function pipe_tank_octree(catalog, cells, reynolds; refine)
    diameter = 0.004
    velocity = reynolds * VISCOSITY / diameter
    ports = [FlowPort("in", catalog, [7]; velocity=velocity, profile=:developed), FlowPort("out", catalog, [6]; pressure=0.0)]
    region = FluidRegion(catalog, ports)
    simulation = InternalOctreeSimulation(region, internal_octree(region, diameter / cells; cells_across=cells); nu=VISCOSITY, density=DENSITY,
                                          reference_velocity=velocity, reference_length=diameter)
    if refine
        simulation, status = solve_refined_octree(simulation, diameter / cells; cells_across=cells, end_time=30.0)
    else
        status = run_until_steady!(simulation; end_time=30.0, steady_tolerance=1e-3)
    end
    drop = port_pressure(simulation, 1) - port_pressure(simulation, 2)
    force = wall_force(simulation, WallForceSampler(simulation))
    # 두 포트의 속도 분포가 같으므로 벽이 받는 힘은 압력 강하 × 관의 넓이다.
    return (steady=status.steady, drop=drop, cells=count(simulation.grid.active_cells),
            force_error=(force.pressure[1] + force.friction[1]) / (drop * ports[1].area_m2) - 1)
end

@testset "115, 117, 120, 121. 내부 유동" begin
    # 유동의 오차가 0.1 % 아래다. 원을 다각형으로 바꾼 오차 (2 μm이면 압력 강하 약 0.05 %)가 섞이지 않게 형상을 더 곱게 읽는다.
    pipe = step_faces("straight_pipe.step"; tolerance_m=2e-7)
    # 홀수이면 축이 칸 가운데에 놓여서 오차가 가장 큰 쪽이다. 8, 12.3, 16개의 오차는 0.2 % 아래이고 부호가 바뀐다 (작업 133).
    errors = map((7.0, 11.0, 17.0)) do cells
        result = straight_pipe(pipe, cells)
        @printf("INTERNAL_FLOW I1 pipe D/h=%.1f pressure_drop_error=%.4f friction_error=%.4f\n", cells, result.error, result.friction_error)
        @test result.steady
        @test abs(result.friction_error) < 0.03
        abs(result.error)
    end
    @test errors[1] > errors[2] > errors[3]
    @test errors[1] < 0.03
    @test errors[3] < 0.01

    tilted = step_faces("tilted_pipe.step")
    for cells in (8.0, 12.3)
        result = tilted_pipe(tilted, cells)
        @printf("INTERNAL_FLOW I2 tilted pipe D/h=%.1f gradient_error=%.4f\n", cells, result.error)
        @test result.steady
        @test abs(result.error) < 0.03
    end

    result = pipe_tee(step_faces("pipe_tee.step"), 12.0)
    @printf("INTERNAL_FLOW I3 tee D/h=12 drop=%.5f Pa (%.2f%%) branch_share=%.4f (%.2f%%) balance=%.1e\n", result.drop,
            100 * (result.drop / TEE_PRESSURE_DROP - 1), result.share, 100 * (result.share / TEE_BRANCH_SHARE - 1), result.balance)
    @test result.steady
    @test result.drop ≈ TEE_PRESSURE_DROP rtol = 0.03
    @test result.share ≈ TEE_BRANCH_SHARE rtol = 0.03
    @test result.balance < 1e-5
    @printf("INTERNAL_FLOW I3 tee wall force against momentum balance error=%.4f\n", result.force_error)
    @test result.force_error < 0.05

    for (direction, cells) in (((1, 1, 0), 8.0), ((1, 1, 0), 12.3), ((1, 2, 3), 8.0), ((1, 2, 3), 12.3))
        result = slanted_port_pipe(direction, cells)
        @printf("INTERNAL_FLOW I4 slanted ports %s D/h=%.1f drop_error=%.4f friction_error=%.4f\n", direction, cells, result.drop_error, result.friction_error)
        @test result.steady
        @test abs(result.drop_error) < 0.03
        @test abs(result.friction_error) < 0.03
    end

    result = womersley_pipe(12.3)
    @printf("INTERNAL_FLOW I5 womersley D/h=12.3 flow=%.4f phase=%.2f deg friction=%.4f phase=%.2f deg\n", result.flow, result.flow_phase, result.friction, result.friction_phase)
    @test abs(result.flow) < 0.03
    @test abs(result.flow_phase) < 3
    @test abs(result.friction) < 0.05

    for (cells, grid_type) in ((11, "uniform"), (17, "uniform"), (11, "octree"))
        result = pulsating_inflow(cells, grid_type)
        @printf("INTERNAL_FLOW I11 pulsating inflow %s D/h=%d mean=%.4f amplitude=%.4f phase=%.2f deg\n", grid_type, cells, result.mean, result.amplitude, result.phase)
        @test abs(result.mean) < 0.02
        @test abs(result.amplitude) < 0.01
        @test abs(result.phase) < 0.5
    end

    for cells in (6, 10)
        result = rotating_cylinder(cells)
        @printf("INTERNAL_FLOW I6 rotating cylinder gap/h=%d inner_torque=%.4f outer_torque=%.4f\n", cells, result.inner, result.outer)
        @test abs(result.inner) < 0.03
        @test abs(result.outer) < 0.03
    end

    result = pipe_tank_octree(step_faces("pipe_tank.step"), 12, 10; refine=false)
    drop_error = result.drop / TANK_UNIFORM_DROP - 1
    @printf("INTERNAL_FLOW I7 pipe and tank octree D/h=12 cells=%d (uniform %d) drop_error=%.4f force_error=%.4f\n",
            result.cells, TANK_UNIFORM_CELLS, drop_error, result.force_error)
    @test result.steady
    @test abs(drop_error) < 0.03
    @test abs(result.force_error) < 0.03
    @test result.cells < TANK_UNIFORM_CELLS / 4

    for direction in ((1, 1, 0), (1, 2, 3))
        result = slanted_port_pipe(direction, 8.0; octree=true)
        @printf("INTERNAL_FLOW I8 slanted ports octree %s D/h=8 and 16 drop_error=%.4f friction_error=%.4f\n", direction, result.drop_error, result.friction_error)
        @test result.steady
        @test abs(result.drop_error) < 0.03
        @test abs(result.friction_error) < 0.03
    end

    result = pipe_tank_octree(step_faces("pipe_tank.step"), 8, 100; refine=true)
    drop_error = result.drop / TANK_JET_UNIFORM_DROP - 1
    @printf("INTERNAL_FLOW I9 jet in tank refined octree Re=100 D/h=8 cells=%d (uniform %d) drop_error=%.4f\n",
            result.cells, TANK_JET_UNIFORM_CELLS, drop_error)
    @test result.steady
    @test abs(drop_error) < 0.01
    @test result.cells < TANK_JET_UNIFORM_CELLS / 3

    results = map((7, 11, 16)) do cells
        result = ramped_tee(cells)
        drop_error, share_error = maximum(abs, result.drop_errors), maximum(abs, result.share_errors)
        @printf("INTERNAL_FLOW I10 ramped tee D/h=%d drop_error=%.4f (of largest) share_error=%.4f\n", cells, drop_error, share_error)
        for ((time, drop, share), found_drop, found_share) in zip(RAMP_OPENFOAM, result.drops, result.shares)
            @printf("INTERNAL_FLOW I10   t=%.2f s drop=%.4f Pa (OpenFOAM %.4f) branch_share=%.4f (%.4f)\n", time, found_drop, drop, found_share, share)
        end
        @test drop_error < 0.03
        @test share_error < (cells == 7 ? 0.05 : 0.03)
        result.drops
    end
    # 칸을 줄일 때 압력 차가 바뀌는 크기. OpenFOAM과의 차이보다 작으므로, 남은 차이는 Nuri의 칸 크기 때문이 아니다.
    changes = [maximum(abs, results[number+1] .- results[number]) / maximum(abs, results[end]) for number in 1:2]
    @printf("INTERNAL_FLOW I10 change of drop between grids 7-11: %.4f, 11-16: %.4f (of largest)\n", changes...)
    @test maximum(changes) < 0.01
end

end
