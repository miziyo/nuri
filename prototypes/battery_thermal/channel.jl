# Nuri에서 만든 전지 회로와 기존 STEP 냉각판으로 여러 영역의 정상 열전달을 시험한다.
module ChannelModule

using LinearAlgebra
using SparseArrays
using TOML
import NuriCore
import NuriFlow3D as Flow
import NuriHeat3D as Heat
import NuriCoupling3D as Coupling
include("native_case.jl")
using .NativeModule

export channel_case, solve_channel

"""
    channel_case(original, layout; spacing_m=nothing, speed_m_s=nothing)

셀의 체적 열원 q = Q/V를 유지하고 평판을 물길이 있는 기존 STEP 냉각판으로 바꾼다.
열원은 1D 회로의 시간 평균이다. 판에 있던 기존 열유속과 평판 대류 조건은 가져오지 않는다.
"""
function channel_case(original, layout; spacing_m=nothing, speed_m_s=nothing)
    settings = layout["channel"]
    reference = NuriCore.load_case(settings["case_file"])
    if reference.solver != "conjugate_heat3d"
        throw(ArgumentError("물길과 냉각판이 있는 conjugate_heat3d 예제가 필요합니다."))
    end
    drawing = layout["thermal_layout"]
    corner = settings["plate_corner_m"]
    if length(corner) != 3 || !all(isfinite, corner)
        throw(ArgumentError("냉각판 한쪽 모서리의 세 좌표가 필요합니다."))
    end
    spacing = spacing_m === nothing ? get(settings, "solid_spacing_m", 0.002) : spacing_m
    converted = native_module_case(original, drawing; spacing_m=spacing)
    solid = converted.generated
    delete!(solid, "boundary")
    for part in solid["part"]
        if part["name"] == "plate"
            part["geometry"] = deepcopy(reference.params["solid"]["geometry"])
        else
            box = only(part["geometry"]["shapes"])
            box["center"] = box["center"] .+ corner
        end
    end
    for probe in solid["probe"]
        probe["point"] = probe["point"] .+ corner
    end
    flow = deepcopy(reference.params["flow"])
    inlet = only(port for port in flow["port"] if port["type"] == "inflow")
    speed = speed_m_s === nothing ? settings["inlet_speed_m_s"] : speed_m_s
    if !isfinite(speed) || speed <= 0
        throw(ArgumentError("입구 속도(m/s)는 양수여야 합니다."))
    end
    inlet["temperature"] = drawing["coolant_K"]
    inlet["velocity"] = speed
    return (; solid, flow, power_W=converted.powers, speed_m_s=speed)
end

# 열유속은 판과 유체 사이에만 건다. W의 열 하나는 벽 조각 하나를 고체의 자유 절점에 분배한다.
# 모든 조각에서 가중치 합이 1이어야 유체가 얻은 열이 곧 고체가 잃은 열이다.
function coupled_surface(operator, simulation, fluid)
    assembly = operator.problem
    space = operator.space
    index = only(findall(==("plate"), assembly.names))
    plate = assembly.problems[index]
    plate_space = space.parts[index]
    faces = Coupling.touching_faces(simulation, plate.shape)
    walls = [fluid.boundaries; Flow.HeatBoundary("interface", faces, Flow.FixedWallTemperature(0.0))]
    contact = length(walls)
    solver = Flow.InternalHeatSolver(simulation, walls; conductivity=fluid.conductivity, specific_heat=fluid.specific_heat)
    patches = Flow.wall_patches(solver, contact)
    areas = [patch.area_m2 for patch in patches]
    Coupling.check_free_surface(plate, plate_space, [patch.center for patch in patches])
    # 이 계수는 반복을 안정화하며 수렴하면 같은 온도 항끼리 상쇄된다.
    factor = 4 * fluid.conductivity / simulation.reference_length
    distribution = Heat.SurfaceExchange(plate, plate_space, Coupling.spread_points.(patches), areas, factor)
    rows, columns, values = findnz(distribution.weights)
    weights = sparse(rows .+ space.first_free[index], columns, values, Heat.free_count(space), length(areas))
    spread_error = maximum(abs, sum(weights; dims=1) .- 1)
    if spread_error > 1e-10
        throw(ErrorException("물길 표면에서 열 분배 가중치의 합이 1이 아닙니다."))
    end
    conductance = distribution.conductances_W_K
    matrix = Heat.symmetrize(operator.stiffness + weights * Diagonal(conductance) * weights')
    factors = Heat.incomplete_cholesky(matrix)
    load_W = Heat.assemble_load(operator, 0.0)
    return (; solver, contact, weights, conductance, matrix, factors, load_W, spread_error, areas)
end

# 정상 유속의 작은 연속 방정식 오차가 절대 온도와 곱해져 열수지에 남는다.
# 열 방정식의 항을 바꾸지 않고 마지막 유속장에서만 압력 투영을 한 번 더 한다.
function settle_mass!(simulation)
    initial_rate = Flow.port_flow_rate(simulation, 1) + Flow.port_flow_rate(simulation, 2)
    before = Flow.max_divergence(simulation)
    saved = simulation.poisson_tolerance
    try
        simulation.poisson_tolerance = min(saved, 1e-10 * simulation.reference_velocity)
        Flow.project_internal!(simulation, simulation.u)
    finally
        simulation.poisson_tolerance = saved
    end
    final_rate = Flow.port_flow_rate(simulation, 1) + Flow.port_flow_rate(simulation, 2)
    after = Flow.max_divergence(simulation)
    return (; initial_rate, final_rate, before, after)
end

function match_wall(operator, simulation, fluid)
    mass = settle_mass!(simulation)
    surface = coupled_surface(operator, simulation, fluid)
    space = operator.space
    evaluations = 0
    function exchange(wall_K)
        evaluations += 1
        liquid = Flow.solve_internal_heat(surface.solver, fluid.temperatures; tolerance=1e-11,
            conditions=Dict(surface.contact => Flow.WallTemperatureField(wall_K)))
        from_solid_W = [sample.flux_W_m2 * sample.area_m2 for sample in liquid.wall if sample.boundary == surface.contact]
        right_W = surface.load_W + surface.weights * (surface.conductance .* wall_K .- from_solid_W)
        initial_K = fill(sum(wall_K) / length(wall_K), length(right_W))
        change_K, stats = Heat.solve_spd(surface.matrix, right_W - surface.matrix * initial_K;
            preconditioner=surface.factors, tolerance=1e-10)
        free_K = initial_K + change_K
        solid = Heat.HeatSolution(operator, free_K, Heat.expand_solution(space, free_K), stats)
        mismatch_K = surface.weights' * free_K - wall_K
        return (; liquid, solid, from_solid_W, mismatch_K)
    end
    inlet_K = first(value for value in fluid.temperatures if value !== nothing)
    start_K = fill(Float64(inlet_K), length(surface.areas))
    initial_error = exchange(start_K).mismatch_K
    function apply!(result, change)
        result .= initial_error .- exchange(start_K .+ change).mismatch_K
        return result
    end
    offset, iterations, reached = Flow.gmres(apply!, initial_error, nothing;
        tolerance=1e-8, absolute_tolerance=1e-9 * sqrt(length(start_K)), max_iterations=100)
    if !reached
        throw(ErrorException("물길과 판의 경계 온도가 수렴하지 않았습니다."))
    end
    solution = exchange(start_K .+ offset)
    return (; solution..., mass, iterations, evaluations, wall_gap_K=maximum(abs, solution.mismatch_K),
        spread_error=surface.spread_error, wall_area_m2=sum(surface.areas), patches=length(surface.areas))
end

"""
    solve_channel(input)

고체 여러 개와 물길 하나에서 벽 온도 Tₛ = T𝒻와 양쪽 열유량 Qₛ + Q𝒻 = 0을 만족하도록 푼다.
각 접촉면과 물길에서 에너지 보존의 오차를 따로 계산한다. 전기 회로로 온도를 되먹이지 않는다.
"""
function solve_channel(input)
    assembly, settings = Heat.heat_assembly_from_case(input.solid)
    space = Heat.assembly_space(assembly, settings)
    operator = Heat.assemble_operator(assembly, space)
    if length(operator.links) != length(input.power_W)
        throw(ErrorException("모든 셀이 냉각판에 한 번씩 닿아야 합니다."))
    end
    coupled = Ref{Any}(nothing)
    function solve_thermal(simulation, fluid)
        coupled[] = match_wall(operator, simulation, fluid)
        return coupled[].liquid
    end
    flow = Flow.run_flow3d_internal(input.flow; base_directory=pwd(), solve_heat=solve_thermal)
    if !flow.run_status.steady || coupled[] === nothing
        throw(ErrorException("정상 물길 흐름과 열 해를 모두 얻어야 합니다."))
    end
    result = coupled[]
    wall_W = sum(result.from_solid_W)
    conditions, source_W = Heat.boundary_heat(result.solid)
    contacts_W = Heat.link_heat(result.solid)
    differences = Float64[]
    for (index, link) in enumerate(operator.links)
        if assembly.names[link.b] != "plate"
            throw(ErrorException("전지끼리 닿은 곳이 있습니다."))
        end
        name = assembly.names[link.a]
        push!(differences, contacts_W[index] - input.power_W[name])
    end
    peak_K = [maximum(view(result.solid.temperature_K, Heat.part_nodes(space, i))) for i in eachindex(assembly.names)]
    summary = Dict{String, Any}(
        "speed_m_s" => input.speed_m_s, "source_W" => source_W, "input_W" => sum(values(input.power_W)),
        "wall_heat_W" => wall_W, "wall_gap_K" => result.wall_gap_K,
        "contacts_W" => contacts_W, "max_contact_error_W" => maximum(abs, differences),
        "solid_balance_W" => source_W + sum(conditions; init=0.0) - wall_W,
        "fluid_balance_W" => result.liquid.balance_W, "wall_area_m2" => result.wall_area_m2,
        "parts" => assembly.names, "nodes" => Heat.free_count(space),
        "iterations" => result.iterations, "evaluations" => result.evaluations, "patches" => result.patches,
        "spread_error" => result.spread_error, "peak_K" => peak_K,
        "inlet_K" => first(result.liquid.port_temperatures_K), "outlet_K" => last(result.liquid.port_temperatures_K),
        "steps" => flow.run_status.steps, "flow_m3_s" => Flow.port_flow_rate(flow.simulation, 1),
        "outlet_m3_s" => Flow.port_flow_rate(flow.simulation, 2),
        "continuity_before_m3_s" => result.mass.initial_rate, "continuity_after_m3_s" => result.mass.final_rate,
        "divergence_before_s_inv" => result.mass.before, "divergence_after_s_inv" => result.mass.after)
    return (; summary, solid=result.solid, liquid=result.liquid)
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    using NuriCore
    using TOML
    using .ChannelModule
    if length(ARGS) ∉ 3:5
        error("channel.jl 회로.toml 배치.toml 새결과.toml [고체간격_m] [유속_m_s]")
    end
    if ispath(ARGS[3])
        error("기존 결과를 보호하려면 새 출력 경로를 지정하세요.")
    end
    spacing_m = length(ARGS) >= 4 ? parse(Float64, ARGS[4]) : nothing
    speed_m_s = length(ARGS) >= 5 ? parse(Float64, ARGS[5]) : nothing
    input = channel_case(NuriCore.load_case(ARGS[1]), TOML.parsefile(ARGS[2]); spacing_m=spacing_m, speed_m_s=speed_m_s)
    result = solve_channel(input)
    TOML.print(result.summary; sorted=true)
    open(ARGS[3], "w") do stream
        TOML.print(stream, result.summary; sorted=true)
    end
end
