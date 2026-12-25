# 케이스 파일로 1D 회로와 3D 부품을 이은 정상 상태나 시간 변화를 푼다 (솔버 이름 "circuit_part3d").

const CIRCUIT_KEYS = Set(["block", "connection", "simulation"])
const PART_KEYS = Set(["component", "flow", "solid", "interface"])
const COUPLING_KEYS = Set(["tolerance", "max_iterations", "reference_temperature"])
const TIME_KEYS = Set(["end_time", "step"])
const OUTPUT_KEYS = Set(["history"])

"""
    CircuitPartCaseResult

`circuit_part3d` 솔버의 결과: 유동 `flow` (`NuriFlow3D.FlowCaseResult`), 고체와 이은 온도 `heat` (고체가 없으면 `nothing`), 고체의 보고값 `solid_report`,
회로의 마지막 풀이 `circuit` (`NuriSystem.SimulationResult`), 번갈아 풀기의 기록 `history` (`CouplingStep` 목록), 부품의 보고값 `report`, 판단 기록 `decisions`.
`[time]`이 있으면 `history`는 시각 0의 정상 상태를 찾은 기록, `steps`는 시각마다의 값 (`TransientPartStep` 목록), 나머지는 끝 시각의 값이다. 없으면 `steps`는 비어 있다.
"""
struct CircuitPartCaseResult
    flow::NuriFlow3D.FlowCaseResult
    heat::Union{Nothing, ConjugateHeatSolution}
    solid_report::Vector{Pair{String, Float64}}
    circuit::NuriSystem.SimulationResult
    history::Vector{CouplingStep}
    steps::Vector{TransientPartStep}
    report::Vector{Pair{String, Float64}}
    decisions::NuriCore.DecisionLog
end

"""
    run_circuit_part_case(params; base_directory=".", monitor=nothing) -> CircuitPartCaseResult

- `[circuit]`: 1D 회로. `[[circuit.block]]`, `[[circuit.connection]]`은 `system` 케이스와 같다. 회로 안에 `type = "external_part_tl"`인 부품이
  하나 있어야 한다. 이 자리를 3D로 푼다. `[circuit.simulation]` (선택)은 `method`, `relative_tolerance`, `absolute_tolerance` 같은 적분 설정이다.
- `[part]`: 3D 부품. `[part.flow]`는 `flow3d` 케이스와 같지만 `[part.flow.fluid]`는 쓰지 않는다. 물성은 회로의 액체에서 온다.
  포트는 유입 하나와 압력 하나다. 유입 포트의 `velocity` (또는 `flow_rate`)와 `temperature`는 처음 짐작이다. 답은 회로가 정한다.
  `[part.solid]`와 `[part.interface]` (선택)는 `conjugate_heat3d` 케이스와 같다. `component` (선택)는 회로 안 부품의 이름이다.
- `[coupling]` (선택): `tolerance` (기본 1e-3), `max_iterations` (기본 12),
  `reference_temperature` (K): 3D의 밀도와 점성을 정하는 온도. 기본 "auto"는 유입 포트의 처음 짐작이다.
- `[time]` (선택): 있으면 시각 0의 입력으로 정상 상태를 찾고, 거기서 `end_time` (s)까지 시간에 따라 푼다. `step` (s)은 1D와 3D가 값을 주고받는 간격이다
  (기본 "auto"). 회로의 신호 블록 (예: `step`, `ramp`)으로 펌프 등을 바꾼다. 열은 `[[part.solid.boundary]]`와 `[[part.flow.heat]]`의 `kind = "heat_flux"`,
  `[part.solid.source]`에 `time_profile`을 써서 바꾼다 (`flow3d` 포트의 `time_profile`과 같은 표). `[part.solid.material]`에 `density`와 `specific_heat`가 있어야 한다.
- `[output]` (선택): `history`: 시각마다의 값을 쓸 CSV 파일.

정상 상태에서는 층류와 난류를 푼다. 난류 모형은 처음 짐작한 유량으로 정한다. 회로가 준 유량이 다른 쪽이면 그 유량에서 다시 정해 처음부터 푼다.
시간에 따라 풀 때는 층류만 푼다. 그때 3D의 흐름은 그 순간의 유량에 맞는 정상 흐름이다. 끓음은 계산하지 않는다.
"""
function run_circuit_part_case(params::AbstractDict; base_directory::AbstractString=".", monitor=nothing)
    for _ in 1:LARGEST_FLOW_MODEL_CHANGES
        try
            return solve_circuit_part(params, base_directory, monitor; keeps_flow_model=false)
        catch exception
            if !isa(exception, OtherFlowModel)
                rethrow()
            end
            params = with_first_velocity(params, exception.velocity_m_s)
        end
    end
    return solve_circuit_part(params, base_directory, monitor; keeps_flow_model=true)
end

const LARGEST_FLOW_MODEL_CHANGES = 2

# 회로가 준 유량 (평균 속도)이 지금 모형 (층류나 난류)의 범위를 벗어났다. 그 속도에서 모형을 다시 고른다.
struct OtherFlowModel <: Exception
    velocity_m_s::Float64
end

# 유입 속도의 처음 짐작을 바꾼 케이스. 물성의 기준 온도는 그대로다.
function with_first_velocity(params::AbstractDict, velocity::Real)
    flow_table = params["part"]["flow"]
    inflow = inflow_entry(flow_table)
    guess = delete!(merge(inflow, Dict{String, Any}("velocity" => velocity)), "flow_rate")
    ports = Any[entry === inflow ? guess : entry for entry in flow_table["port"]]
    changed = merge(flow_table, Dict{String, Any}("port" => ports))
    return merge(params, Dict{String, Any}("part" => merge(params["part"], Dict{String, Any}("flow" => changed))))
end

function solve_circuit_part(params::AbstractDict, base_directory::AbstractString, monitor; keeps_flow_model::Bool)
    circuit_table, part_table = check_circuit_part_tables(params)
    coupling = get(params, "coupling", Dict{String, Any}())
    log = NuriCore.DecisionLog()
    system = NuriSystem.system_from_case(NuriCore.Case(circuit_case_name(params), "system", circuit_table))
    tolerance = Float64(get(coupling, "tolerance", 1e-3))
    transient = haskey(params, "time")
    circuit = SteadyCircuit(system, get(part_table, "component", nothing); method=circuit_method(circuit_table), tolerance=tolerance / 100,
                            frozen_time_s=transient ? 0.0 : nothing)
    fluid = circuit.part.fluid

    flow_table = Dict{String, Any}(part_table["flow"])
    entry = inflow_entry(flow_table)
    reference = Float64(NuriCore.decide_setting!(log, coupling, "reference_temperature"; name="coupling.reference_temperature") do
        (Float64(entry["temperature"]), "유입 포트의 처음 짐작. 3D의 물성은 이 온도의 값으로 고정한다")
    end)
    pressure = circuit.part.initial_pressure_Pa
    density = NuriNetwork.tl_density(fluid, reference, pressure).value
    flow_table["fluid"] = Dict{String, Any}("density" => density,
        "viscosity" => NuriNetwork.tl_dynamic_viscosity(fluid, reference, pressure).value / density,
        "conductivity" => NuriNetwork.tl_conductivity(fluid, reference, pressure).value,
        "specific_heat" => NuriNetwork.tl_specific_heat(fluid, reference, pressure).value)
    foreach(key -> push!(log, NuriCore.SettingDecision("part.fluid.$(key)", flow_table["fluid"][key], :auto, "회로의 액체, $(reference) K, $(pressure) Pa")),
            ("density", "viscosity", "conductivity", "specific_heat"))

    solid = haskey(part_table, "solid") ? solid_part_from_case(part_table, base_directory, log; transient=transient) : nothing
    heat_factors = take_time_profiles!(flow_table, "heat", "part.flow.heat", transient)
    history = CouplingStep[]
    steps = TransientPartStep[]
    last_circuit = Ref{Any}(nothing)
    coupled = Ref{Union{Nothing, ConjugateHeatSolution}}(nothing)
    function solve_heat(simulation, settings)
        solver = PartSolver(simulation, merge(settings, (boundaries=conditions_at(settings.boundaries, heat_factors, 0.0),)), solid, depends_on_inlet(part_table), tolerance)
        is_automatic = NuriCore.is_auto_value(get(get(flow_table, "turbulence", Dict{String, Any}()), "model", "auto"))
        function solve_at(flow, temperature)
            if is_automatic && !transient && !keeps_flow_model
                check_flow_model(simulation, solver.inlet, flow)
            end
            return solve_part!(solver, flow, temperature)
        end
        append!(history, couple_circuit(solve_at, (; law...) -> solve_steady_circuit!(circuit; law...),
                                        density * NuriFlow3D.port_flow_rate(simulation, solver.inlet), settings.temperatures[solver.inlet];
                                        tolerance=tolerance, max_iterations=Int(get(coupling, "max_iterations", 12))))
        last_circuit[] = circuit.result
        if transient
            passed, last_circuit[] = run_transient_part!(solver, circuit, last(history).circuit, settings.boundaries, heat_factors, params["time"], log)
            append!(steps, passed)
        end
        coupled[] = solver.conjugate
        return solver.solution
    end
    flow = NuriFlow3D.run_flow3d_internal(flow_table; base_directory=base_directory, monitor=monitor, solve_heat=solve_heat,
                                          adjustable_inflow=true, inflow_history=transient)
    heat = coupled[]
    if heat !== nothing
        write_solid_part(solid, heat, base_directory)
    end
    inlet = findfirst(NuriFlow3D.is_inflow, flow.simulation.region.ports)
    final_state = transient ? circuit_state(circuit, last_circuit[].outputs[circuit.block_name][:, end]) : last(history).circuit
    largest_flow = maximum(step -> step.mass_flow_kg_s, steps; init=final_state.mass_flow_kg_s)
    hottest = maximum(step -> step.wall_temperature_max_K, steps; init=maximum(values -> values[3], flow.heat.wall_temperatures_K))
    warn_part_limits!(log, flow, final_state, largest_flow, hottest, fluid, reference, density)
    report = part_report(flow, final_state, transient ? sum(flow.heat.wall_heat_W) : last(history).part.heat_W, density)
    if transient
        warn_fast_flow!(log, steps, flow.simulation, inlet)
        append!(report, transient_report(steps, flow_table["fluid"]["specific_heat"]))
        output = get(params, "output", Dict{String, Any}())
        if haskey(output, "history")
            write_part_history(joinpath(base_directory, output["history"]), steps, probe_names(part_table))
        end
    end
    return CircuitPartCaseResult(flow, heat, heat === nothing ? Pair{String, Float64}[] : solid_report(heat, solid.solid), last_circuit[], history, steps,
                                 report, log)
end

part_reynolds(simulation, inlet::Integer, velocity::Real) = velocity * NuriFlow3D.hydraulic_diameter(simulation.region.ports[inlet]) / simulation.nu

# 유량이 지금 모형의 범위를 벗어났으면 그만두고 모형을 다시 고르게 한다. 층류로 난류 범위의 흐름을 풀면 정상에 닿지 않을 수 있다.
function check_flow_model(simulation, inlet::Integer, mass_flow_kg_s::Real)
    velocity = mass_flow_kg_s / (simulation.density * simulation.region.ports[inlet].area_m2)
    # 옥트리에서는 난류 모형을 쓸 수 없으므로 다시 골라도 같다.
    if simulation isa NuriFlow3D.InternalOctreeSimulation
        return velocity
    end
    if (part_reynolds(simulation, inlet, velocity) > NuriFlow3D.PIPE_TRANSITION_REYNOLDS) != NuriFlow3D.solves_turbulence(simulation)
        throw(OtherFlowModel(velocity))
    end
    return velocity
end

# 열유속에 시각 `time_s`의 계수를 곱한 벽 조건
conditions_at(boundaries, factors::AbstractDict, time_s::Float64) =
    [haskey(factors, index) ? NuriFlow3D.HeatBoundary(boundary.name, boundary.faces, scaled_condition(boundary.condition, 1.0, factors[index](time_s)), boundary.within) : boundary
     for (index, boundary) in enumerate(boundaries)]

probe_names(part_table::AbstractDict) =
    [String(get(entry, "name", "probe$(index)")) for (index, entry) in enumerate(get(get(part_table, "solid", Dict{String, Any}()), "probe", Any[]))]

const AUTO_STEPS_PER_RUN = 200
const AUTO_STEPS_PER_PASSING = 4

# 시각 0의 정상 상태에서 시작해 끝 시각까지 푼다. 끝나면 `solver`의 온도와 흐름은 끝 시각의 값이다.
function run_transient_part!(solver, circuit::SteadyCircuit, start::CircuitState, boundaries, heat_factors, time_table::AbstractDict, log::NuriCore.DecisionLog)
    simulation, settings, solid = solver.simulation, solver.settings, solver.solid
    density = simulation.density
    heat = TransientHeat(simulation, boundaries, solver.inlet; conductivity=settings.conductivity, specific_heat=settings.specific_heat, factors_of_time=heat_factors,
                         solid=solid === nothing ? nothing : (faces=interface_faces!(solid, simulation), problem=solid.problem, space=solid.space,
                                                              changes_with_time=solid.changes_with_time))
    end_time = Float64(time_table["end_time"])
    passing = sum(heat.capacities_J_K) / heat.heat_capacity * density / start.mass_flow_kg_s
    step = Float64(NuriCore.decide_setting!(log, time_table, "step"; name="time.step") do
        largest = min(end_time / AUTO_STEPS_PER_RUN, passing / AUTO_STEPS_PER_PASSING)
        (end_time / ceil(Int, end_time / largest), "끝 시각의 1/$(AUTO_STEPS_PER_RUN)과, 유체가 부품을 지나는 시간 $(round(passing; sigdigits=3)) s의 1/$(AUTO_STEPS_PER_PASSING) 중 짧은 쪽")
    end)

    solver_flow = solver.mass_flow_kg_s
    pattern = NuriFlow3D.flow_pattern(simulation, solver.inlet)
    port = simulation.region.ports[solver.inlet]
    lowest = LOWEST_REYNOLDS * simulation.nu * density * port.area_m2 / NuriFlow3D.hydraulic_diameter(port)
    flow_map = FlowMap(solver_flow, pattern; lowest_flow_kg_s=lowest) do flow
        solve_part_flow!(solver, flow)
        NuriFlow3D.flow_pattern(simulation, solver.inlet)
    end
    first_pattern, _ = flow_at!(flow_map, start.mass_flow_kg_s)
    start_steady!(heat, first_pattern, start.mass_flow_kg_s / density, start.inlet_temperature_K)
    probes = solid === nothing ? NTuple{3, Float64}[] : [Tuple(Float64.(NuriHeat3D.required_entry(entry, "point"))) for entry in get(solid.solid, "probe", Any[])]
    steps, result = advance_circuit_part!(circuit, heat, flow_map, start; end_time_s=end_time, step_s=step, probes=probes)
    push!(log, NuriCore.SettingDecision("result.steady_flows", length(flow_map.nodes), :auto,
        "3D 흐름을 푼 유량의 수: $(join([@sprintf("%.3g", node_flow(flow_map, number)) for number in sort(collect(keys(flow_map.nodes)))], ", ")) kg/s"))
    # 보고값과 결과 파일의 흐름이 끝 시각의 유량과 맞게 한다.
    solve_part_flow!(solver, last(steps).mass_flow_kg_s)
    solver.solution, solver.conjugate = heat_solutions(heat, last(steps).inlet_temperature_K)
    return steps, result
end

function check_circuit_part_tables(params::AbstractDict)
    for name in ("circuit", "part")
        if !haskey(params, name)
            throw(ArgumentError("circuit_part3d needs a [$(name)] table"))
        end
    end
    for (name, allowed) in (("circuit", CIRCUIT_KEYS), ("part", PART_KEYS), ("coupling", COUPLING_KEYS), ("time", TIME_KEYS), ("output", OUTPUT_KEYS))
        unknown = sort([key for key in keys(get(params, name, Dict{String, Any}())) if key ∉ allowed])
        if !isempty(unknown)
            throw(ArgumentError("[$(name)] has unknown keys $(join(unknown, ", ")); available: $(join(sort(collect(allowed)), ", "))"))
        end
    end
    if haskey(params, "output") && !haskey(params, "time")
        throw(ArgumentError("[output] history needs a [time] table"))
    end
    if haskey(params, "time")
        end_time = get(params["time"], "end_time", nothing)
        if !isa(end_time, Real) || !isfinite(end_time) || end_time <= 0
            throw(ArgumentError("[time] needs a positive end_time (s), got $(repr(end_time))"))
        end
    end
    part = params["part"]
    if !haskey(part, "flow")
        throw(ArgumentError("circuit_part3d needs a [part.flow] table"))
    end
    if haskey(part["flow"], "fluid")
        throw(ArgumentError("[part.flow.fluid] cannot be used; the 3D part takes the fluid of the circuit"))
    end
    if haskey(part, "interface") && !haskey(part, "solid")
        throw(ArgumentError("[part.interface] needs [part.solid]"))
    end
    if !haskey(part, "solid") && !haskey(part["flow"], "heat")
        throw(ArgumentError("the 3D part needs heat: give [part.solid] or [[part.flow.heat]]"))
    end
    return Dict{String, Any}(params["circuit"]), part
end

circuit_case_name(params::AbstractDict) = String(get(params, "name", "circuit"))

# 회로를 푸는 적분기. 정상 상태의 답이 적분 오차로 흔들리지 않게 엄격한 값을 기본으로 쓴다.
function circuit_method(circuit_table::AbstractDict)
    settings = Dict{String, Any}("method" => "bdf", "relative_tolerance" => 1e-8, "absolute_tolerance" => 1e-10)
    given = get(circuit_table, "simulation", Dict{String, Any}())
    for key in ("t_end", "n_steps")
        if haskey(given, key)
            throw(ArgumentError("[circuit.simulation] $(key) cannot be used; the circuit runs until it is steady, or until [time] end_time"))
        end
    end
    return NuriSystem.simulation_method(merge(settings, given))
end

# 유입 포트의 표. 유입 하나와 압력 하나만 있어야 1D의 두 포트와 맞는다.
function inflow_entry(flow_table::AbstractDict)
    entries = get(flow_table, "port", Any[])
    inflows = [entry for entry in entries if get(entry, "type", nothing) == "inflow"]
    if length(entries) != 2 || length(inflows) != 1
        throw(ArgumentError("the 3D part needs two ports: one with type = \"inflow\" and one with type = \"pressure\""))
    end
    entry = only(inflows)
    if !haskey(entry, "temperature")
        throw(ArgumentError("the inflow port needs a first guess of the temperature (K)"))
    end
    return entry
end

# 열유속만 준 부품은 들어오는 온도가 바뀌어도 열이 같다.
depends_on_inlet(part_table::AbstractDict) =
    any(entry -> get(entry, "kind", nothing) != "heat_flux", get(part_table["flow"], "heat", Any[])) ||
    any(entry -> get(entry, "kind", nothing) != "heat_flux", get(get(part_table, "solid", Dict{String, Any}()), "boundary", Any[]))

# 회로가 준 유량과 온도로 3D 부품을 푼다. 유량이 거의 같으면 흐름은 다시 풀지 않는다.
mutable struct PartSolver{S, F}
    simulation::S
    settings::F
    solid::Union{Nothing, SolidPart}
    depends_on_inlet::Bool
    tolerance::Float64
    inlet::Int
    mass_flow_kg_s::Float64
    conjugate::Union{Nothing, ConjugateHeatSolution}
    solution::Union{Nothing, NuriFlow3D.HeatSolution}
end

function PartSolver(simulation, settings, solid, depends::Bool, tolerance::Float64)
    inlet = findfirst(NuriFlow3D.is_inflow, simulation.region.ports)
    # 처음 흐름이 정상에 닿지 않았으면 다시 쓰지 않는다. 유량이 같아도 이어서 풀고 정상인지 확인한다.
    first_flow = settings.steady ? simulation.density * NuriFlow3D.port_flow_rate(simulation, inlet) : Inf
    return PartSolver(simulation, settings, solid, depends, tolerance, inlet, first_flow, nothing, nothing)
end

const INLET_TEMPERATURE_STEP_K = 10.0

# 유량이 `mass_flow` (kg/s)인 정상 흐름을 푼다. 유량이 거의 같으면 지금 흐름을 그대로 쓴다.
function solve_part_flow!(solver::PartSolver, mass_flow::Float64)
    simulation = solver.simulation
    if abs(mass_flow - solver.mass_flow_kg_s) > 0.1 * solver.tolerance * mass_flow
        NuriFlow3D.set_port!(simulation, solver.inlet; flow_rate=mass_flow / simulation.density)
        limits = solver.settings.limits
        status = NuriFlow3D.run_until_steady!(simulation; limits..., end_time=simulation.time + limits.end_time)
        if !status.steady
            throw(ErrorException("the 3D flow is not steady at $(mass_flow) kg/s (residual $(status.residual)); the coupling needs a steady flow"))
        end
        solver.mass_flow_kg_s = mass_flow
    end
    return simulation
end

function solve_part!(solver::PartSolver, mass_flow::Float64, inlet_temperature::Float64)
    simulation = solve_part_flow!(solver, mass_flow)
    # 온도는 들어오는 온도에 대해 1차식이므로, 다른 온도에서 한 번 더 풀면 기울기를 정확히 안다.
    slope = 0.0
    if solver.depends_on_inlet
        warmer = sum(solve_part_heat(solver, inlet_temperature + INLET_TEMPERATURE_STEP_K)[1].wall_heat_W)
    end
    solver.solution, solver.conjugate = solve_part_heat(solver, inlet_temperature)
    heat = sum(solver.solution.wall_heat_W)
    if solver.depends_on_inlet
        slope = (warmer - heat) / INLET_TEMPERATURE_STEP_K
    end
    drop = NuriFlow3D.port_pressure(simulation, solver.inlet) - NuriFlow3D.port_pressure(simulation, 3 - solver.inlet)
    return PartState(drop, heat, slope)
end

function solve_part_heat(solver::PartSolver, inlet_temperature::Float64)
    temperatures = copy(solver.settings.temperatures)
    temperatures[solver.inlet] = inlet_temperature
    if solver.solid === nothing
        return NuriFlow3D.solve_fluid_heat(solver.simulation, merge(solver.settings, (temperatures=temperatures,))), nothing
    end
    conjugate = solve_solid_part(solver.solid, solver.simulation, solver.settings, temperatures)
    return conjugate.fluid, conjugate
end

const LARGEST_VISCOSITY_CHANGE = 0.05

# 답이 모델의 한계를 넘으면 판단 기록에 적는다: 난류, 물성의 변화, 끓음.
function warn_part_limits!(log::NuriCore.DecisionLog, flow::NuriFlow3D.FlowCaseResult, circuit::CircuitState, largest_flow::Float64, hottest::Float64, fluid,
                           reference::Float64, density::Float64)
    simulation = flow.simulation
    inlet = findfirst(NuriFlow3D.is_inflow, simulation.region.ports)
    port = simulation.region.ports[inlet]
    velocity = largest_flow / (density * port.area_m2)
    if !NuriFlow3D.solves_turbulence(simulation)
        NuriFlow3D.warn_turbulence!(log, velocity, NuriFlow3D.hydraulic_diameter(port), simulation.nu)
    elseif part_reynolds(simulation, inlet, velocity) <= NuriFlow3D.PIPE_TRANSITION_REYNOLDS
        push!(log, NuriCore.SettingDecision("flow.reynolds_number", round(part_reynolds(simulation, inlet, velocity); sigdigits=3), :auto,
            "주의: 관에서 난류가 생기는 $(round(Int, NuriFlow3D.PIPE_TRANSITION_REYNOLDS))보다 작은데 난류 모형으로 풀었다. 압력 강하와 열전달이 실제보다 크다"))
    end
    viscosity(temperature) = NuriNetwork.tl_dynamic_viscosity(fluid, temperature, circuit.inlet_pressure_Pa).value
    mean_temperature = (circuit.inlet_temperature_K + circuit.outlet_temperature_K) / 2
    change = viscosity(mean_temperature) / viscosity(reference) - 1
    if abs(change) > LARGEST_VISCOSITY_CHANGE
        push!(log, NuriCore.SettingDecision("result.viscosity_change", round(change; sigdigits=2), :auto,
            "주의: 부품 안 액체의 평균 온도 $(round(mean_temperature; digits=1)) K에서 점성이 기준 온도의 값과 다르다. " *
            "coupling.reference_temperature를 $(round(mean_temperature; digits=1))로 바꾸면 압력 강하가 더 정확하다"))
    end
    if fluid === NuriNetwork.DEFAULT_THERMAL_LIQUID && circuit.outlet_pressure_Pa < 2e7
        boiling = NuriNetwork.if97_saturation_temperature(circuit.outlet_pressure_Pa)
        if hottest > boiling
            push!(log, NuriCore.SettingDecision("result.boiling", round(hottest; digits=1), :auto,
                "주의: 벽 온도가 물의 끓는 온도 $(round(boiling; digits=1)) K보다 높다. 끓음은 계산하지 않으므로 실제와 다르다"))
        end
    end
    return log
end

# 유량이 이보다 빠르게 변하면 (점성 시간마다의 비율) 3D의 흐름이 정상 흐름과 다르다.
const LARGEST_FLOW_CHANGE_RATE = 0.1

function warn_fast_flow!(log::NuriCore.DecisionLog, steps, simulation, inlet::Integer)
    rate = flow_change_rate(steps, NuriFlow3D.hydraulic_diameter(simulation.region.ports[inlet]), simulation.nu)
    if rate > LARGEST_FLOW_CHANGE_RATE
        push!(log, NuriCore.SettingDecision("result.flow_change_rate", round(rate; sigdigits=2), :auto,
            "주의: 유량이 유체의 점성 시간보다 빠르게 변하는 때가 있다. 3D의 흐름은 그 순간의 정상 흐름으로 보므로, 그때의 압력 강하와 유량은 실제와 다르다"))
    end
    return log
end

function part_report(flow::NuriFlow3D.FlowCaseResult, circuit::CircuitState, heat_W::Float64, density::Float64)
    port = flow.simulation.region.ports[findfirst(NuriFlow3D.is_inflow, flow.simulation.region.ports)]
    reynolds = circuit.mass_flow_kg_s / (density * port.area_m2) * NuriFlow3D.hydraulic_diameter(port) / flow.simulation.nu
    return Pair{String, Float64}["mass_flow_kg_s" => circuit.mass_flow_kg_s, "inlet_temperature_K" => circuit.inlet_temperature_K,
        "outlet_temperature_K" => circuit.outlet_temperature_K, "pressure_drop_Pa" => circuit.inlet_pressure_Pa - circuit.outlet_pressure_Pa,
        "heat_to_fluid_W" => heat_W, "wall_temperature_max_K" => maximum(values -> values[3], flow.heat.wall_temperatures_K), "reynolds_number" => reynolds]
end

# 시간에 따라 푼 동안의 최댓값과 최솟값, 저장된 열의 오차
function transient_report(steps::Vector{TransientPartStep}, specific_heat::Float64)
    hottest = argmax(step -> step.wall_temperature_max_K, steps)
    flows = [step.mass_flow_kg_s for step in steps]
    return Pair{String, Float64}["time_s" => last(steps).time_s, "highest_wall_temperature_K" => hottest.wall_temperature_max_K,
        "highest_wall_temperature_time_s" => hottest.time_s, "mass_flow_min_kg_s" => minimum(flows), "mass_flow_max_kg_s" => maximum(flows),
        "stored_heat_error" => stored_heat_error(steps, specific_heat)]
end

"""
    write_part_history(path, steps, probe_names) -> path

시각마다의 값을 CSV로 쓴다. 첫 열은 `time_s`, 마지막 열들은 고체 측정점의 온도다.
"""
function write_part_history(path::AbstractString, steps::Vector{TransientPartStep}, probe_names::AbstractVector)
    names = collect(String.(fieldnames(TransientPartStep)[1:(end - 1)]))
    open(path, "w") do io
        println(io, join([names; ["$(name)_temperature_K" for name in probe_names]], ","))
        for step in steps
            values = [getfield(step, field) for field in fieldnames(TransientPartStep)[1:(end - 1)]]
            println(io, join([@sprintf("%.9g", value) for value in [values; step.probe_temperatures_K]], ","))
        end
    end
    return path
end

"""
    circuit_part_summary(result) -> String

부품의 보고값, 번갈아 풀기의 기록, 회로와 3D의 요약, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function circuit_part_summary(result::CircuitPartCaseResult)
    lines = ["Part in the circuit"]
    append!(lines, [@sprintf("%s = %.6g", name, value) for (name, value) in result.report])
    if !isempty(result.steps)
        push!(lines, "Time: $(length(result.steps) - 1) steps to $(round(last(result.steps).time_s; sigdigits=6)) s from the steady state at t = 0",
              "  (in a run over time, the heat balances below are not zero: they are the heat stored or released at the end time)")
        append!(lines, [@sprintf("  t = %.4g s: %.6g kg/s, in %.3f K, out %.3f K, hottest wall %.3f K", step.time_s, step.mass_flow_kg_s, step.inlet_temperature_K,
                                 step.outlet_temperature_K, step.wall_temperature_max_K) for step in result.steps[shown_steps(length(result.steps))]])
    end
    push!(lines, "Coupling: $(length(result.history)) solves of the 3D part")
    for (number, step) in enumerate(result.history)
        push!(lines, @sprintf("  %d: %.6g kg/s, %.3f K -> %.6g Pa, %.6g W; mismatch flow %.1e, temperature %.1e", number, step.mass_flow_kg_s,
                              step.inlet_temperature_K, step.part.pressure_drop_Pa, step.part.heat_W, step.flow_mismatch, step.temperature_mismatch))
    end
    push!(lines, "Circuit", NuriSystem.system_summary(result.circuit), "3D flow", NuriFlow3D.flow3d_summary(result.flow))
    if result.heat !== nothing
        push!(lines, "Solid")
        append!(lines, [@sprintf("%s = %.6g", name, value) for (name, value) in result.solid_report])
    end
    push!(lines, "Decisions:", NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end

# 요약에 보일 시각: 처음부터 끝까지 고르게 11개 이하
shown_steps(count::Integer) = unique(round.(Int, range(1, count; length=min(count, 11))))

run_circuit_part(case::NuriCore.Case) = run_circuit_part_case(case.params)
