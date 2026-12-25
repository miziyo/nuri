# 시간에 따라 변하는 유체와 고체의 온도를 한 번에 푼다.
#   유체 칸: ρ c V dT/dt = 들어오는 열 − 나가는 열,   고체: M dT/dt + K T = F(t) − W q A
# 벽 조각의 온도는 고체의 온도 Wᵀ T_고체이고, 유체가 벽에서 받는 열 q A를 고체가 잃는다. 두 온도를 함께 모르는 값으로 두므로 번갈아 풀지 않는다.
# 시간 적분은 고체 열전도와 같다: 첫 단계는 후방 오일러, 그 뒤는 BDF2 (2차).

# 고체 쪽: 열을 주고받는 준비, 고체와 닿는 유체 벽 조각과 그 조건의 번호, 열이 시간에 따라 변하는지
struct SolidSide{E <: NuriHeat3D.SurfaceExchange}
    exchange::E
    patches::Vector{NuriFlow3D.HeatWallPatch}
    boundary::Int
    changes_with_time::Bool
end

# 두 온도에 함께 쓰는 근사 역행렬: 유체는 ILU, 고체는 불완전 촐레스키
struct CoupledFactors
    fluid::NuriFlow3D.IncompleteLU
    solid::Union{Nothing, NuriHeat3D.IncompleteCholesky}
end

function NuriFlow3D.solve_factors!(x, factors::CoupledFactors)
    count = length(factors.fluid.diagonal)
    NuriFlow3D.solve_factors!(view(x, 1:count), factors.fluid)
    if factors.solid !== nothing
        right_side = x[(count + 1):end]
        x[(count + 1):end] = NuriHeat3D.apply_preconditioner!(similar(right_side), factors.solid, right_side)
    end
    return x
end

"""
    TransientHeat(simulation, boundaries, inlet; conductivity, specific_heat, factors_of_time=Dict(), solid=nothing)

시간에 따라 변하는 유체와 고체의 온도를 푸는 준비.

- `simulation`: 풀어 둔 정상 흐름. 포트는 유입 하나 (`inlet`번)와 유출 하나다.
- `boundaries`: 유체 벽의 열 조건 (`NuriFlow3D.HeatBoundary`). `factors_of_time`은 열유속 조건의 번호 → 열유속에 곱하는 시간의 함수다.
- `solid` (선택): `(faces, problem, space, changes_with_time)`. 고체와 닿는 유체 벽 면의 번호, `NuriHeat3D.HeatProblem3D`, `Q1Space`, 고체의 열이
  시간에 따라 변하는지. 문제에는 `density_heat_capacity_J_m3K`가 있어야 한다.

처음에 `start_steady!`를 부르고, 시간 단계마다 `advance_heat!`와 `accept_inlet!`을 부른다. `temperature_K`는 유체 칸과 고체 절점의 온도다.
"""
mutable struct TransientHeat{S <: NuriFlow3D.AbstractInternalFlow}
    simulation::S
    mesh::NuriFlow3D.HeatMesh
    boundaries::Vector{NuriFlow3D.HeatBoundary}
    factors_of_time::Dict{Int, Any}
    conductivity::Float64
    heat_capacity::Float64
    capacities_J_K::Vector{Float64}
    inlet::Int
    solid::Union{Nothing, SolidSide}
    time_s::Float64
    temperature_K::Vector{Float64}
    previous_K::Vector{Float64}
    steps::Int
    response::Vector{Float64}
    factors::Union{Nothing, CoupledFactors}
    solid_matrix::SparseMatrixCSC{Float64, Int}     # K + (시간 계수) M
    prepared_flow_m3_s::Float64
    prepared_rate_1_s::Float64
    iterations::Int
end

function TransientHeat(simulation::NuriFlow3D.AbstractInternalFlow, boundaries::AbstractVector{NuriFlow3D.HeatBoundary}, inlet::Integer;
                       conductivity::Real, specific_heat::Real, factors_of_time=Dict{Int, Any}(), solid=nothing)
    if conductivity <= 0 || specific_heat <= 0
        throw(ArgumentError("conductivity and specific heat must be positive, got $(conductivity) and $(specific_heat)"))
    end
    walls = collect(NuriFlow3D.HeatBoundary, boundaries)
    if any(index -> !isa(walls[index].condition, NuriFlow3D.WallHeatFlux), keys(factors_of_time))
        throw(ArgumentError("only a wall with a heat flux can change with time"))
    end
    if solid !== nothing
        push!(walls, NuriFlow3D.HeatBoundary("interface", collect(Int, solid.faces), NuriFlow3D.FixedWallTemperature(0.0)))
    end
    NuriFlow3D.check_heat_boundaries(simulation.region, walls)
    mesh = NuriFlow3D.HeatMesh(simulation, walls, conductivity / (simulation.density * specific_heat))
    side = nothing
    if solid !== nothing
        if solid.problem.density_heat_capacity_J_m3K <= 0
            throw(ArgumentError("the solid needs density and specific_heat when the temperature changes with time"))
        end
        patches = [patch for patch in mesh.patches if patch.boundary == length(walls)]
        check_free_surface(solid.problem, solid.space, [patch.center for patch in patches])
        coefficient = 2 * conductivity / NuriFlow3D.smallest_cell_size(simulation)
        exchange = NuriHeat3D.SurfaceExchange(solid.problem, solid.space, spread_points.(patches), [patch.area_m2 for patch in patches], coefficient)
        side = SolidSide(exchange, patches, length(walls), solid.changes_with_time)
    end
    capacity = simulation.density * specific_heat
    return TransientHeat(simulation, mesh, walls, Dict{Int, Any}(factors_of_time), Float64(conductivity), Float64(capacity),
                         capacity .* NuriFlow3D.heat_cell_volumes(simulation), Int(inlet), side, 0.0, Float64[], Float64[], 0, Float64[], nothing,
                         spzeros(0, 0), NaN, NaN, 0)
end

fluid_count(heat::TransientHeat) = length(heat.mesh.centers)
solid_count(heat::TransientHeat) = heat.solid === nothing ? 0 : length(heat.solid.exchange.load)

# 한 시각의 식에 들어가는 값: 들어오는 온도, 열유속의 시간 계수, 시간 적분의 계수와 과거 값. `scale` = 0이면 상수항을 모두 뺀 1차식이다.
struct HeatStep
    inlet_temperature_K::Float64
    time_s::Float64
    rate_1_s::Float64
    history_K_s::Vector{Float64}
    solid_load_W::Vector{Float64}
    scale::Float64
end

scaled_condition(condition::NuriFlow3D.FixedWallTemperature, scale::Float64, factor) = NuriFlow3D.FixedWallTemperature(scale * condition.temperature_K)
scaled_condition(condition::NuriFlow3D.WallHeatFlux, scale::Float64, factor) = NuriFlow3D.WallHeatFlux(scale * factor * condition.flux_W_m2)
scaled_condition(condition::NuriFlow3D.WallConvection, scale::Float64, factor) =
    NuriFlow3D.WallConvection(condition.h_W_m2K, scale * condition.ambient_K)

function step_problem(heat::TransientHeat, step::HeatStep, solid_temperature)
    boundaries = map(enumerate(heat.boundaries)) do (index, boundary)
        if heat.solid !== nothing && index == heat.solid.boundary
            condition = NuriFlow3D.WallTemperatureField(heat.solid.exchange.weights' * solid_temperature)
        else
            factor = haskey(heat.factors_of_time, index) ? heat.factors_of_time[index](step.time_s) : 1.0
            condition = scaled_condition(boundary.condition, step.scale, factor)
        end
        NuriFlow3D.HeatBoundary(boundary.name, boundary.faces, condition, boundary.within)
    end
    # 거꾸로 들어오는 유체는 없으므로 유출 포트의 값은 쓰이지 않는다.
    return NuriFlow3D.HeatProblem(heat.mesh, boundaries, heat.conductivity, heat.heat_capacity, fill(step.scale * step.inlet_temperature_K, 2))
end

interface_heat(heat::TransientHeat, problem::NuriFlow3D.HeatProblem, temperature) =
    [NuriFlow3D.patch_heat(patch, problem.boundaries[patch.boundary].condition, problem.conductivity, temperature)[1] * patch.area_m2
     for patch in heat.solid.patches]

# 유체 칸과 고체 절점마다 저장하는 열 + 나가는 열 − 들어오는 열 (W)
function heat_mismatch!(result, heat::TransientHeat, step::HeatStep, values)
    cells = 1:fluid_count(heat)
    nodes = (length(cells) + 1):length(values)
    temperature, solid_temperature = values[cells], values[nodes]
    problem = step_problem(heat, step, solid_temperature)
    storage = NuriFlow3D.HeatStorage(heat.capacities_J_K, step.rate_1_s, step.scale .* view(step.history_K_s, cells))
    gradients = fill((0.0, 0.0, 0.0), length(cells))
    result[cells] = NuriFlow3D.heat_residual!(zeros(length(cells)), problem, temperature, gradients, storage)
    if heat.solid !== nothing
        exchange = heat.solid.exchange
        operator = exchange.operator
        entering = exchange.weights * interface_heat(heat, problem, temperature)
        mul!(entering, heat.solid_matrix, solid_temperature, 1.0, 1.0)
        if step.scale != 0
            entering .-= step.scale .* (step.solid_load_W .+ operator.mass * step.history_K_s[nodes])
        end
        result[nodes] = entering
    end
    return result
end

const LARGEST_FLOW_CHANGE_IN_FACTORS = 0.2
# 정상 풀이와 시간 단계의 상대 오차. 시간 단계는 앞의 두 시각에서 이은 짐작에서 시작하므로 느슨해도 된다.
const STEADY_HEAT_TOLERANCE = 1e-9
const STEP_HEAT_TOLERANCE = 1e-6
# 열 균형의 절대 오차: 지나는 유체의 온도를 이만큼 (K) 바꾸는 열
const SMALLEST_HEAT_ERROR_K = 1e-9

# 흐름이나 시간 간격이 많이 바뀌었을 때만 근사 역행렬을 새로 만든다.
function prepare_factors!(heat::TransientHeat, step::HeatStep, flow_rate::Float64)
    if heat.factors !== nothing && step.rate_1_s == heat.prepared_rate_1_s && abs(flow_rate / heat.prepared_flow_m3_s - 1) < LARGEST_FLOW_CHANGE_IN_FACTORS
        return false
    end
    problem = step_problem(heat, step, zeros(solid_count(heat)))
    storage = NuriFlow3D.HeatStorage(heat.capacities_J_K, step.rate_1_s, Float64[])
    fluid = NuriFlow3D.IncompleteLU(NuriFlow3D.simple_heat_matrix(problem, storage))
    solid = nothing
    if heat.solid !== nothing
        exchange = heat.solid.exchange
        heat.solid_matrix = exchange.operator.stiffness + step.rate_1_s * exchange.operator.mass
        solid = NuriHeat3D.incomplete_cholesky(NuriHeat3D.symmetrize(exchange.matrix + step.rate_1_s * exchange.operator.mass))
    end
    heat.factors = CoupledFactors(fluid, solid)
    heat.prepared_flow_m3_s, heat.prepared_rate_1_s = flow_rate, step.rate_1_s
    return true
end

# 한 시각의 식을 푼다. `guess`에서 벗어난 만큼만 푼다.
function solve_step!(heat::TransientHeat, step::HeatStep, guess::Vector{Float64}, flow_rate::Float64)
    linear = HeatStep(0.0, step.time_s, step.rate_1_s, step.history_K_s, step.solid_load_W, 0.0)
    apply!(result, change) = heat_mismatch!(result, heat, linear, change)
    mismatch = heat_mismatch!(similar(guess), heat, step, guess)
    change, iterations, reached = NuriFlow3D.gmres(apply!, -mismatch, heat.factors; tolerance=step.rate_1_s == 0 ? STEADY_HEAT_TOLERANCE : STEP_HEAT_TOLERANCE,
                                                   absolute_tolerance=SMALLEST_HEAT_ERROR_K * heat.heat_capacity * flow_rate)
    if !reached
        throw(ErrorException("the temperature did not converge in $(iterations) iterations at t = $(step.time_s) s; use a smaller cell size"))
    end
    heat.iterations += iterations
    return filled_temperature(heat, guess .+ change)
end

# 벽에 잘린 작은 칸의 온도를 합친 칸에서 잇는다.
function filled_temperature(heat::TransientHeat, values::Vector{Float64})
    temperature = values[1:fluid_count(heat)]
    NuriFlow3D.fill_gradients!(fill((0.0, 0.0, 0.0), length(temperature)), heat.mesh, temperature)
    return [temperature; values[(length(temperature) + 1):end]]
end

function solid_load(heat::TransientHeat, time_s::Float64)
    if heat.solid === nothing
        return Float64[]
    end
    exchange = heat.solid.exchange
    return heat.solid.changes_with_time ? NuriHeat3D.assemble_load(exchange.operator, time_s) : exchange.load
end

"""
    start_steady!(heat::TransientHeat, pattern, flow_rate_m3_s, inlet_temperature_K) -> heat

시각 0의 입력으로 정상 온도를 풀어 처음 온도로 쓴다.
"""
function start_steady!(heat::TransientHeat, pattern::NuriFlow3D.FlowPattern, flow_rate_m3_s::Real, inlet_temperature_K::Real)
    heat.mesh = NuriFlow3D.with_flow(heat.mesh, pattern, flow_rate_m3_s)
    count = fluid_count(heat) + solid_count(heat)
    step = HeatStep(inlet_temperature_K, 0.0, 0.0, zeros(count), solid_load(heat, 0.0), 1.0)
    prepare_factors!(heat, step, Float64(flow_rate_m3_s))
    return set_temperature!(heat, solve_step!(heat, step, fill(Float64(inlet_temperature_K), count), Float64(flow_rate_m3_s)))
end

"""
    start_uniform!(heat::TransientHeat, temperature_K) -> heat

시각 0의 온도를 고른 값으로 정한다.
"""
start_uniform!(heat::TransientHeat, temperature_K::Real) = set_temperature!(heat, fill(Float64(temperature_K), fluid_count(heat) + solid_count(heat)))

function set_temperature!(heat::TransientHeat, values::Vector{Float64})
    heat.temperature_K, heat.previous_K = values, copy(values)
    heat.time_s, heat.steps = 0.0, 0
    return heat
end

"""
    advance_heat!(heat::TransientHeat, dt, pattern, flow_rate_m3_s, inlet_temperature_K) -> (outlet_temperature_K, outlet_slope)

시간을 `dt` (s)만큼 전진한다. `pattern` (`NuriFlow3D.FlowPattern`), 유량, 들어오는 온도는 새 시각의 값이다. `dt`는 단계마다 같아야 한다.
나가는 유체의 온도 (유량 평균)와, 들어오는 온도가 1 K 바뀔 때 나가는 온도의 변화를 돌려준다. 들어오는 온도가 짐작이었으면 `accept_inlet!`로 고친다.
"""
function advance_heat!(heat::TransientHeat, dt::Real, pattern::NuriFlow3D.FlowPattern, flow_rate_m3_s::Real, inlet_temperature_K::Real)
    flow_rate = Float64(flow_rate_m3_s)
    if flow_rate <= 0 || dt <= 0
        throw(ArgumentError("the flow rate and the time step must be positive, got $(flow_rate) m^3/s and $(dt) s"))
    end
    first_step = heat.steps == 0
    rate = first_step ? 1 / dt : 1.5 / dt
    now, before = heat.temperature_K, heat.previous_K
    history = first_step ? now ./ dt : (4 .* now .- before) ./ (2 * dt)
    time_s = heat.time_s + dt
    heat.mesh = NuriFlow3D.with_flow(heat.mesh, pattern, flow_rate)
    step = HeatStep(inlet_temperature_K, time_s, rate, history, solid_load(heat, time_s), 1.0)
    prepare_factors!(heat, step, flow_rate)
    next = solve_step!(heat, step, 2 .* now .- before, flow_rate)
    heat.response = solve_response!(heat, step, flow_rate)
    heat.previous_K, heat.temperature_K = now, next
    heat.time_s, heat.steps = time_s, heat.steps + 1
    return outlet_temperature(heat, next), outlet_temperature(heat, heat.response)
end

# 들어오는 온도만 1이고 다른 입력이 모두 0인 해. 벽의 조건도 0으로 둔다.
# 앞 단계의 해에서 시작하므로, 흐름과 시간 간격이 그대로이면 되풀이하지 않는다.
function solve_response!(heat::TransientHeat, step::HeatStep, flow_rate::Float64)
    linear = HeatStep(0.0, step.time_s, step.rate_1_s, step.history_K_s, step.solid_load_W, 0.0)
    apply!(result, change) = heat_mismatch!(result, heat, linear, change)
    inflow = zeros(length(step.history_K_s))
    for face in heat.mesh.port_faces
        if face.inflow_m3_s > 0
            inflow[heat.mesh.owners[face.cell]] += heat.heat_capacity * face.inflow_m3_s
        end
    end
    guess = length(heat.response) == length(inflow) ? heat.response : zeros(length(inflow))
    mismatch = inflow - heat_mismatch!(similar(inflow), heat, linear, guess)
    change, iterations, reached = NuriFlow3D.gmres(apply!, mismatch, heat.factors; tolerance=0.0, absolute_tolerance=STEP_HEAT_TOLERANCE * norm(inflow))
    if !reached
        throw(ErrorException("the response to the inlet temperature did not converge in $(iterations) iterations"))
    end
    return iterations == 0 ? guess : filled_temperature(heat, guess .+ change)
end

"""
    accept_inlet!(heat::TransientHeat, change_K) -> heat

`advance_heat!`에 준 들어오는 온도가 실제보다 `change_K`만큼 낮았을 때 새 온도를 고친다. 온도는 들어오는 온도에 대해 1차식이다.
"""
function accept_inlet!(heat::TransientHeat, change_K::Real)
    heat.temperature_K .+= change_K .* heat.response
    return heat
end

# 나가는 유체의 온도 (유량 평균)
function outlet_temperature(heat::TransientHeat, values::Vector{Float64})
    mesh = heat.mesh
    temperature = values[1:fluid_count(heat)]
    gradients = NuriFlow3D.fill_gradients!(fill((0.0, 0.0, 0.0), length(temperature)), mesh, temperature)
    carried, passed = 0.0, 0.0
    for face in mesh.port_faces
        if face.port != heat.inlet
            place = NuriFlow3D.sub3(face.position, mesh.centers[face.cell])
            carried += face.inflow_m3_s * (temperature[face.cell] + NuriFlow3D.dot3(gradients[face.cell], place))
            passed += face.inflow_m3_s
        end
    end
    return carried / passed
end

"""
    heat_state(heat::TransientHeat) -> NamedTuple

지금 온도의 값: 유체가 벽에서 받는 열 `heat_to_fluid_W`, 고체로 들어오는 열 `heat_to_solid_W` (유체로 나가는 열은 빼지 않음),
부품 바깥에서 들어오는 열 `heat_entering_W` (고체로 들어오는 열 + 고체에 닿지 않는 벽에서 유체로 들어오는 열), 유체와 고체에 저장된 열 `stored_J` (0 K 기준), 벽의 가장 높은 온도 `wall_temperature_max_K`.
"""
function heat_state(heat::TransientHeat)
    count = fluid_count(heat)
    temperature, solid_temperature = heat.temperature_K[1:count], heat.temperature_K[(count + 1):end]
    problem = step_problem(heat, HeatStep(0.0, heat.time_s, 0.0, Float64[], Float64[], 1.0), solid_temperature)
    to_fluid, from_outside, hottest = 0.0, 0.0, -Inf
    for patch in heat.mesh.patches
        flux, wall = NuriFlow3D.patch_heat(patch, problem.boundaries[patch.boundary].condition, heat.conductivity, temperature)
        to_fluid += flux * patch.area_m2
        if heat.solid === nothing || patch.boundary != heat.solid.boundary
            from_outside += flux * patch.area_m2
        end
        hottest = max(hottest, wall)
    end
    stored = dot(heat.capacities_J_K, temperature)
    to_solid = 0.0
    if heat.solid !== nothing
        operator = heat.solid.exchange.operator
        # 모양 함수의 합이 1이므로 절점의 열을 더하면 고체로 들어오는 열이다.
        to_solid = sum(solid_load(heat, heat.time_s)) - sum(operator.stiffness * solid_temperature)
        stored += sum(operator.mass * solid_temperature)
    end
    return (heat_to_fluid_W=to_fluid, heat_to_solid_W=to_solid, heat_entering_W=to_solid + from_outside, stored_J=stored, wall_temperature_max_K=hottest)
end

"""
    heat_solutions(heat::TransientHeat, inlet_temperature_K) -> (fluid, conjugate)

지금 온도를 정상 풀이와 같은 결과로 바꾼다: `NuriFlow3D.HeatSolution`과 `ConjugateHeatSolution` (고체가 없으면 `nothing`).
온도가 변하는 중이면 `balance_W`와 `solid_balance_W`는 저장되는 열만큼 0에서 벗어난다.
"""
function heat_solutions(heat::TransientHeat, inlet_temperature_K::Real)
    count = fluid_count(heat)
    temperature, solid_temperature = heat.temperature_K[1:count], heat.temperature_K[(count + 1):end]
    problem = step_problem(heat, HeatStep(inlet_temperature_K, heat.time_s, 0.0, Float64[], Float64[], 1.0), solid_temperature)
    fluid = NuriFlow3D.heat_solution(heat.simulation, problem, temperature, heat.iterations)
    if heat.solid === nothing
        return fluid, nothing
    end
    operator = heat.solid.exchange.operator
    solid = NuriHeat3D.HeatSolution(operator, solid_temperature, NuriHeat3D.expand_solution(operator.space, solid_temperature),
                                    NuriHeat3D.LinearSolveStats(0, 0.0, 0.0))
    conditions, source = NuriHeat3D.boundary_heat(solid, heat.time_s)
    passed = fluid.wall_heat_W[heat.solid.boundary]
    return fluid, ConjugateHeatSolution(fluid, solid, passed, conditions, source, sum(conditions; init=0.0) + source - passed, 0.0, heat.iterations)
end
