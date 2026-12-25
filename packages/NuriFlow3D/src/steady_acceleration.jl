# 정상 흐름에 더 빨리 닿기 (Anderson 가속). 시간 전진을 "상태 x를 넣으면 g(x)가 나오는 함수"로 보고, 앞의 상태들을 섞어
# g(x) − x가 가장 작은 상태에서 다시 시작한다. 정상 해는 g(x) = x이므로 섞어도 답은 바뀌지 않는다.
# 상태는 속도, 압력, 포트 바깥 압력이고, 부력이 있으면 온도도 넣는다. 발산이 0인 속도들을 합이 1인 무게로 섞으므로 섞은 속도의 발산도 0이다.

const LARGEST_MIXING_DEPTH = 20
const SMALLEST_MIXING_DEPTH = 3
const MIXING_MEMORY_BYTES = 1e9
# 변화율이 지금까지의 가장 작은 값보다 이만큼 커지면 모은 상태를 버린다.
const MIXING_RESTART_RATIO = 2.0
# 부력이 있는 난류에서 이만큼 섞는 동안 변화율의 최솟값이 10 % 넘게 줄지 않으면, 같은 횟수만큼 섞지 않고 나아간 뒤에 처음부터 다시 섞는다.
const STALLED_MIXES = 40

"""
    SteadyMixer(simulation)

섞을 상태의 모음. `state_changes`와 `defect_changes`는 이웃한 두 번의 g와 g − x (속도와 온도)의 차이다. 메모리를 줄이려고
Float32로 둔다. 모으는 개수 `depth`는 많아야 20이고, 격자가 크면 약 1 GB 안에 들게 줄인다.
"""
mutable struct SteadyMixer
    depth::Int
    speed::Float64
    start::Vector{Float64}
    last_state::Vector{Float64}
    last_defect::Vector{Float64}
    state_changes::Vector{Vector{Float32}}
    defect_changes::Vector{Vector{Float32}}
    products::Matrix{Float64}
    smallest_residual::Float64
    lowest_residual::Float64
    stalled_mixes::Int
end

function SteadyMixer(simulation::AbstractInternalFlow)
    bytes = 4 * (2 * length(simulation.u) + length(simulation.pressure))
    depth = clamp(floor(Int, MIXING_MEMORY_BYTES / bytes), SMALLEST_MIXING_DEPTH, LARGEST_MIXING_DEPTH)
    return SteadyMixer(depth, simulation.reference_velocity, Float64[], Float64[], Float64[], [], [], zeros(0, 0), Inf, Inf, 0)
end

# 속도 / U, 압력 / U², 포트 바깥 압력 / U², 온도 / 온도 차이를 이어 붙인 벡터
flow_state(simulation::AbstractInternalFlow, speed::Real) =
    vcat(vec(simulation.u) ./ speed, vec(simulation.pressure) ./ speed^2, [opening.boundary_pressure / speed^2 for opening in simulation.openings], heat_state(simulation), patch_state(simulation, speed))

# 벽 옆을 나눈 격자에서 가는 단계가 푸는 속도와 압력
patch_state(simulation::AbstractInternalFlow, speed::Real) = Float64[]
function patch_state(simulation::InternalFlowSimulation, speed::Real)
    if simulation.refined === nothing
        return Float64[]
    end
    levels = flow_levels(simulation)[2:end]
    parts = [[level.u[cell, d] / speed for cell in level.cuts.faces[d]] for level in levels for d in 1:3]
    append!(parts, [level.pressure[level.refined.is_own] ./ speed^2 for level in levels])
    return reduce(vcat, parts)
end

patch_state_count(simulation::AbstractInternalFlow) = 0
patch_state_count(simulation::InternalFlowSimulation) =
    patch_pressure_count(simulation) + sum(level -> sum(length, level.cuts.faces), flow_levels(simulation)[2:end]; init=0)

set_patch_state!(simulation::AbstractInternalFlow, state, speed::Real) = simulation
function set_patch_state!(simulation::InternalFlowSimulation, state, speed::Real)
    if simulation.refined === nothing
        return simulation
    end
    levels = flow_levels(simulation)
    position = 0
    for level in levels[2:end], d in 1:3, cell in level.cuts.faces[d]
        position += 1
        level.u[cell, d] = speed * state[position]
    end
    for level in levels[2:end]
        count = sum(level.refined.is_own)
        level.pressure[level.refined.is_own] .= speed^2 .* view(state, (position + 1):(position + count))
        position += count
    end
    exchange_levels!(levels, [level.u for level in levels], :mean_velocity, :halo_velocity)
    exchange_levels!(levels, [level.pressure for level in levels], :mean_cells, :halo_pressure)
    return simulation
end

heat_state(simulation::AbstractInternalFlow) = Float64[]
heat_state(simulation::InternalFlowSimulation) = simulation.heat === nothing ? Float64[] : heat_state(simulation.heat)

set_heat_state!(simulation::AbstractInternalFlow, state) = simulation
function set_heat_state!(simulation::InternalFlowSimulation, state)
    if simulation.heat !== nothing
        set_heat_state!(simulation, simulation.heat, view(state, eachindex(simulation.heat.temperature)))
    end
    return simulation
end

# 상태에서 얼마나 변했는지 재는 값: 속도와 온도
defect_places(simulation::AbstractInternalFlow, state) =
    [1:length(simulation.u); (length(simulation.u) + length(simulation.pressure) + length(simulation.openings) + 1):(length(state) - patch_pressure_count(simulation))]

patch_pressure_count(simulation::AbstractInternalFlow) = 0
patch_pressure_count(simulation::InternalFlowSimulation) = is_refined(simulation) ? sum(level -> sum(level.refined.is_own), flow_levels(simulation)[2:end]; init=0) : 0

function set_flow_state!(simulation::AbstractInternalFlow, state, speed::Real)
    velocities, pressures = length(simulation.u), length(simulation.pressure)
    vec(simulation.u) .= speed .* view(state, 1:velocities)
    vec(simulation.pressure) .= speed^2 .* view(state, (velocities + 1):(velocities + pressures))
    for (number, opening) in enumerate(simulation.openings)
        opening.boundary_pressure = speed^2 * state[velocities + pressures + number]
    end
    rest = view(state, (velocities + pressures + length(simulation.openings) + 1):length(state))
    set_heat_state!(simulation, rest)
    set_patch_state!(simulation, view(rest, (length(rest) - patch_state_count(simulation) + 1):length(rest)), speed)
    return simulation
end

function forget!(mixer::SteadyMixer)
    empty!(mixer.state_changes)
    empty!(mixer.defect_changes)
    empty!(mixer.last_state)
    mixer.products = zeros(0, 0)
    mixer.smallest_residual = Inf
    return mixer
end

"""
    keeps_mixing!(mixer, simulation, residual) -> Bool

이번에 섞을지. 뜨거운 기둥이 계속 흔들리는 흐름에서는 섞어도 변화율이 줄지 않는다. 그때 계속 섞으면 천천히 데워지던 유체의 온도가 붙잡혀,
열의 균형이 맞지 않은 채로 거의 멈춘다. 그래서 줄지 않으면 `STALLED_MIXES`번은 섞지 않고 전진한다. 쉬는 동안 흔들림이 줄고 느린 변화만 남으면
다시 섞을 때 정상 해에 빨리 닿는다.
"""
keeps_mixing!(mixer::SteadyMixer, simulation::AbstractInternalFlow, residual::Real) = true
function keeps_mixing!(mixer::SteadyMixer, simulation::InternalFlowSimulation, residual::Real)
    if simulation.heat === nothing || simulation.turbulence === nothing
        return true
    end
    if residual < 0.9 * mixer.lowest_residual || mixer.stalled_mixes == 2 * STALLED_MIXES
        mixer.lowest_residual = residual
        mixer.stalled_mixes = 0
    else
        mixer.stalled_mixes += 1
    end
    if mixer.stalled_mixes == STALLED_MIXES
        forget!(mixer)
    end
    return mixer.stalled_mixes < STALLED_MIXES
end

"""
    mix_states!(simulation, mixer, residual) -> simulation

`mixer.start`에서 몇 단계 전진한 지금 상태를 모음에 넣고, 섞은 상태로 바꾼다:
x = g − Σ γ_k Δg_k,  γ = argmin |f − Σ γ_k Δf_k|,  f = g − `mixer.start` (속도와 온도).
"""
function mix_states!(simulation::AbstractInternalFlow, mixer::SteadyMixer, residual::Real)
    if residual > MIXING_RESTART_RATIO * mixer.smallest_residual
        forget!(mixer)
    end
    mixer.smallest_residual = min(mixer.smallest_residual, residual)
    state = flow_state(simulation, mixer.speed)
    places = defect_places(simulation, state)
    defect = state[places] .- view(mixer.start, places)
    if !isempty(mixer.last_state)
        add_change!(mixer, Float32.(state .- mixer.last_state), Float32.(defect .- mixer.last_defect))
    end
    mixer.last_state, mixer.last_defect = state, defect
    if isempty(mixer.state_changes)
        return simulation
    end
    mixed = copy(state)
    for (change, share) in zip(mixer.state_changes, mixing_shares(mixer, defect))
        mixed .-= share .* change
    end
    return set_flow_state!(simulation, mixed, mixer.speed)
end

# 새 차이를 넣고, 차이끼리의 내적 표를 한 줄만 새로 센다.
function add_change!(mixer::SteadyMixer, state_change, defect_change)
    kept = eachindex(mixer.state_changes)
    if length(kept) == mixer.depth
        popfirst!(mixer.state_changes)
        popfirst!(mixer.defect_changes)
        kept = 2:mixer.depth
    end
    push!(mixer.state_changes, state_change)
    push!(mixer.defect_changes, defect_change)
    row = [wide_dot(change, defect_change) for change in mixer.defect_changes]
    products = zeros(length(row), length(row))
    products[1:(end - 1), 1:(end - 1)] .= view(mixer.products, kept, kept)
    products[end, :] .= row
    products[:, end] .= row
    mixer.products = products
    return mixer
end

# Float32로 둔 값도 Float64로 더한다.
wide_dot(a, b) = mapreduce((x, y) -> Float64(x) * Float64(y), +, a, b)

# 정규 방정식을 크기 1로 맞춰 푼다. 거의 겹치는 차이는 `pinv`가 버린다.
function mixing_shares(mixer::SteadyMixer, defect)
    sizes = [sqrt(max(value, floatmin())) for value in diag(mixer.products)]
    right = [wide_dot(change, defect) for change in mixer.defect_changes] ./ sizes
    return pinv(Symmetric(mixer.products ./ (sizes .* sizes')); rtol=1e-10) * right ./ sizes
end
