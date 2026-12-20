# 비정상 흐름: 시간에 따라 변하는 힘의 기록, 진동 통계 (최댓값, 최솟값, 진동수).

"""
    box_momentum(simulation, lower_index, upper_index) -> NTuple{3, Float64}

상자 안 운동량 ρ ∫ u dV (kg m/s). 상자는 칸 면 번호 (0 … N)로 준다.
성분 d의 면 속도에 h³을 곱해 더한다. d 방향 상자 면 위의 속도 면은 절반만 상자 안이므로 무게 1/2을 준다.
몸 안 (u ≈ V)도 그대로 더한다. 몸 몫은 `TransientForceRecorder`가 따로 뺀다.
"""
function box_momentum(simulation, lower_index, upper_index)
    grid = simulation.grid
    h = grid.h
    total = zeros(3)
    for d in 1:3
        # 배열 번호: 칸 번호 c (1 … N)는 배열 번호 c + 1, d 방향 면 번호 f (0 … N)는 배열 번호 f + 2.
        ranges = ntuple(3) do a
            if a == d
                (lower_index[a] + 2):(upper_index[a] + 2)
            else
                (lower_index[a] + 2):(upper_index[a] + 1)
            end
        end
        for cell in CartesianIndices(ranges)
            weight = 1.0
            if cell[d] == lower_index[d] + 2 || cell[d] == upper_index[d] + 2
                weight = 0.5
            end
            total[d] += weight * simulation.u[cell, d]
        end
    end
    factor = simulation.density * h^3
    return (factor * total[1], factor * total[2], factor * total[3])
end

"""
    body_volume(simulation, lower_index, upper_index) -> Float64

상자 안 몸의 부피 V_b = Σ (1 − μ₀) h³ (m³, 세 성분 면의 평균).
"""
function body_volume(simulation, lower_index, upper_index)
    grid = simulation.grid
    total = 0.0
    for d in 1:3
        ranges = ntuple(a -> (lower_index[a] + 2):(upper_index[a] + 1), 3)
        for cell in CartesianIndices(ranges)
            total += 1 - simulation.body.fluid_fraction[cell, d]
        end
    end
    return total / 3 * grid.h^3
end

"""
    TransientForceRecorder

시간 간격마다 몸이 받는 힘을 기록한다. 검사 체적 운동량 수지에 시간 변화 항을 넣는다:

    F(t) = −ρ ∮ (u u_n − ν (∇u + ∇uᵀ)·n) dA − ∮ p n dA − dM_box/dt + ρ V_b s̈(t)

M_box = ρ ∫_box u dV는 상자 안 (몸 안 포함) 운동량이고, ρ V_b s̈는 몸 안을 채운 "유체" (u = V)의 운동량 변화를 되돌린다
(정지한 몸은 0). 기록 시각은 tⁿ⁺¹ᐟ²이다:

- 시간 미분: 두 단계 사이의 차분 (Mⁿ⁺¹ − Mⁿ)/dt.
- 운동량 수송과 점성 면 적분: 두 단계 값의 평균.
- 압력 면 적분: 이번 단계의 압력 하나. 투영법의 압력은 한 단계 동안의 가속을 만드는 값이라 이미 tⁿ⁺¹ᐟ²에 있다.
  두 단계 압력을 평균하면 tⁿ에 놓여 dt/2만큼 늦고, 상자 크기의 큰 항 (ρ V_box dU/dt)이 상쇄되지 않아
  힘에 1차 시간 오차가 생긴다 (진동 흐름 속 구: CFL 0.5에서 저항 +58%).

`shape`가 있으면 표면 적분 힘 (`surface_force`)도 tⁿ⁺¹에서 함께 기록한다.

필드: `times`, `forces` (검사 체적, N), `surface_times`, `surface_forces` (N).
"""
mutable struct TransientForceRecorder
    lower_index::Vector{Int}
    upper_index::Vector{Int}
    record_surface::Bool
    times::Vector{Float64}
    forces::Vector{NTuple{3, Float64}}
    surface_times::Vector{Float64}
    surface_forces::Vector{NTuple{3, Float64}}
    previous_time::Float64
    previous_momentum::NTuple{3, Float64}
    previous_transport::NTuple{3, Float64}
end

"""
    TransientForceRecorder(simulation, lower, upper; record_surface=true)

상자 [lower, upper] (m, 칸 면에 맞춘다)로 기록을 시작한다. 지금 상태를 첫 기준값으로 잰다.
"""
function TransientForceRecorder(simulation, lower, upper; record_surface::Bool=true)
    lower_index, upper_index = box_plane_indices(simulation.grid, lower, upper)
    momentum = box_momentum(simulation, lower_index, upper_index)
    transport, _ = control_volume_flux_force(simulation, lower_index, upper_index)
    return TransientForceRecorder(lower_index, upper_index, record_surface,
        Float64[], NTuple{3, Float64}[], Float64[], NTuple{3, Float64}[],
        simulation.time, momentum, transport)
end

"""
    record_force!(recorder, simulation) -> recorder

한 단계를 마친 뒤 부른다. 힘을 tⁿ⁺¹ᐟ²에 기록하고 기준값을 tⁿ⁺¹로 옮긴다.
"""
function record_force!(recorder::TransientForceRecorder, simulation)
    momentum = box_momentum(simulation, recorder.lower_index, recorder.upper_index)
    transport, pressure = control_volume_flux_force(simulation, recorder.lower_index, recorder.upper_index)
    dt = simulation.time - recorder.previous_time
    midpoint = recorder.previous_time + dt / 2
    body_rate = (0.0, 0.0, 0.0)
    if simulation.motion !== nothing
        # 몸 안 "유체" 운동량 ρ V_b ṡ의 시간 변화 ρ V_b s̈ (기준점이 도심일 때)
        volume = body_volume(simulation, recorder.lower_index, recorder.upper_index)
        acceleration = body_acceleration(simulation.motion, midpoint)
        body_rate = ntuple(a -> simulation.density * volume * acceleration[a], 3)
    end
    force = ntuple(3) do a
        transport_mean = (transport[a] + recorder.previous_transport[a]) / 2
        momentum_rate = (momentum[a] - recorder.previous_momentum[a]) / dt
        transport_mean + pressure[a] - momentum_rate + body_rate[a]
    end
    push!(recorder.times, midpoint)
    push!(recorder.forces, force)
    if recorder.record_surface && simulation.shape !== nothing
        shape = simulation.motion === nothing ? simulation.shape : MovingShape(simulation.shape, simulation.motion, simulation.time)
        pressure_part, viscous_part, _ = surface_force(simulation, shape)
        push!(recorder.surface_times, simulation.time)
        push!(recorder.surface_forces, ntuple(a -> pressure_part[a] + viscous_part[a], 3))
    end
    recorder.previous_time = simulation.time
    recorder.previous_momentum = momentum
    recorder.previous_transport = transport
    return recorder
end

"""
    run_transient!(simulation; end_time, recorder=nothing, monitor=nothing, monitor_every=100) -> NamedTuple

`end_time` (s)까지 안정 시간 간격으로 전진한다. 마지막 단계는 줄이지 않으므로 끝 시각을 한 단계 안에서 넘길 수 있다. `recorder`가 있으면 단계마다 힘을 기록한다.
`monitor(simulation)`는 `monitor_every` 단계마다 부른다. 결과: (time, steps).
"""
function run_transient!(simulation::FlowSimulation; end_time::Real, recorder=nothing, monitor=nothing,
                        monitor_every::Integer=100)
    if !isfinite(end_time) || end_time < 0 || monitor_every < 1
        throw(ArgumentError("transient analysis needs a finite nonnegative end time and a positive monitor interval"))
    end
    while simulation.time < end_time - 1e-12 * max(1.0, end_time)
        # 마지막 단계도 줄이지 않는다 (끝 시각을 dt 안에서 넘길 수 있다). BDIM 전이층 속도가 dt에 따라 달라져
        # 갑자기 줄인 단계는 검사 체적 운동량의 시간 미분에 튀는 값을 만든다.
        dt = stable_time_step(simulation)
        step!(simulation; dt=dt)
        if recorder !== nothing
            record_force!(recorder, simulation)
        end
        if monitor !== nothing && simulation.steps % monitor_every == 0
            monitor(simulation)
        end
    end
    return (time=simulation.time, steps=simulation.steps)
end

# 적응 시간 간격은 허용하되 표본의 순서와 대응을 확인한다.
function check_sample_times(times, values)
    length(times) == length(values) || throw(ArgumentError("시각과 표본 개수가 다릅니다."))
    for i in eachindex(times)
        isfinite(times[i]) || throw(ArgumentError("표본 시각은 유한해야 합니다."))
        if i != firstindex(times)
            dt = times[i] - times[i-1]
            isfinite(dt) && dt > 0 || throw(ArgumentError("표본 시각은 유한한 양의 간격으로 증가해야 합니다."))
        end
    end
end

# 명시한 통계 구간은 양 끝을 포함한다. 마지막 표본에서 통계를 시작할 수는 없다.
function force_window_indices(times, forces, start, stop=Inf)
    check_sample_times(times, forces)
    isfinite(start) && 0 <= start < stop || throw(ArgumentError("힘 통계 구간을 확인하세요."))
    all(f -> length(f) == 3 && all(isfinite, f), forces) || throw(ArgumentError("유효하지 않은 힘 표본입니다."))
    indices = searchsortedfirst(times, start):searchsortedlast(times, stop)
    if isempty(indices) || start >= times[last(indices)]
        throw(ArgumentError("통계 시작 시각 이후 구간에 유효한 힘 표본이 없습니다."))
    end
    return indices
end

"""
    oscillation_statistics(times, values; start_time=-Inf) -> NamedTuple

`start_time` 뒤 신호의 최댓값, 최솟값, 평균과 주 진동수 (Hz).
진동수는 평균을 위로 지나는 시각 (선형 보간) 사이의 평균 간격의 역수다:
f = (n − 1) / (t_n − t_1). 지나는 점이 두 개보다 적으면 NaN이다.
"""
function oscillation_statistics(times::AbstractVector, values::AbstractVector; start_time::Real=-Inf)
    check_sample_times(times, values)
    all(isfinite, values) || throw(ArgumentError("표본 값은 유한해야 합니다."))
    selected = [n for n in eachindex(times) if times[n] >= start_time]
    if isempty(selected)
        throw(ArgumentError("no samples after start_time $(start_time)"))
    end
    window_times = times[selected]
    window_values = values[selected]
    mean_value = sum(window_values) / length(window_values)
    crossings = Float64[]
    for n in 2:length(window_values)
        before = window_values[n - 1] - mean_value
        after = window_values[n] - mean_value
        if before < 0 && after >= 0
            fraction = -before / (after - before)
            push!(crossings, window_times[n - 1] + fraction * (window_times[n] - window_times[n - 1]))
        end
    end
    frequency = NaN
    if length(crossings) >= 2
        frequency = (length(crossings) - 1) / (crossings[end] - crossings[1])
    end
    return (maximum=maximum(window_values), minimum=minimum(window_values), mean=mean_value, frequency_hz=frequency)
end

# 균일 엇갈림 격자의 비정상 힘. 원래 보간 방식과 독립적으로 매 단계의 실제 운동량 식을 적분한다.
"""
    MACForceRecorder(simulation, lower, upper)

정지한 몸을 두른 상자 [lower, upper] (m)에서 Heun 두 단계의 운동량 수지로 힘 (N)을 기록한다.
속도 성분의 검사체적을 합하므로 면 위에서 차분한 항이 내부에서 상쇄된다.

    F = ρ h³ Σ w [ (rⁿ+r*)/2 − (∇(φ₁/2+φ₂) + uⁿ⁺¹−uⁿ)/Δt ]

상자 경계에 걸친 성분 면은 w=1/2, 안쪽 면은 w=1이다. 지정 경계의 수직 면은
운동량 자유도가 아니므로 제외한다. 몸의 전이층 전체가 상자 안에 있어야 한다.
영역을 관통하는 원기둥에서는 축의 수직 방향 두 성분을 해석한다.
빈 유체는 수지의 영점 검사에 쓸 수 있다. 처음 생성할 때만 가속도 배열 하나를 추가한다.
"""
mutable struct MACForceRecorder{S<:FlowSimulation}
    simulation::S
    lower_index::Vector{Int}
    upper_index::Vector{Int}
    previous_step::Int
    previous_time::Float64
    times::Vector{Float64}
    forces::Vector{NTuple{3,Float64}}
end

function MACForceRecorder(simulation::FlowSimulation, lower, upper)
    if simulation.motion !== nothing
        throw(ArgumentError("이산 운동량 수지 기록기는 정지한 몸만 지원합니다."))
    end
    grid = simulation.grid
    first, last = box_plane_indices(grid,lower,upper)
    check_mac_support(simulation,first,last)
    if simulation.heun_rhs === nothing
        simulation.heun_rhs = zeros(size(simulation.u))
    end
    return MACForceRecorder(simulation,first,last,simulation.steps,simulation.time,
        Float64[],NTuple{3,Float64}[])
end

function check_mac_support(simulation,first,last)
    grid = simulation.grid
    for cell in interior_cells(grid)
        for component in 1:3
            if cell[component] == 2 || simulation.body.fluid_fraction[cell,component] == 1
                continue
            end
            for axis in 1:3
                coordinate = cell[axis]-2
                if coordinate < first[axis] || coordinate >= last[axis]
                    throw(ArgumentError("검사체적이 몸의 전이층 전체를 포함하지 않습니다."))
                end
                if component == axis && coordinate == first[axis]
                    throw(ArgumentError("검사체적 경계가 전이층을 가릅니다. 여유 칸을 늘리세요."))
                end
            end
        end
    end
end

function mac_component_force(simulation,first,last,component)
    grid = simulation.grid
    h = grid.h
    dt = simulation.last_dt
    offset = unit_offset(component)
    ranges = ntuple(3) do axis
        if axis == component
            max(first[axis]+2,3):min(last[axis]+2,grid.dims[axis]+1)
        else
            (first[axis]+2):(last[axis]+1)
        end
    end
    # 전체 압력 차를 쓴다. 투영에서 μ₀가 곱해진 몫과의 차이가 차폐된 압력에 대한 반력이다.
    predictor = simulation.potential_predictor
    corrector = simulation.potential_corrector
    mean_rhs = simulation.heun_rhs
    impulse = 0.0
    for cell in CartesianIndices(ranges)
        weight = 1.0
        if cell[component] == first[component]+2 || cell[component] == last[component]+2
            weight = 0.5
        end
        other = cell-offset
        pressure_drop = 0.5*(predictor[cell]-predictor[other]) + (corrector[cell]-corrector[other])
        change = simulation.u[cell,component]-simulation.u_start[cell,component]
        impulse += weight*(dt*mean_rhs[cell,component] - pressure_drop/h - change)
    end
    return simulation.density*h^3*impulse/dt
end

"""
    record_force!(recorder::MACForceRecorder,simulation)

한 단계가 끝날 때마다 F (N)를 계산해 tⁿ + Δt/2 (s)에 저장한다.
하나의 유동장에서 서로 다른 상자를 동시에 비교할 수 있다.
"""
function record_force!(recorder::MACForceRecorder, simulation::FlowSimulation)
    if simulation !== recorder.simulation || recorder.previous_step + 1 != simulation.steps
        throw(ArgumentError("같은 유동장의 직전 단계부터 한 번씩 기록해야 합니다."))
    end
    force = ntuple(3) do component
        mac_component_force(simulation,recorder.lower_index,recorder.upper_index,component)
    end
    if !all(isfinite,force)
        throw(ErrorException("이산 운동량 수지에서 유한하지 않은 힘이 생겼습니다."))
    end
    push!(recorder.times,recorder.previous_time+simulation.last_dt/2)
    push!(recorder.forces,force)
    recorder.previous_step = simulation.steps
    recorder.previous_time = simulation.time
    return recorder
end
