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

몸이 돌면 (`angular_velocity`) 회전축 둘레의 모멘트 (`body_torque`)도 기록한다.

필드: `times`, `forces` (검사 체적, N), `surface_times`, `surface_forces` (N), `torques` (N m, `times`와 같은 시각).
"""
mutable struct TransientForceRecorder
    lower_index::Vector{Int}
    upper_index::Vector{Int}
    record_surface::Bool
    times::Vector{Float64}
    forces::Vector{NTuple{3, Float64}}
    surface_times::Vector{Float64}
    surface_forces::Vector{NTuple{3, Float64}}
    torques::Vector{Float64}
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
        Float64[], NTuple{3, Float64}[], Float64[], NTuple{3, Float64}[], Float64[],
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
    if is_turning(simulation.motion)
        push!(recorder.torques, body_torque(simulation))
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

"""
    oscillation_statistics(times, values; start_time=-Inf) -> NamedTuple

`start_time` 뒤 신호의 최댓값, 최솟값, 평균과 평균선 상향 교차로 추정한 진동수 (Hz).
진동수는 평균을 위로 지나는 시각 (선형 보간) 사이의 평균 간격의 역수다:
f = (n − 1) / (t_n − t_1). 지나는 점이 두 개보다 적으면 NaN이다.
이 수치만으로 주기 운동을 판정할 수 없다. 교차가 한때에 몰렸는지는 `oscillation_diagnostics`로 확인한다.
"""
function oscillation_statistics(times::AbstractVector, values::AbstractVector; start_time::Real=-Inf)
    return oscillation_window(times, values, start_time).statistics
end

# 원래 통계와 시간 분포에 같은 표본과 보간점을 사용한다.
function oscillation_window(times, values, start_time)
    if axes(times) != axes(values)
        throw(DimensionMismatch("표본 시각과 신호 값의 길이가 다릅니다"))
    end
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
    statistics = (maximum=maximum(window_values), minimum=minimum(window_values), mean=mean_value, frequency_hz=frequency)
    return (; statistics, crossings, window_times)
end

"""
    oscillation_diagnostics(times, values; start_time=-Inf) -> NamedTuple

실제 시각 t [s]를 따라 평균선을 위로 지난 시각 c₁ … cₙ의 분포를 구한다.
`crossings`는 상향 교차 횟수 n, `coverage`는 (cₙ − c₁)/(t끝 − t시작)이다.
`longest_gap_periods`는 양 끝을 포함한 최장 공백을 평균 주기 P = (cₙ − c₁)/(n − 1)로 나눈 값이다.
`period_cv`는 연속한 교차 간격의 모집단 표준편차를 P로 나눈 값이다.

교차가 두 번 미만이면 시간 비율은 0, 최장 공백의 주기 수는 NaN이다. 시각이 하나뿐이면 시간 비율도
NaN이다. 온전한 주기가 두 개 미만이면 변동계수는 NaN이다. 신호의 크기나 물리적 원인은 판정하지 않는다.
"""
function oscillation_diagnostics(times::AbstractVector, values::AbstractVector; start_time::Real=-Inf)
    if any(time -> !isfinite(time), times) || any(value -> !isfinite(value), values)
        throw(ArgumentError("시각과 신호 값은 유한해야 합니다"))
    end
    if !all(i -> times[i] > times[i - 1], (firstindex(times) + 1):lastindex(times))
        throw(ArgumentError("시각은 순서대로 증가해야 합니다"))
    end
    return crossing_diagnostics(oscillation_window(times, values, start_time))
end

function crossing_diagnostics(window)
    crossings = window.crossings
    count = length(crossings)
    start_s = first(window.window_times)
    stop_s = last(window.window_times)
    if count < 2
        coverage = stop_s > start_s ? 0.0 : NaN
        return (; crossings=count, coverage, longest_gap_periods=NaN, period_cv=NaN)
    end
    span = last(crossings) - first(crossings)
    if span <= 0 || stop_s <= start_s
        return (; crossings=count, coverage=NaN, longest_gap_periods=NaN, period_cv=NaN)
    end
    period_s = span / (count - 1)
    longest_gap_s = max(first(crossings) - start_s, stop_s - last(crossings))
    squared = 0.0
    for i in 2:count
        gap_s = crossings[i] - crossings[i - 1]
        longest_gap_s = max(longest_gap_s, gap_s)
        squared += (gap_s / period_s - 1)^2
    end
    coverage = span / (stop_s - start_s)
    longest_gap_periods = longest_gap_s / period_s
    period_cv = count >= 3 ? sqrt(squared / (count - 1)) : NaN
    return (; crossings=count, coverage, longest_gap_periods, period_cv)
end
