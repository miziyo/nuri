# 시간에 따라 변하는 내부 유동: 속도나 압력이 변하는 포트, 처음 상태, 시간 기록, 남기는 시각의 흐름, 주기마다의 통계.

"""
    FlowFrame(time_s, u, pressure, turbulence_energy)

한 시각의 흐름. `u`와 `pressure`는 풀이의 같은 이름의 배열을 복사한 것이다. 압력은 차이가 압력 자체보다 훨씬 작을 수 있어 Float64로 둔다.
`turbulence_energy`는 난류 에너지 k (m²/s²)다. 벽 마찰을 읽을 때 쓴다. 층류에서는 비어 있다.
"""
struct FlowFrame
    time_s::Float64
    u::Array{Float32}
    pressure::Array{Float64}
    turbulence_energy::Array{Float32}
end

"""
    InternalFlowRecorder(forces=Pair{String, WallForceSampler}[]; frame_times=Float64[])

단계마다 시각과 포트 유량 (m³/s), 포트 압력 (Pa), 벽의 힘과 토크를 모은다. `names`는 값의 이름이다.
`frame_times` (s, 커지는 순서)의 흐름은 `frames`에 통째로 남긴다. 풀이는 그 시각에 단계의 끝을 맞춘다.
"""
struct InternalFlowRecorder
    forces::Vector{Pair{String, WallForceSampler}}
    names::Vector{String}
    times::Vector{Float64}
    values::Vector{Vector{Float64}}
    frame_times::Vector{Float64}
    frames::Vector{FlowFrame}
end

InternalFlowRecorder(forces=Pair{String, WallForceSampler}[]; frame_times=Float64[]) =
    InternalFlowRecorder(collect(Pair{String, WallForceSampler}, forces), String[], Float64[], Vector{Float64}[], collect(Float64, frame_times), FlowFrame[])

# 지금 상태의 (이름 => 값): 포트마다 유량과 압력, 첫 포트에서 다른 포트까지의 압력 강하, 벽의 힘과 토크
function flow_quantities(simulation::AbstractInternalFlow, forces)
    quantities = Pair{String, Float64}[]
    names = [opening.port.name for opening in simulation.openings]
    pressures = [port_pressure(simulation, number) for number in eachindex(names)]
    for (number, name) in enumerate(names)
        push!(quantities, "$(name)_flow_rate_m3_s" => port_flow_rate(simulation, number))
        push!(quantities, "$(name)_pressure_Pa" => pressures[number])
    end
    for number in 2:length(names)
        push!(quantities, "pressure_drop_$(names[1])_to_$(names[number])_Pa" => pressures[1] - pressures[number])
    end
    for (name, sampler) in forces
        force = wall_force(simulation, sampler)
        for (axis, label) in enumerate(("x", "y", "z"))
            push!(quantities, "$(name)_force_$(label)_N" => force.pressure[axis] + force.friction[axis])
        end
        for (axis, label) in enumerate(("x", "y", "z"))
            push!(quantities, "$(name)_friction_force_$(label)_N" => force.friction[axis])
        end
        for (axis, label) in enumerate(("x", "y", "z"))
            push!(quantities, "$(name)_moment_$(label)_N_m" => force.moment[axis])
        end
    end
    return quantities
end

function record!(recorder::InternalFlowRecorder, simulation::AbstractInternalFlow)
    quantities = flow_quantities(simulation, recorder.forces)
    if isempty(recorder.names)
        append!(recorder.names, first.(quantities))
    end
    push!(recorder.times, simulation.time)
    push!(recorder.values, last.(quantities))
    next_frame = length(recorder.frames) + 1
    if next_frame <= length(recorder.frame_times) && is_reached(simulation.time, recorder.frame_times[next_frame])
        push!(recorder.frames, FlowFrame(simulation.time, Float32.(simulation.u), copy(simulation.pressure), turbulence_energy(simulation)))
    end
    return recorder
end

turbulence_energy(simulation::AbstractInternalFlow) = Float32[]
turbulence_energy(simulation::InternalFlowSimulation) = simulation.turbulence === nothing ? Float32[] : Float32.(simulation.turbulence.k)

is_reached(time, wanted) = time >= wanted * (1 - 1e-12)

"""
    run_internal_transient!(simulation::AbstractInternalFlow; end_time, recorder=nothing, largest_step=Inf, monitor=nothing)

`end_time` (s)까지 전진하며 시작할 때와 단계마다 `recorder`에 적는다. 시간 간격은 안정 한계와 `largest_step` (s) 가운데 작은 값이다.
`end_time`과 `recorder.frame_times`의 시각에는, 그 앞의 단계 몇 개를 같은 크기로 나눠 단계의 끝을 맞춘다.
난류의 확산은 단계마다 되풀이해 시간까지 맞게 푼다 (`ImplicitSweeps`).
"""
function run_internal_transient!(simulation::AbstractInternalFlow; end_time::Real, recorder=nothing, largest_step::Real=Inf, monitor=nothing)
    follow_time!(simulation)
    first_step = simulation.steps
    stops = recorder === nothing ? Float64[] : filter(time -> !is_reached(simulation.time, time) && !is_reached(time, end_time), recorder.frame_times)
    if recorder !== nothing
        record!(recorder, simulation)
    end
    for stop in [stops; Float64(end_time)]
        while !is_reached(simulation.time, stop)
            dt = min(stable_time_step(simulation), largest_step)
            remaining = stop - simulation.time
            if remaining < 5 * dt
                dt = remaining / ceil(Int, remaining / dt)
            end
            step!(simulation; dt=dt)
            check_divergence(simulation)
            if recorder !== nothing
                record!(recorder, simulation)
            end
            if monitor !== nothing
                monitor(simulation, NaN)
            end
        end
    end
    return (steady=false, time=simulation.time, steps=simulation.steps - first_step, residual=NaN)
end

"""
    start_steady!(simulation; limits...) -> Bool

포트의 값을 시각 0의 값에 멈춰 두고 정상 흐름을 풀어, 그 흐름에서 시각 0을 시작하게 한다. 멈춘 유체에서 시작하면 첫 단계에 유량이 갑자기 생겨
압력이 끝없이 커진다. `limits`는 `run_until_steady!`의 인수다. 정상에 닿았는지를 돌려준다.
"""
function start_steady!(simulation::AbstractInternalFlow; limits...)
    ports = [opening.port for opening in simulation.openings]
    for opening in simulation.openings
        opening.port = with_time_factor(opening.port, AdjustableFactor(opening.port.time_factor(0.0)))
    end
    status = try
        run_until_steady!(simulation; limits...)
    finally
        for (opening, port) in zip(simulation.openings, ports)
            opening.port = port
        end
    end
    simulation.time = 0.0
    simulation.steps = 0
    return status.steady
end

with_time_factor(port::FlowPort, time_factor) =
    FlowPort((name == :time_factor ? time_factor : getfield(port, name) for name in fieldnames(FlowPort))...)

# 시각 0에 흐르는지: 유입이나 벽이 움직이거나, 포트의 압력이 서로 다르다.
function flows_at_start(ports, walls)
    pressures = [port.pressure * port.time_factor(0.0) for port in ports if !is_inflow(port)]
    return !isempty(walls) || any(port -> is_inflow(port) && port.time_factor(0.0) != 0, ports) || !allequal(pressures)
end

const FRAME_INTERVALS = 40
const SMALLEST_FRAME_INTERVALS = 10
const FRAME_MEMORY_BYTES = 1.5e9

"""
    frame_times(signals, first_time, end_time, frame_bytes) -> Vector{Float64}

흐름을 통째로 남길 시각 (s): `first_time`부터 `end_time`까지 고른 간격과, 표의 시각. 흐름은 표가 꺾이는 시각에 가장 빠르거나 압력 강하가 가장 클 때가 많다.
흐름 하나의 크기 `frame_bytes`가 크면 간격의 수를 줄인다.
"""
function frame_times(signals, first_time::Real, end_time::Real, frame_bytes::Real)
    length_s = end_time - first_time
    count = clamp(floor(Int, FRAME_MEMORY_BYTES / frame_bytes), SMALLEST_FRAME_INTERVALS, FRAME_INTERVALS)
    knots = Float64[]
    for signal in signals
        if !isa(signal, TableSignal)
            continue
        end
        shifts = signal.repeat ? (floor(first_time / signal.times[end]):floor(end_time / signal.times[end])) .* signal.times[end] : [0.0]
        append!(knots, shift + time for shift in shifts for time in signal.times)
    end
    filter!(time -> first_time < time < end_time, knots)
    even = collect(range(first_time, end_time; length=count + 1))
    chosen = length(knots) > count ? even : sort!([even; knots])
    return [time for (place, time) in enumerate(chosen) if place == 1 || time - chosen[place - 1] > 1e-9 * length_s]
end

"""
    show_frame!(simulation, frame) -> simulation

`simulation`의 속도와 압력을 남긴 시각의 흐름으로 바꾼다. 여러 시각을 읽은 뒤에는 `result.history.frames[end]`로 되돌린다.
"""
function show_frame!(simulation::AbstractInternalFlow, frame::FlowFrame)
    simulation.u .= frame.u
    simulation.pressure .= frame.pressure
    if !isempty(frame.turbulence_energy)
        simulation.turbulence.k .= frame.turbulence_energy
    end
    return simulation
end

"""
    each_frame(read, simulation, recorder) -> Vector

남긴 시각마다 `read(simulation)`을 부른 답. 끝나면 `simulation`은 마지막 흐름으로 돌아온다. 남긴 시각이 없으면 지금 흐름만 읽는다.
"""
function each_frame(read, simulation::AbstractInternalFlow, recorder)
    if recorder === nothing || isempty(recorder.frames)
        return [read(simulation)]
    end
    u, pressure = copy(simulation.u), copy(simulation.pressure)
    energy = isempty(recorder.frames[1].turbulence_energy) ? nothing : copy(simulation.turbulence.k)
    found = [read(show_frame!(simulation, frame)) for frame in recorder.frames]
    simulation.u .= u
    simulation.pressure .= pressure
    if energy !== nothing
        simulation.turbulence.k .= energy
    end
    return found
end

"""
    port_histories(recorder, port_count) -> (flow_rates, pressures)

단계마다의 포트 유량 (m³/s)과 포트 압력 (Pa). 열 하나가 포트 하나다. `flow_quantities`는 포트마다 유량과 압력을 차례로 맨 앞에 적는다.
"""
function port_histories(recorder::InternalFlowRecorder, port_count::Integer)
    column(number) = [row[number] for row in recorder.values]
    return (flow_rates=stack(column(2 * port - 1) for port in 1:port_count), pressures=stack(column(2 * port) for port in 1:port_count))
end

"""
    pressure_drops(pressures) -> Vector{Float64}

시각마다의 가장 큰 압력 강하 (Pa): 포트의 평균 압력 가운데 가장 큰 값과 가장 작은 값의 차이. `pressures`의 행 하나가 시각 하나다.
"""
pressure_drops(pressures::AbstractMatrix) = [maximum(row) - minimum(row) for row in eachrow(pressures)]

"""
    judged_from(schedule) -> Float64

이 시각 (s)부터 끝까지의 값으로 판정한다. 되풀이하는 흐름은 처음 상태의 영향이 사라진 마지막 한 주기만 보고, 되풀이하지 않는 흐름은 처음부터 본다.
"""
judged_from(schedule) = schedule.period > 0 ? max(schedule.end_time - schedule.period, 0.0) : 0.0

"""
    solve_transient!(simulation, forces, schedule; monitor=nothing, times=nothing, step_ratio=1) -> (recorder, status)

`schedule` (`end_time`, `period`, `starts_steady`)대로 푼다. `times`는 흐름을 남길 시각이고, 주지 않으면 `frame_times`가 고른다.
`step_ratio`는 한 주기를 나누는 가장 긴 시간 간격에 곱하는 수다. 칸을 키워 다시 풀 때 시간 간격도 함께 키운다.
"""
function solve_transient!(simulation::AbstractInternalFlow, forces, schedule; monitor=nothing, times=nothing, step_ratio::Real=1)
    is_settled = !schedule.starts_steady || start_steady!(simulation; end_time=schedule.settling_limit, monitor=monitor)
    if !schedule.starts_steady
        fill_incoming_turbulence!(simulation)
    end
    if times === nothing
        frame_bytes = 4 * length(simulation.u) + 8 * length(simulation.pressure)
        times = frame_times([opening.port.time_factor for opening in simulation.openings], judged_from(schedule), schedule.end_time, frame_bytes)
    end
    recorder = InternalFlowRecorder(forces; frame_times=times)
    largest_step = schedule.period > 0 ? step_ratio * schedule.period / SMALLEST_STEPS_PER_PERIOD : Inf
    status = run_internal_transient!(simulation; end_time=schedule.end_time, recorder=recorder, largest_step=largest_step, monitor=monitor)
    return recorder, merge(status, (schedule=schedule, is_start_steady=is_settled))
end

"""
    period_statistics(recorder, period) -> Vector{Pair{String, Float64}}

마지막 한 주기 (`period` s)의 시간 평균, 최댓값, 최솟값. 이름 뒤에 `_mean`, `_max`, `_min`을 붙인다.
"""
function period_statistics(recorder::InternalFlowRecorder, period::Real)
    start = recorder.times[end] - period
    selected = findall(time -> time >= start - 1e-9 * period, recorder.times)
    times = recorder.times[selected]
    statistics = Pair{String, Float64}[]
    for (column, name) in enumerate(recorder.names)
        values = [recorder.values[row][column] for row in selected]
        area = sum((values[k] + values[k + 1]) / 2 * (times[k + 1] - times[k]) for k in 1:(length(times) - 1))
        push!(statistics, "$(name)_mean" => area / (times[end] - times[1]))
        push!(statistics, "$(name)_max" => maximum(values))
        push!(statistics, "$(name)_min" => minimum(values))
    end
    return statistics
end

"""
    write_internal_history(path, recorder) -> path

시간 기록을 CSV로 쓴다. 첫 열은 `time_s`다.
"""
function write_internal_history(path::AbstractString, recorder::InternalFlowRecorder)
    open(path, "w") do io
        println(io, join(["time_s"; recorder.names], ","))
        for (time, values) in zip(recorder.times, recorder.values)
            println(io, join([@sprintf("%.9g", value) for value in [time; values]], ","))
        end
    end
    return path
end
