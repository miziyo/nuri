# 시간에 따라 변하는 내부 유동: 속도나 압력이 변하는 포트, 시간 기록, 주기마다의 통계.

"""
    InternalFlowRecorder(forces=Pair{String, WallForceSampler}[])

단계마다 시각과 포트 유량 (m³/s), 포트 압력 (Pa), 벽의 힘과 토크를 모은다. `names`는 값의 이름이다.
"""
struct InternalFlowRecorder
    forces::Vector{Pair{String, WallForceSampler}}
    names::Vector{String}
    times::Vector{Float64}
    values::Vector{Vector{Float64}}
end

InternalFlowRecorder(forces=Pair{String, WallForceSampler}[]) =
    InternalFlowRecorder(collect(Pair{String, WallForceSampler}, forces), String[], Float64[], Vector{Float64}[])

# 지금 상태의 (이름 => 값): 포트마다 유량과 압력, 첫 포트에서 다른 포트까지의 압력 강하, 벽의 힘과 토크
function flow_quantities(simulation::InternalFlowSimulation, forces)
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

function record!(recorder::InternalFlowRecorder, simulation::InternalFlowSimulation)
    quantities = flow_quantities(simulation, recorder.forces)
    if isempty(recorder.names)
        append!(recorder.names, first.(quantities))
    end
    push!(recorder.times, simulation.time)
    push!(recorder.values, last.(quantities))
    return recorder
end

"""
    run_internal_transient!(simulation::InternalFlowSimulation; end_time, recorder=nothing, largest_step=Inf, monitor=nothing)

`end_time` (s)까지 전진하며 단계마다 `recorder`에 적는다. 시간 간격은 안정 한계와 `largest_step` (s) 가운데 작은 값이다.
마지막 단계 몇 개는 같은 크기로 나눠 `end_time`에 맞춘다.
"""
function run_internal_transient!(simulation::InternalFlowSimulation; end_time::Real, recorder=nothing, largest_step::Real=Inf, monitor=nothing)
    first_step = simulation.steps
    while simulation.time < end_time * (1 - 1e-12)
        dt = min(stable_time_step(simulation), largest_step)
        remaining = end_time - simulation.time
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
    return (steady=false, time=simulation.time, steps=simulation.steps - first_step, residual=NaN)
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
