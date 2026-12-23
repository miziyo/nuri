# 블록 시스템을 밖에서 정한 시각까지 조금씩 전진시킨다. 다른 풀이기 (예: 3D 유동)와 시간마다 값을 주고받을 때 쓴다.

"""
    SystemStepper(system, method; t_end, first_stop_s, initial_state=nothing, frozen_time_s=nothing)

블록 시스템의 시간 적분을 `advance_system!`로 구간마다 나눠 한다. 구간 사이에는 적분기의 과거 값을 그대로 쓴다.
구간의 경계에서 부품의 값을 바꿔도 된다. 바뀐 값은 다음 구간부터 쓰인다.

- `method`: 가변 간격 풀이기 BDF, NDF, DormandPrince.
- `t_end` (s): 끝 시각. `first_stop_s` (s): 첫 구간의 끝.
- `initial_state`: 처음 상태 (`stepper.state`와 같은 순서). `nothing`이면 블록의 처음 상태를 쓴다.
- `frozen_time_s`: 값을 주면 입력 신호를 그 시각의 값으로 고정한다. 그 시각의 정상 상태를 찾을 때 쓴다.

지연 블록과 연동 해석 블록은 쓸 수 없다. 일어난 사건은 `events`에 남는다.
"""
mutable struct SystemStepper{R, I}
    rhs::R
    integrator::I
    state::Vector{Float64}
    time_s::Float64
    frozen_time_s::Union{Nothing, Float64}
    events::Vector{SimulationEvent}
end

function SystemStepper(system::BlockSystem, method; t_end::Real, first_stop_s::Real, initial_state=nothing, frozen_time_s=nothing)
    if !isa(method, Union{DormandPrince, BDF, NDF})
        throw(ArgumentError("a system that advances in steps needs method bdf, ndf or dopri5"))
    end
    if first_stop_s <= 0 || first_stop_s > t_end || !isfinite(t_end)
        throw(ArgumentError("the first stop must be in (0, t_end], got $(first_stop_s) and $(t_end)"))
    end
    for (name, block) in zip(system.names, system.blocks)
        if records_history(block) || block isa CoSimulationBlock
            throw(ArgumentError("block $(repr(name)) has delays or its own solver; such a block cannot be used in a system that advances in steps"))
        end
    end
    rhs, state = prepare_simulation(system)
    _, event_ranges, _, _ = system_event_layout(system)
    if initial_state === nothing
        initialize_from_inputs!(rhs, state, 0.0, event_ranges)
    elseif length(initial_state) == length(state)
        state = collect(Float64, initial_state)
    else
        throw(ArgumentError("the system has $(length(state)) states, got $(length(initial_state)) initial values"))
    end
    frozen = frozen_time_s === nothing ? nothing : Float64(frozen_time_s)
    clock = frozen === nothing ? identity : (t -> frozen)
    times = [0.0, Float64(first_stop_s), Float64(t_end)]
    if isempty(event_ranges)
        method = history_simulation_method(system, method)
        problem = event_ode_problem(method, rhs, state, times; clock)
        integrator = method isa DormandPrince ? NuriODE.DormandPrinceIntegrator(problem, method, times[2]) : NuriODE.BDFIntegrator(problem, method, times[2])
        events = SimulationEvent[]
    else
        integrator, events = event_integrator(system, event_simulation_method(system, method, t_end), rhs, state, times; clock)
    end
    return SystemStepper(rhs, integrator, copy(state), 0.0, frozen, events)
end

"""
    advance_system!(stepper::SystemStepper, stop_s) -> stepper

`stop_s` (s)까지 적분한다. 그 시각의 상태는 `stepper.state`다.
"""
function advance_system!(stepper::SystemStepper, stop_s::Real)
    if stop_s <= stepper.time_s
        throw(ArgumentError("the next stop $(stop_s) s must be after $(stepper.time_s) s"))
    end
    copyto!(stepper.state, advance_integrator!(stepper.integrator, Float64(stop_s)))
    stepper.time_s = stop_s
    return stepper
end

advance_integrator!(integrator::NuriODE.BDFIntegrator, stop_s::Float64) = NuriODE.advance_bdf_to!(integrator, stop_s)

function advance_integrator!(integrator::NuriODE.EventIntegrator, stop_s::Float64)
    refresh_slope!(integrator.solver)
    return NuriODE.advance_events_to!(integrator, stop_s)
end

function advance_integrator!(integrator::NuriODE.DormandPrinceIntegrator, stop_s::Float64)
    refresh_slope!(integrator)
    return NuriODE.advance_dopri5_to!(integrator, stop_s)
end

# 구간의 경계에서 부품의 값이 바뀌었으면 DormandPrince는 앞 구간의 끝 기울기를 쓸 수 없다.
refresh_slope!(solver) = nothing

function refresh_slope!(solver::NuriODE.DormandPrinceIntegrator)
    if solver.steps > 0
        NuriODE.restart_dopri5_slope!(solver)
    end
    return nothing
end

"""
    system_outputs(stepper::SystemStepper) -> Vector{Vector{Float64}}

지금 시각의 모든 블록의 출력. 순서는 `system.blocks`와 같다.
"""
function system_outputs(stepper::SystemStepper)
    time_s = something(stepper.frozen_time_s, stepper.time_s)
    evaluate_all_outputs!(stepper.rhs, stepper.state, time_s)
    return copy.(stepper.rhs.y)
end

"""
    collect_outputs(system, times, samples, events=[]) -> SimulationResult

`system_outputs`를 시각마다 모은 목록 `samples`를 `simulate`와 같은 결과로 바꾼다.
"""
function collect_outputs(system::BlockSystem, times::AbstractVector, samples::AbstractVector, events=SimulationEvent[])
    outputs = Dict(name => reduce(hcat, [sample[index] for sample in samples]) for (index, name) in enumerate(system.names))
    return SimulationResult(collect(Float64, times), outputs, copy(system.names), copy(events))
end
