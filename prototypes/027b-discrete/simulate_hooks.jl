# 제안 패키지 변경 (시제품에서만): NuriSystem.simulate_events에 두 훅을 더한 사본.
#   1. 시작: initialize_state! (입력으로 처음 상태). 블록 순서로 두 번 돌린다.
#   2. 사건 적용 뒤: after_events!를 모든 사건 블록에 부르고, 바뀐 것이 있으면 모드 갱신과 검사를 되풀이한다.
import NuriSystem: prepare_simulation, system_event_layout, evaluate_all_outputs!, inputs!, refresh_event_modes!,
    start_event_modes!, event_ode_problem, copy_event_outputs, record_dense_outputs!, SimulationResult, SimulationEvent

function initialize_from_inputs!(rhs, state, t)
    blocks = rhs.system.blocks
    if !any(initializes_from_inputs, blocks)
        return nothing
    end
    for pass in 1:2
        for i in eachindex(blocks)
            if initializes_from_inputs(blocks[i])
                evaluate_all_outputs!(rhs, state, t)
                inputs!(rhs.input_sources, rhs.y, rhs.u, i)
                initialize_state!(view(state, rhs.ranges[i]), blocks[i], rhs.u[i], t)
            end
        end
    end
    return nothing
end

function simulate_hooks(system, method; t_end, n_steps)
    rhs, x = prepare_simulation(system)
    initialize_from_inputs!(rhs, x, 0.0)
    entries, ranges, directions, terminal = system_event_layout(system)
    times = collect(range(0.0, Float64(t_end); length=n_steps + 1))
    event_log = SimulationEvent[]

    function guards!(g, state, t)
        evaluate_all_outputs!(rhs, state, t)
        for (i, guard_range) in ranges
            inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            event_values!(view(g, guard_range), system.blocks[i], view(state, rhs.ranges[i]),
                rhs.u[i], t, rhs.internal_states[i])
        end
        return nothing
    end

    function edge_pass!(state, t)
        for iteration in 1:100
            evaluate_all_outputs!(rhs, state, t)
            changed = false
            for (i, _) in ranges
                inputs!(rhs.input_sources, rhs.y, rhs.u, i)
                if after_events!(view(state, rhs.ranges[i]), system.blocks[i], rhs.u[i], t, rhs.internal_states[i])
                    push!(event_log, SimulationEvent(t, system.names[i], 0, true, copy_event_outputs(rhs)))
                    changed = true
                    # 상류의 값이 바뀌었으면 다음 블록은 새 출력으로 본다.
                    evaluate_all_outputs!(rhs, state, t)
                end
            end
            if !changed
                return nothing
            end
            refresh_event_modes!(rhs, ranges, state, t)
        end
        throw(ArgumentError("edge events did not settle at t = $t"))
    end

    function affect!(state, t, indices)
        evaluate_all_outputs!(rhs, state, t)
        held_inputs = Vector{Float64}[]
        for index in indices
            block_number, _ = entries[index]
            inputs!(rhs.input_sources, rhs.y, rhs.u, block_number)
            push!(held_inputs, copy(rhs.u[block_number]))
        end
        for (position, index) in enumerate(indices)
            block_number, local_index = entries[index]
            push!(event_log, SimulationEvent(t, system.names[block_number], local_index, true, copy_event_outputs(rhs)))
            apply_event!(view(state, rhs.ranges[block_number]), system.blocks[block_number],
                held_inputs[position], t, local_index, rhs.internal_states[block_number])
        end
        refresh_event_modes!(rhs, ranges, state, t)
        edge_pass!(state, t)
        return nothing
    end

    function observe!(state, t, index)
        evaluate_all_outputs!(rhs, state, t)
        block_number, local_index = entries[index]
        push!(event_log, SimulationEvent(t, system.names[block_number], local_index, false, copy_event_outputs(rhs)))
        return nothing
    end

    start_event_modes!(rhs, ranges, x, first(times), last(times))
    problem = event_ode_problem(method, rhs, x, times)
    events = NuriODE.StateEvents(guards!, directions; terminal, affect!, observe!)
    integrator = NuriODE.EventIntegrator(NuriODE.EventProblem(problem, events), method, times[2])
    recorded = Dict(name => zeros(n_outputs(block), length(times)) for (name, block) in zip(system.names, system.blocks))
    record_dense_outputs!(recorded, rhs, integrator, x, times)
    sort!(event_log; by=event -> event.time_s)
    return SimulationResult(times, recorded, copy(system.names), event_log)
end

# ---------- 시험 모델 E2 ----------
# u = sin(2π t). sh1 = S&H(u, sin(2π 3t + 0.5); Y0 −2). sh2 = S&H(u, Step(0.4123, 0 → 1); Y0 0.25) (다른 블록의 사건으로 뜀).
# int_rise: I = cos(2π t), R = sin(2π 1.5 t + 0.3) (상승), X0 = 0.5 + 0.2 t (외부).
# int_fall: I = 1, x0 0.2, R = Step(0.7111, 1 → 0) (하강, 다른 블록의 사건).
# int_sat: I = 2 cos(2π t), 포화 [−0.2, 0.25], x0 0, R = Step(0.4123, 0 → 1) (상승).
# tf_lag: T 0.3, U = sin(2π t), R = sin(2π 1.2 t + 0.2) (양쪽), Y0 = 0.5 + 0.2 t (외부).
# tf_ll: leadlag T1 0.5, T2 0.2, U = 1 + 0.5 sin(2π t), Y0 = 0.4 (외부). tf_ll_int: 같은 U, y0 0.3 (내부, 실제 u(0) 사용).
const E2_OUTPUTS = ("sh1", "sh2", "int_rise", "int_fall", "int_sat", "tf_lag", "tf_ll", "tf_ll_int")
function build_e2()
    s = BlockSystem()
    add!(s, "u", SineWave(; amplitude=1.0, frequency_Hz=1.0))
    add!(s, "trig", SineWave(; amplitude=1.0, frequency_Hz=3.0, phase_rad=0.5))
    add!(s, "step_up", Step(0.4123, 0.0, 1.0; zero_crossing=true))
    add!(s, "step_down", Step(0.7111, 1.0, 0.0; zero_crossing=true))
    add!(s, "cosine", SineWave(; amplitude=1.0, frequency_Hz=1.0, phase_rad=pi / 2))
    add!(s, "cosine2", SineWave(; amplitude=2.0, frequency_Hz=1.0, phase_rad=pi / 2))
    add!(s, "r_rise", SineWave(; amplitude=1.0, frequency_Hz=1.5, phase_rad=0.3))
    add!(s, "r_either", SineWave(; amplitude=1.0, frequency_Hz=1.2, phase_rad=0.2))
    add!(s, "ramp_ic", Ramp(; slope=0.2, initial_output=0.5, zero_crossing=false))
    add!(s, "one", Constant(1.0))
    add!(s, "ic_ll", Constant(0.4))
    add!(s, "u_ll", SineWave(; amplitude=0.5, bias=1.0, frequency_Hz=1.0))
    add!(s, "sh1", SampleHoldP(-2.0), "u", "trig")
    add!(s, "sh2", SampleHoldP(0.25), "u", "step_up")
    add!(s, "int_rise", ResetIntegratorP(0.0, Inf, -Inf, :rising, true), "cosine", "r_rise", "ramp_ic")
    add!(s, "int_fall", ResetIntegratorP(0.2, Inf, -Inf, :falling, false), "one", "step_down")
    add!(s, "int_sat", ResetIntegratorP(0.0, 0.25, -0.2, :rising, false), "cosine2", "step_up")
    add!(s, "tf_lag", ResetTransferFunctionP(:lag, 0.3, 2.0, 1.0, 0.0, :either, true), "u", "r_either", "ramp_ic")
    add!(s, "tf_ll", ResetTransferFunctionP(:leadlag, 1.0, 0.5, 0.2, 0.0, :none, true), "u_ll", "ic_ll")
    add!(s, "tf_ll_int", ResetTransferFunctionP(:leadlag, 1.0, 0.5, 0.2, 0.3, :none, false), "u_ll")
    return s
end
e2_outputs(r) = reduce(vcat, [r.outputs[n][1:1, :] for n in E2_OUTPUTS])
