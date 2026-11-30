# 시제품 031: Hard Stop instantaneous impact (mode chart)를 017b 부품 인터페이스로 짧게 구현하고, 회로망의 충격량
# 상태 되맞춤을 NetworkBlock의 apply_event! 덮어쓰기로 시험한다. 모델 I1~I4를 BigFloat 기준해와 Simscape CSV에 비교한다.
# 사용 (저장소 최상위): julia --project=. prototypes/031-impact/impact_prototype.jl
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_states, component_internals, component_guards, guard_directions,
    initial_states, next_mode, guards!, evaluate!, state_derivatives!
using NuriNetwork: port_node, add_jacobian!, across_difference, evaluate_through_source!, stamp_internal_flow!,
    stamp_across_difference!

const Rot = MechanicalRotational
const Tr = MechanicalTranslational

# 모드: 0 자유 (q = 0), 1 위 접촉 (v_rel = 0), −1 아래 접촉, 2 충격량 시험 (q = 1, 되맞춤 계산에서만 쓴다).
# 상태 x = R − C의 상대 위치, 내부 미지수 q = R → C 흐름.
struct ImpactStopP{D} <: Component
    upper::Float64
    lower::Float64
    restitution::Float64
    velocity_tolerance::Float64
    force_tolerance::Float64
    x0::Float64
end
const PROBE_MODE = 2
port_domains(::ImpactStopP{D}) where {D} = (D, D)
component_states(::ImpactStopP) = 1
component_internals(::ImpactStopP) = 1
component_guards(::ImpactStopP) = 2
guard_directions(::ImpactStopP) = (1, 1)
initial_states(c::ImpactStopP) = [c.x0]
# 모드 전환은 apply_event!의 되맞춤에서만 한다. 모드 맞추기 경로에서는 바꾸지 않는다.
next_mode(::ImpactStopP, mode, guard) = mode
function evaluate!(F, J, c::ImpactStopP, view, p, mode)
    q = internal(p, view, 1)
    row = view.internals[1]
    evaluate_through_source!(F, view, q)
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    if mode == 0
        add_equation!(F, view, 1, q)
        add_jacobian!(J, row, row, 1.0)
    elseif mode == PROBE_MODE
        add_equation!(F, view, 1, q - 1.0)
        add_jacobian!(J, row, row, 1.0)
    else
        add_equation!(F, view, 1, across_difference(p, view))
        stamp_across_difference!(J, view, 1, 1, 2)
    end
    return nothing
end
function state_derivatives!(dx, c::ImpactStopP, view, p, mode)
    dx[view.states[1]] = across_difference(p, view)
    return nothing
end
function guards!(g, c::ImpactStopP, view, p, mode)
    x = state(p, view, 1)
    q = internal(p, view, 1)
    values = mode == 0 ? (x - c.upper, c.lower - x) : mode == 1 ? (-q - c.force_tolerance, -1.0) :
        (q - c.force_tolerance, -1.0)
    g[view.guards[1]] = values[1]
    g[view.guards[2]] = values[2]
    return nothing
end

inertial(component) = component isa Mass || component isa Inertia

function network_velocity_and_flow(work, block, owner, x, u, t)
    NuriNetwork.solve_network!(work, block, x, u, t)
    view = block.views[owner]
    point = NetworkPoint(work.z, x, u, t)
    return across_difference(point, view), internal(point, view, 1)
end

function state_rates(work, block, x, u, t)
    dx = zeros(length(x))
    NuriSystem.simulation_derivatives!(dx, block, x, u, t, work, nothing)
    return dx
end

# 충격량 P를 R → C로 주었을 때의 상태 변화 S (단위 흐름에서의 ẋ 변화)를 구하고, 상대 속도가 target이 되게 x를 바꾼다.
function impulse_reset!(x, work, block, owner, u, t, target)
    work.modes[owner] = 0
    v_before, _ = network_velocity_and_flow(work, block, owner, x, u, t)
    free_rates = state_rates(work, block, x, u, t)
    work.modes[owner] = PROBE_MODE
    probe_rates = state_rates(work, block, x, u, t)
    work.modes[owner] = 0
    S = probe_rates .- free_rates
    # 관성 상태 밖의 상태가 충격량에 반응하면 지원하지 않는다.
    for (i, view) in enumerate(block.views)
        if !inertial(block.components[i])
            for s in view.states
                if abs(S[s]) > 1e-12 * maximum(abs, S)
                    throw(ArgumentError("impact impulse would change non-inertial states"))
                end
            end
        end
    end
    shifted = x .+ S
    v_unit, _ = network_velocity_and_flow(work, block, owner, shifted, u, t)
    slope = v_unit - v_before
    if slope == 0
        throw(ArgumentError("hard stop impact needs inertia at its ports"))
    end
    P = (target - v_before) / slope
    x .+= P .* S
    return nothing
end

function NuriSystem.apply_event!(x, block::NetworkBlock, u, t, index, work::NuriNetwork.NetworkWorkspace)
    owner = block.owners[index]
    component = block.components[owner]
    if !(component isa ImpactStopP)
        return invoke(NuriSystem.apply_event!, Tuple{Any, NetworkBlock, Any, Any, Any,
            Union{NuriNetwork.NetworkWorkspace, NuriNetwork.SparseNetworkWorkspace}}, x, block, u, t, index, work)
    end
    view = block.views[owner]
    guard = index - first(view.guards) + 1
    mode = work.modes[owner]
    v_rel, q = network_velocity_and_flow(work, block, owner, x, u, t)
    state_index = view.states[1]
    if mode == 0
        bound = guard == 1 ? component.upper : component.lower
        # 상대 위치를 경계에 맞춰 같은 사건이 다시 잡히지 않게 한다 (자기 상태만 바꾼다).
        x[state_index] = bound
        moving_in = guard == 1 ? v_rel > component.velocity_tolerance : v_rel < -component.velocity_tolerance
        if moving_in
            impulse_reset!(x, work, block, owner, u, t, -component.restitution * v_rel)
            new_mode = 0
        else
            impulse_reset!(x, work, block, owner, u, t, 0.0)
            new_mode = guard == 1 ? 1 : -1
        end
    else
        target = mode == 1 ? -component.velocity_tolerance : component.velocity_tolerance
        impulse_reset!(x, work, block, owner, u, t, target)
        new_mode = 0
    end
    work.modes[owner] = new_mode
    work.frozen[owner] = true
    work.cached = false
    return nothing
end

function build(name)
    net = PhysicalNetwork()
    source_block = nothing
    if name == "I1"
        add_component!(net, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(net, "m", Mass(; mass_kg=1.0), "a")
        add_component!(net, "stop", ImpactStopP{Tr}(0.1, -0.1, 0.7, 0.001, 0.001, 0.0), "a", "ground")
        add_component!(net, "src", ControlledForceSource(), "a", "ground")
        source_block = SineWave(; amplitude=2.0, frequency_Hz=1 / 16, phase_rad=pi / 2)
    elseif name == "I2"
        add_component!(net, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(net, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(net, "ma", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(net, "mb", Mass(; mass_kg=0.5), "b")
        add_component!(net, "stop", ImpactStopP{Tr}(0.1, -0.1, 0.5, 0.001, 0.001, 0.0), "a", "ground")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=100.0), "a", "b")
    elseif name == "I3"
        add_component!(net, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "sensC", RotationalMotionSensor(), "c", "ground")
        add_component!(net, "Ja", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=2.0), "a")
        add_component!(net, "Jc", Inertia(; inertia_kg_m2=0.02, initial_velocity_rad_s=1.0), "c")
        add_component!(net, "stop", ImpactStopP{Rot}(0.1, -0.1, 0.5, 0.1, 0.001, 0.0), "a", "ground")
        add_component!(net, "gear", GearBox(; ratio=2), "a", "c")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        source_block = SineWave(; amplitude=0.005, bias=-0.01, frequency_Hz=1.0)
    else
        add_component!(net, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(net, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(net, "sensR", TranslationalMotionSensor(), "a", "b")
        add_component!(net, "ma", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(net, "mb", Mass(; mass_kg=2.0), "b")
        add_component!(net, "stop", ImpactStopP{Tr}(0.1, -0.1, 0.6, 0.001, 0.001, 0.0), "a", "b")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=20.0), "b", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    if source_block !== nothing
        add_block!(system, "src", source_block)
        connect!(system, ("src", 1), ("net", 1))
    end
    return system
end

const STOP_S = Dict("I1" => 6.0, "I2" => 3.0, "I3" => 7.0, "I4" => 3.0)
const OUTPUT_ROWS = Dict("I1" => [1, 2], "I2" => [1, 2, 3], "I3" => [1, 2, 3], "I4" => [1, 3, 6])

read_csv(path) = reduce(hcat, [parse.(Float64, split(line, ","))[2:end] for line in readlines(path)[2:end]])
relative_errors(outputs, reference) =
    [maximum(abs.(outputs[k, :] .- reference[k, :])) / maximum(abs, reference[k, :]) for k in axes(reference, 1)]
model_outputs(result, name) = result.outputs["net"][OUTPUT_ROWS[name], :]

function main()
    data = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
    for name in ("I1", "I2", "I3", "I4")
        reference = read_csv(joinpath(data, "impact_reference_$name.csv"))
        simscape = read_csv(joinpath(data, "simscape_impact_$name.csv"))
        @printf("%s Simscape vs 기준해 %.2e\n", name, maximum(relative_errors(simscape, reference)))
        for (label, kind) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-8, 1e-10)
                method = kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = nothing
                seconds = @elapsed result = simulate(build(name), method; t_end=STOP_S[name], n_steps=100)
                outputs = model_outputs(result, name)
                @printf("%s %-6s rtol %.0e 기준해 %.1e  Simscape %.1e  사건 %d  %.3f s\n", name, label, rtol,
                    maximum(relative_errors(outputs, reference)), maximum(relative_errors(outputs, simscape)),
                    length(result.events), seconds)
            end
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main()
end
