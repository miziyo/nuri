# 시제품 030: Simscape Foundation 마찰 (Translational, Rotational Friction)과 Hard Stop (smooth, full undamped,
# full damped)을 017b 부품 인터페이스로 짧게 구현하고, 모델 F1, F2, H1, H2, H3을 BigFloat 기준해 (reference.jl)와
# Simscape CSV에 비교한다.
# 사용 (저장소 최상위): julia --project=. prototypes/030-friction-stop/friction_stop_prototype.jl
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_states, component_guards, guard_directions, initial_states, initial_mode,
    next_mode, guards!, evaluate!, state_derivatives!, is_linear
using NuriNetwork: port_node, add_jacobian!, across_difference, evaluate_through_source!, stamp_conductance!,
    evaluate_dissipator!

const Rot = MechanicalRotational
const Tr = MechanicalTranslational

# 마찰: 흐름 f (R → C) = c_v v + s (v/v_s) exp(−(v/v_s)²) + F_C tanh(v/v_C), v = e_R − e_C.
struct FrictionP{D} <: Component
    breakaway::Float64
    breakaway_velocity::Float64
    coulomb::Float64
    viscous::Float64
end
port_domains(::FrictionP{D}) where {D} = (D, D)
is_linear(::FrictionP) = false
function friction_force(c::FrictionP, v)
    static_scale = sqrt(2 * exp(1)) * (c.breakaway - c.coulomb)
    static_threshold = sqrt(2) * c.breakaway_velocity
    coulomb_threshold = c.breakaway_velocity / 10
    ratio = v / static_threshold
    force = c.viscous * v + static_scale * ratio * exp(-ratio^2) + c.coulomb * tanh(v / coulomb_threshold)
    slope = c.viscous + static_scale / static_threshold * (1 - 2 * ratio^2) * exp(-ratio^2) +
        c.coulomb / coulomb_threshold * (1 - tanh(v / coulomb_threshold)^2)
    return force, slope
end
function evaluate!(F, J, c::FrictionP, view, p, mode)
    force, slope = friction_force(c, across_difference(p, view))
    evaluate_through_source!(F, view, force)
    stamp_conductance!(J, view, 1, 2, slope)
    return nothing
end

# Hard Stop: 상태 x (R − C의 상대 위치), 흐름 f (R → C). 모드와 감시 함수는 reference.jl과 같다.
struct HardStopP{D} <: Component
    model::Symbol
    upper::Float64
    lower::Float64
    k_up::Float64
    k_low::Float64
    D_up::Float64
    D_low::Float64
    transition::Float64
    x0::Float64
end
port_domains(::HardStopP{D}) where {D} = (D, D)
component_states(::HardStopP) = 1
initial_states(c::HardStopP) = [c.x0]
component_guards(c::HardStopP) = c.model == :smooth ? 3 : 2
guard_directions(c::HardStopP) = c.model == :smooth ? (1, 1, 1) : (1, 1)
is_linear(c::HardStopP) = c.model != :smooth
function initial_mode(c::HardStopP)
    if c.x0 >= c.upper
        return c.model == :smooth && c.x0 >= c.upper + c.transition ? 3 : 1
    elseif c.x0 > c.lower
        return 0
    end
    return c.model == :smooth && c.x0 <= c.lower - c.transition ? -3 : -1
end
blend(d) = 3 * d^2 - 2 * d^3
# 모드별 G, 상쇄 (f = 상쇄 + G v).
function stop_law(c::HardStopP, x, mode)
    if mode == 0
        return 0.0, 0.0
    end
    if c.model == :smooth
        if mode == 1
            b = blend((x - c.upper) / c.transition)
            return b * c.D_up, b * c.k_up * (x - c.upper)
        elseif mode == 3
            return c.D_up, c.k_up * (x - c.upper)
        elseif mode == -1
            b = blend((c.lower - x) / c.transition)
            return b * c.D_low, b * c.k_low * (x - c.lower)
        elseif mode == -3
            return c.D_low, c.k_low * (x - c.lower)
        end
        return 0.0, 0.0
    elseif c.model == :full_damped
        return mode == 1 ? (c.D_up, c.k_up * (x - c.upper)) : (c.D_low, c.k_low * (x - c.lower))
    end
    mode == 1 && return c.D_up, c.k_up * (x - c.upper)
    mode == 2 && return 0.0, c.k_up * (x - c.upper)
    mode == -1 && return c.D_low, c.k_low * (x - c.lower)
    return 0.0, c.k_low * (x - c.lower)
end
function evaluate!(F, J, c::HardStopP, view, p, mode)
    conductance, offset = stop_law(c, state(p, view, 1), mode)
    evaluate_dissipator!(F, J, view, p, conductance, offset)
    return nothing
end
function state_derivatives!(dx, c::HardStopP, view, p, mode)
    dx[view.states[1]] = across_difference(p, view)
    return nothing
end
function guards!(g, c::HardStopP, view, p, mode)
    x = state(p, view, 1)
    v = across_difference(p, view)
    upper = c.k_up * (x - c.upper) + c.D_up * v
    lower = c.k_low * (x - c.lower) + c.D_low * v
    values = (-1.0, -1.0, -1.0)
    if mode == 0
        values = (x - c.upper, c.lower - x, -1.0)
    elseif c.model == :smooth
        top = c.upper + c.transition
        bottom = c.lower - c.transition
        values = mode == 1 ? (c.upper - x, x - top, -upper) :
            mode == 2 ? (c.upper - x, x - top, upper) :
            mode == 3 ? (top - x, -1.0, -upper) :
            mode == 4 ? (top - x, -1.0, upper) :
            mode == -1 ? (x - c.lower, bottom - x, lower) :
            mode == -2 ? (x - c.lower, bottom - x, -lower) :
            mode == -3 ? (x - bottom, -1.0, lower) : (x - bottom, -1.0, -lower)
    elseif c.model == :full_damped
        values = mode == 1 ? (c.upper - x, -1.0, -1.0) : (x - c.lower, -1.0, -1.0)
    else
        values = mode == 1 ? (c.upper - x, -v, -1.0) : mode == 2 ? (c.upper - x, v, -1.0) :
            mode == -1 ? (x - c.lower, v, -1.0) : (x - c.lower, -v, -1.0)
    end
    for k in eachindex(view.guards)
        g[view.guards[k]] = values[k]
    end
    return nothing
end
const SMOOTH_NEXT = Dict(
    (0, 1) => 1, (0, 2) => -1,
    (1, 1) => 0, (1, 2) => 3, (1, 3) => 2, (2, 1) => 0, (2, 2) => 4, (2, 3) => 1,
    (3, 1) => 1, (3, 3) => 4, (4, 1) => 2, (4, 3) => 3,
    (-1, 1) => 0, (-1, 2) => -3, (-1, 3) => -2, (-2, 1) => 0, (-2, 2) => -4, (-2, 3) => -1,
    (-3, 1) => -1, (-3, 3) => -4, (-4, 1) => -2, (-4, 3) => -3)
function next_mode(c::HardStopP, mode, guard)
    if c.model == :smooth
        return SMOOTH_NEXT[(mode, guard)]
    elseif mode == 0
        return guard == 1 ? 1 : -1
    elseif c.model == :full_damped || guard == 1
        return 0
    end
    return Dict(1 => 2, 2 => 1, -1 => -2, -2 => -1)[mode]
end

function build(name)
    net = PhysicalNetwork()
    source_block = nothing
    if name == "F1"
        add_component!(net, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(net, "m", Mass(; mass_kg=1.0), "a")
        add_component!(net, "friction", FrictionP{Tr}(25.0, 0.1, 20.0, 100.0), "a", "ground")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=20.0), "a", "ground")
        add_component!(net, "src", ControlledForceSource(), "a", "ground")
        source_block = SineWave(; amplitude=30.0, frequency_Hz=0.5)
    elseif name == "F2"
        add_component!(net, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.01), "a")
        add_component!(net, "friction", FrictionP{Rot}(0.05, 0.1, 0.04, 0.001), "a", "ground")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=0.05), "a", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        source_block = SineWave(; amplitude=0.06, frequency_Hz=0.5)
    elseif name == "H1"
        add_component!(net, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(net, "m", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(net, "stop", HardStopP{Tr}(:smooth, 0.1, -0.1, 1e6, 1e6, 150.0, 150.0, 1e-4, 0.0), "a", "ground")
    elseif name == "H2"
        add_component!(net, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=2.0), "a")
        add_component!(net, "stop", HardStopP{Rot}(:full_undamped, 0.1, -0.1, 100.0, 100.0, 0.01, 0.01, 0.0, 0.0),
            "a", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        source_block = SineWave(; amplitude=0.02, frequency_Hz=1.0)
    else
        add_component!(net, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(net, "m", Mass(; mass_kg=1.0), "a")
        add_component!(net, "stop", HardStopP{Tr}(:full_damped, 0.1, -0.1, 1e4, 1e4, 50.0, 50.0, 0.0, 0.0), "a", "ground")
        add_component!(net, "d", TranslationalDamper(; damping_N_s_m=1.0), "a", "ground")
        add_component!(net, "src", ControlledForceSource(), "a", "ground")
        source_block = SineWave(; amplitude=15.0, frequency_Hz=0.5)
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    if source_block !== nothing
        add_block!(system, "src", source_block)
        connect!(system, ("src", 1), ("net", 1))
    end
    return system
end

const STOP_S = Dict("F1" => 4.0, "F2" => 4.0, "H1" => 1.0, "H2" => 2.0, "H3" => 4.0)

function read_csv(path)
    rows = [parse.(Float64, split(line, ",")) for line in readlines(path)[2:end]]
    return reduce(hcat, [row[2:3] for row in rows])
end

relative_errors(outputs, reference) =
    [maximum(abs.(outputs[k, :] .- reference[k, :])) / maximum(abs, reference[k, :]) for k in 1:2]

function main()
    data = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
    for name in ("F1", "F2", "H1", "H2", "H3")
        reference = read_csv(joinpath(data, "friction_stop_reference_$name.csv"))
        simscape = read_csv(joinpath(data, "simscape_friction_stop_$name.csv"))
        @printf("%s Simscape vs 기준해 %s\n", name, join([@sprintf("%.2e", e) for e in relative_errors(simscape, reference)], " "))
        for (label, kind) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-8, 1e-10)
                method = kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = nothing
                seconds = @elapsed result = simulate(build(name), method; t_end=STOP_S[name], n_steps=100)
                outputs = result.outputs["net"]
                @printf("%s %-6s rtol %.0e 기준해 %s  Simscape %s  사건 %d  %.3f s\n", name, label, rtol,
                    join([@sprintf("%.1e", e) for e in relative_errors(outputs, reference)], " "),
                    join([@sprintf("%.1e", e) for e in relative_errors(outputs, simscape)], " "),
                    length(result.events), seconds)
            end
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main()
end
