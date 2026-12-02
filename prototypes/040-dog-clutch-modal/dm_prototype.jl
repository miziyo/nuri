# 시제품 040: Dog Clutch "Dynamic modal" (conserving). 법칙은 notes.md.
# 포트 H (1), R (2) 회전, S (3) 직선. 상태 X [m] 하나. 내부 미지수 τ (잠김 토크), q (링 멈춤 반력) 둘. 출력 X.
# 모드 = rot + 3 (ring − 1). rot: 1 잠김 (Δω = 0), 2 풂 (τ = 0), 3 시험 (τ = −1).
# ring: 1 자유, 2 뒤 접촉 (v_S = 0), 3 앞 접촉 (v_S = 0), 4 막힘 (Δω > w), 5 막힘 (|Δω| ≤ w), 6 막힘 (Δω < −w),
#       7 되맞춤 자유 (q = 0), 8 되맞춤 시험 (q = 1). (명세 040과 같은 번호)
# 되맞춤 경로 (channel): 1 회전 잠김 (포트 1 − 2, 각운동량), 2 링 (포트 3 − 땅, 링 운동량, 상태 X 맞춤).
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_inputs, component_outputs, component_states, component_internals,
    initial_states, is_linear, evaluate!, state_derivatives!, component_outputs!, component_guards, guard_directions,
    guards!, next_mode, initial_mode, velocity_reset, reset_free_mode, reset_probe_mode, resets_while_settling
using NuriNetwork: across, input, state, internal, add_flow!, add_jacobian!, add_equation!, port_node,
    stamp_conductance!, stamp_internal_flow!, stamp_across_difference!, across_difference

# ---- 되맞춤 경로 패치 (패키지에서는 impulse_reset.jl과 component_interface.jl에 기본값 경로 1로 더한다) ----
@eval NuriNetwork begin
    reset_channel_velocity(component::Component, channel, view, point) = across_difference(point, view)
    reset_channel_state(component::Component, channel) = 1
    reset_free_mode(component::Component, mode, channel) = reset_free_mode(component, mode)
    reset_probe_mode(component::Component, mode, channel) = reset_probe_mode(component, mode)
    function impulse_reset!(x, block, u, t, work, owner, component, local_view, request)
        new_mode = request[1]
        target_velocity = request[2]
        snapped_position = request[3]
        channel = 1
        if length(request) >= 4
            channel = request[4]
        end
        old_mode = work.modes[owner]
        free_mode = reset_free_mode(component, old_mode, channel)
        reset_state = copy(x)
        if snapped_position !== nothing
            reset_state[local_view.states[reset_channel_state(component, channel)]] = snapped_position
        end
        final_mode = new_mode
        try
            work.modes[owner] = free_mode
            free_rates = zeros(length(reset_state))
            NuriSystem.simulation_derivatives!(free_rates, block, reset_state, u, t, work, nothing)
            velocity_before = reset_channel_velocity(component, channel, local_view, NetworkPoint(work.z, reset_state, u, t))
            work.modes[owner] = reset_probe_mode(component, old_mode, channel)
            probe_rates = zeros(length(reset_state))
            NuriSystem.simulation_derivatives!(probe_rates, block, reset_state, u, t, work, nothing)
            response = probe_rates .- free_rates
            check_impulse_response(block, response)
            work.modes[owner] = free_mode
            shifted_state = reset_state .+ response
            solve_network!(work, block, shifted_state, u, t)
            velocity_at_unit_impulse = reset_channel_velocity(component, channel, local_view, NetworkPoint(work.z, shifted_state, u, t))
            velocity_slope = velocity_at_unit_impulse - velocity_before
            if velocity_slope == 0
                throw(ArgumentError("impulse reset needs inertia at the component ports"))
            end
            impulse = (target_velocity - velocity_before) / velocity_slope
            reset_state .+= impulse .* response
            if resolves_after_reset(component)
                work.modes[owner] = new_mode
                solve_network!(work, block, reset_state, u, t)
                final_mode = mode_after_reset(component, old_mode, new_mode, local_view, NetworkPoint(work.z, reset_state, u, t))
            end
        finally
            work.modes[owner] = old_mode
            work.cached = false
        end
        copyto!(x, reset_state)
        work.modes[owner] = final_mode
        work.frozen[owner] = true
        return nothing
    end
end
import NuriNetwork: reset_channel_velocity, reset_channel_state

const ROT_LOCKED = 1
const ROT_FREE = 2
const ROT_PROBE = 3
const RING_FREE = 1
const RING_BACK = 2
const RING_FRONT = 3
const RING_BLOCKED = 4
const RING_BLOCKED_SLOW = 5      # 막힘이고 |Δω| ≤ w (u < gap + ov라 아직 결합 못 함)
const RING_BLOCKED_NEGATIVE = 6  # 막힘이고 Δω < −w (RING_BLOCKED는 Δω > w)
const RING_RESET_FREE = 7
const RING_RESET_PROBE = 8
is_blocked(ring) = ring == RING_BLOCKED || ring == RING_BLOCKED_SLOW || ring == RING_BLOCKED_NEGATIVE

modal_mode(rot, ring) = rot + 3 * (ring - 1)
modal_parts(mode) = (mod(mode - 1, 3) + 1, div(mode - 1, 3) + 1)

struct DogModalP <: Component
    threshold::Float64      # w [rad/s]
    gap::Float64
    height::Float64
    overlap::Float64
    back_stop::Bool
    engaged_viscous::Float64
    disengaged_viscous::Float64
    velocity_tolerance::Float64
    force_tolerance::Float64
    direction::Float64
    block_stiffness::Float64
    block_damping::Float64
    init_position::Float64
end
DogModalP(; threshold=5 * 2pi / 60, gap=0.003, height=0.01, overlap=0.003, back_stop=true, engaged_viscous=100.0,
        disengaged_viscous=50.0, velocity_tolerance=0.1, force_tolerance=0.001, direction=1.0, block_stiffness=1e7,
        block_damping=300.0, init_position=0.0) =
    DogModalP(threshold, gap, height, overlap, back_stop, engaged_viscous, disengaged_viscous, velocity_tolerance,
        force_tolerance, direction, block_stiffness, block_damping, init_position)

port_domains(::DogModalP) = (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
component_inputs(::DogModalP) = 0
component_outputs(::DogModalP) = 1
component_states(::DogModalP) = 1
component_internals(::DogModalP) = 2
initial_states(c::DogModalP) = [c.init_position]
is_linear(::DogModalP) = true
component_guards(::DogModalP) = 7
guard_directions(::DogModalP) = (1, 1, 1, 1, 1, 1, 1)
resets_while_settling(::DogModalP) = true
function initial_mode(c::DogModalP)
    if c.back_stop && c.direction * c.init_position <= 0
        return modal_mode(ROT_FREE, RING_BACK)
    end
    return modal_mode(ROT_FREE, RING_FREE)
end

reset_channel_velocity(::DogModalP, channel, view, point) = channel == 1 ? across_difference(point, view) : across(point, view, 3)
reset_channel_state(::DogModalP, channel) = 1
function reset_free_mode(::DogModalP, mode, channel)
    rot, ring = modal_parts(mode)
    return channel == 1 ? modal_mode(ROT_FREE, ring) : modal_mode(rot, RING_RESET_FREE)
end
function reset_probe_mode(::DogModalP, mode, channel)
    rot, ring = modal_parts(mode)
    return channel == 1 ? modal_mode(ROT_PROBE, ring) : modal_mode(rot, RING_RESET_PROBE)
end
reset_free_mode(c::DogModalP, mode) = reset_free_mode(c, mode, 1)
reset_probe_mode(c::DogModalP, mode) = reset_probe_mode(c, mode, 1)

coupling(c::DogModalP, view, point) = c.direction * state(point, view, 1)

function evaluate!(F, J, c::DogModalP, view, point, mode)
    rot, ring = modal_parts(mode)
    # 회전: H에 −τ, R에 +τ (DogClutch와 같다).
    torque = internal(point, view, 1)
    add_flow!(F, view, 1, -torque)
    add_flow!(F, view, 2, torque)
    stamp_internal_flow!(J, view, 1, 2, 1, -1.0)
    row1 = view.internals[1]
    if rot == ROT_LOCKED
        add_equation!(F, view, 1, across_difference(point, view))
        stamp_across_difference!(J, view, 1, 1, 2)
    else
        target = rot == ROT_PROBE ? -1.0 : 0.0
        add_equation!(F, view, 1, torque - target)
        add_jacobian!(J, row1, row1, 1.0)
    end
    # 링: S 흐름 = dir F_u + q. F_u = b u' (+ 막힘 스프링).
    q = internal(point, view, 2)
    row2 = view.internals[2]
    node = port_node(view, 3)
    u = coupling(c, view, point)
    rate = c.direction * across(point, view, 3)
    viscous = rot == ROT_LOCKED ? c.engaged_viscous : c.disengaged_viscous
    if is_blocked(ring)
        viscous = 0.0   # 막힘에서는 링 점성이 없고 막힘 스프링·감쇠만 있다 (시험 Q6 맞춤)
    end
    force = viscous * rate
    slope = viscous
    if is_blocked(ring)
        force += c.block_stiffness * (u - c.gap - c.overlap) + c.block_damping * rate
        slope += c.block_damping
    end
    add_flow!(F, view, 3, c.direction * force + q)
    add_jacobian!(J, node, node, slope)
    add_jacobian!(J, node, row2, 1.0)
    if ring == RING_BACK || ring == RING_FRONT
        add_equation!(F, view, 2, across(point, view, 3))
        add_jacobian!(J, row2, node, 1.0)
    else
        target = ring == RING_RESET_PROBE ? 1.0 : 0.0
        add_equation!(F, view, 2, q - target)
        add_jacobian!(J, row2, row2, 1.0)
    end
    return nothing
end

state_derivatives!(dx, ::DogModalP, view, point, mode) = (dx[view.states[1]] = across(point, view, 3); nothing)
component_outputs!(y, ::DogModalP, view, point, mode) = (y[view.outputs[1]] = state(point, view, 1); nothing)

can_engage(c::DogModalP, view, point) = abs(across_difference(point, view)) <= c.threshold

function guards!(g, c::DogModalP, view, point, mode)
    rot, ring = modal_parts(mode)
    for k in 1:7
        g[view.guards[k]] = -1.0
    end
    u = coupling(c, view, point)
    slip = across_difference(point, view)
    q = internal(point, view, 2)
    engaged = rot == ROT_LOCKED
    if ring == RING_FREE && !engaged
        g[view.guards[1]] = u - c.gap - c.overlap
        if c.back_stop
            g[view.guards[2]] = -u
        end
    elseif ring == RING_FREE && engaged
        g[view.guards[2]] = u - c.gap - c.height
        g[view.guards[7]] = c.gap - u
    elseif ring == RING_BACK
        # 뒤 접촉: 링을 밀어내는 반력이 문턱을 넘으면 떠난다 (부호는 시험 S4로 정한다).
        g[view.guards[3]] = c.direction * q * CONTACT_SIGN[] - c.force_tolerance
    elseif ring == RING_FRONT
        g[view.guards[3]] = -c.direction * q * CONTACT_SIGN[] - c.force_tolerance
        g[view.guards[7]] = c.gap - u
    elseif is_blocked(ring)
        # 막힘에서 결합: |Δω| ≤ w이고 u ≥ gap + ov (둘 다). MD3: u = 5.8 mm에서 속도 차가 띠 안이어도 Simscape는 막힘에 남는다.
        # 속도 띠의 쪽 (Δω > w, 띠 안, Δω < −w)을 모드에 두어 위치 감시는 띠 안에서만 쓴다 (빈 사건을 막는다).
        g[view.guards[4]] = c.gap - u
        if ring == RING_BLOCKED
            g[view.guards[5]] = c.threshold - slip
        elseif ring == RING_BLOCKED_NEGATIVE
            g[view.guards[6]] = c.threshold + slip
        else
            g[view.guards[1]] = u - c.gap - c.overlap
            g[view.guards[5]] = slip - c.threshold
            g[view.guards[6]] = -slip - c.threshold
        end
    end
    return nothing
end
const CONTACT_SIGN = Ref(1.0)

function velocity_reset(c::DogModalP, mode, guard, view, point)
    rot, ring = modal_parts(mode)
    engaged = rot == ROT_LOCKED
    if ring == RING_FREE && !engaged && guard == 1 && can_engage(c, view, point)
        return (modal_mode(ROT_LOCKED, RING_FREE), 0.0, nothing, 1)
    elseif (ring == RING_BLOCKED || ring == RING_BLOCKED_NEGATIVE) && (guard == 5 || guard == 6) && coupling(c, view, point) >= c.gap + c.overlap
        return (modal_mode(ROT_LOCKED, RING_FREE), 0.0, nothing, 1)
    elseif ring == RING_BLOCKED_SLOW && guard == 1
        return (modal_mode(ROT_LOCKED, RING_FREE), 0.0, nothing, 1)
    end
    # 링 멈춤 충돌은 멈춤 쪽으로 움직일 때만이다. 접촉 중 반올림으로 X가 경계를 1e-19만큼 넘으면 떠난 직후
    # 감시 2가 이미 양수라 다시 접촉으로 들어간다 (시험 N6, τ_H −1). 떠날 때 위치도 경계에 맞춘다.
    rate = c.direction * across(point, view, 3)
    if ring == RING_FREE && !engaged && guard == 2 && rate < 0
        return (modal_mode(rot, RING_BACK), 0.0, 0.0, 2)
    elseif ring == RING_FREE && engaged && guard == 2 && rate > 0
        return (modal_mode(rot, RING_FRONT), 0.0, c.direction * (c.gap + c.height), 2)
    elseif ring == RING_BACK && guard == 3
        return (modal_mode(rot, RING_FREE), c.direction * c.velocity_tolerance, 0.0, 2)
    elseif ring == RING_FRONT && guard == 3
        return (modal_mode(rot, RING_FREE), -c.direction * c.velocity_tolerance, c.direction * (c.gap + c.height), 2)
    end
    return nothing
end

function next_mode(c::DogModalP, mode, guard, view, point)
    rot, ring = modal_parts(mode)
    slip = across_difference(point, view)
    if ring == RING_FREE && rot != ROT_LOCKED && guard == 1
        # 결합 못 함 (속도 차 큼): 막힘. 속도 띠의 쪽을 정한다.
        return modal_mode(rot, slip > 0 ? RING_BLOCKED : RING_BLOCKED_NEGATIVE)
    elseif is_blocked(ring) && guard == 4
        return modal_mode(rot, RING_FREE)         # gap 아래: 풂
    elseif (ring == RING_BLOCKED || ring == RING_BLOCKED_NEGATIVE) && (guard == 5 || guard == 6)
        return modal_mode(rot, RING_BLOCKED_SLOW) # 띠 안으로 (u < gap + ov라 결합 못 함)
    elseif ring == RING_BLOCKED_SLOW && guard == 5
        return modal_mode(rot, RING_BLOCKED)
    elseif ring == RING_BLOCKED_SLOW && guard == 6
        return modal_mode(rot, RING_BLOCKED_NEGATIVE)
    elseif guard == 7
        return modal_mode(ROT_FREE, RING_FREE)    # 결합에서 gap 아래: 풂
    end
    return mode
end

# 시험 모델 (dm_probe*.m과 같다): JH — ts — 클러치 H, 클러치 R — JR, 토크 원천 (H), S: 질량, 힘 원천 (계단 둘), 센서.
function modal_probe(clutch; jh=0.01, wh=0.0, jr=0.02, wr=0.0, tau=0.0, mass=0.5, f1=0.0, f2=0.0, t2=1.0)
    net = PhysicalNetwork()
    add_component!(net, "jh", Inertia(; inertia_kg_m2=jh, initial_velocity_rad_s=wh), "a")
    add_component!(net, "jr", Inertia(; inertia_kg_m2=jr, initial_velocity_rad_s=wr), "b")
    add_component!(net, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(net, "ts", TorqueSensor(), "a", "h")
    add_component!(net, "dog", clutch, "h", "b", "s")
    add_component!(net, "m", Mass(; mass_kg=mass), "s")
    add_component!(net, "fs", ControlledForceSource(), "s", "ground")
    add_component!(net, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(net, "sr", RotationalMotionSensor(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    add_block!(system, "tau", Constant(tau))
    connect!(system, ("tau", 1), ("net", 1))
    add_block!(system, "f1", NuriSystem.Step(0.0, 0.0, f1; zero_crossing=true))
    add_block!(system, "f2", NuriSystem.Step(t2, 0.0, f2; zero_crossing=true))
    add_block!(system, "f", NuriSystem.Sum([1.0, 1.0]))
    connect!(system, ("f1", 1), ("f", 1))
    connect!(system, ("f2", 1), ("f", 2))
    connect!(system, ("f", 1), ("net", 2))
    return system
end

# Simscape 시험 (dm_probe1~3의 표와 같다).
const MODAL_CASES = Dict(
    "N1" => ((wh=0.0, tau=1.0, f1=50.0), (;), 0.3),
    "N2" => ((wh=1.0, f1=50.0), (;), 0.3),
    "N3" => ((wh=0.3, f1=50.0), (;), 0.3),
    "N4" => ((tau=1.0, f1=50.0, f2=-100.0, t2=0.1), (;), 0.3),
    "N6" => ((wh=1.0, tau=-1.0, f1=50.0), (;), 0.3),
    "Q1" => ((f1=50.0,), (;), 0.1),
    "Q2" => ((f1=5.0,), (;), 0.3),
    "Q3" => ((f1=-50.0,), (;), 0.1),
    "Q4" => ((f1=-50.0,), (init_position=0.005,), 0.1),
    "Q6" => ((wh=1.0, f1=50.0), (block_stiffness=1e4, block_damping=10.0), 0.1),
    "Q7" => ((wh=1.0, f1=50.0, f2=-100.0, t2=0.1), (block_stiffness=1e4, block_damping=10.0), 0.3),
    "S1" => ((wh=1.0, f1=50.0, f2=-1050.0, t2=0.1), (;), 0.2),
    "S2" => ((wh=1.0, f1=50.0, f2=-150.0, t2=0.3), (block_stiffness=1e4,), 0.5),
    "S3" => ((wh=1.0, f1=50.0, f2=-60.0, t2=0.3), (block_stiffness=1e4,), 0.5),
    "S4" => ((f1=-50.0, f2=100.0, t2=0.05), (;), 0.1),
    "S5" => ((wh=0.3, f1=50.0, f2=-100.0, t2=0.1), (;), 0.2),
    "S6" => ((wh=0.3, tau=0.01, f1=50.0, f2=-100.0, t2=0.1), (;), 0.2),
)

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ENV["DM_BB"]
    CONTACT_SIGN[] = parse(Float64, get(ENV, "CONTACT_SIGN", "1"))
    names = isempty(ARGS) ? sort(collect(keys(MODAL_CASES))) : ARGS
    for name in names
        probe, extra, t_end = MODAL_CASES[name]
        m = reduce(hcat, [parse.(Float64, split(l, ",")) for l in readlines(joinpath(folder, "dm_$name.csv"))])
        line = @sprintf("%-3s", name)
        for (label, method) in (("DP", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)),
                ("BDF", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)))
            try
                r = simulate(modal_probe(DogModalP(; extra...); probe...), method; t_end, n_steps=size(m, 2) - 1)
                y = r.outputs["net"]   # 행: T, X, ω_H, θ_H, ω_R, θ_R
                times = [e.time_s for e in r.events]
                keep = [all(abs(t - e) > 1e-9 for e in times) for t in m[1, :]]
                dT = maximum(abs.(m[2, keep] .- y[1, keep]))
                dX = maximum(abs.(m[3, keep] .- y[2, keep]))
                dW = max(maximum(abs.(m[4, keep] .- y[3, keep])), maximum(abs.(m[5, keep] .- y[5, keep])))
                line *= @sprintf("  %s T %.1e X %.1e ω %.1e 사건 %d", label, dT, dX, dW, length(r.events))
            catch e
                line *= "  $label 오류 " * sprint(showerror, e)[1:min(end, 100)]
            end
        end
        println(line)
    end
end
