# 시제품 032: Simscape Driveline Fundamental Friction Clutch (검은 상자 시험으로 얻은 mode chart)를 017b 부품
# 인터페이스로 짧게 구현한다. 잠김은 미끄럼 속도 S = ω_F − ω_B가 0을 지날 때 031의 충격량 되맞춤 (목표 0)으로
# 들어가고, 되맞춤 뒤 잠긴 모드의 전달 토크가 한계 밖이면 바로 반대쪽 미끄럼으로 나간다 (Simscape의 Wait 상태).
# 사용 (저장소 최상위): julia --project=. prototypes/032-clutch/clutch_prototype.jl
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
import NuriODE
using Printf
import NuriNetwork: port_domains, component_states, component_internals, component_inputs, component_outputs,
    component_guards, guard_directions, initial_mode, next_mode, guards!, evaluate!, state_derivatives!,
    component_outputs!, settled_mode, velocity_reset, reset_free_mode, reset_probe_mode, is_linear, initial_states
using NuriNetwork: port_node, add_jacobian!, across_difference, evaluate_through_source!, stamp_internal_flow!,
    stamp_across_difference!, add_equation!, internal, input, stamp_conductance!, state, across

const Rot = MechanicalRotational
const Tr = MechanicalTranslational

# 모드: 1 정방향 미끄럼 (τ = tK), −1 역방향 (τ = −tK), 0 잠김 (S = 0), 2 자유 (τ = 0: 시작과 되맞춤),
# 3 시험 (R → C 흐름 1: 되맞춤 계산에서만). τ는 Simscape의 전달 토크 (B에 작용), R → C 흐름은 −τ다.
const FREE = 2
const PROBE = 3

# 토크 한계의 출처: :fundamental (입력 tK, tP, tM), :logic (입력 E, 즉시 또는 선형 맞물림),
# :loaded (입력 N, 마찰 계수와 유효 반지름).
struct ClutchP{D} <: Component
    source::Symbol
    unidirectional::Bool
    initial_locked::Bool
    kinetic::Float64        # logic: t_friction [N·m], loaded: μ_k
    static::Float64         # logic: t_locked [N·m], loaded: μ_s
    transition::Symbol      # logic: :instant, :linear 또는 :first_order
    time_constant::Float64  # logic :first_order: 맞물림 시간 상수 [s]
    radius::Float64         # loaded: 유효 반지름 [m] (직선은 1)
    threshold::Float64      # loaded: 문턱 힘 [N]
    viscous::Float64        # loaded: 점성 계수 [N·m/(rad/s)]
end
ClutchP{D}(source; unidirectional=false, initial_locked=false, kinetic=0.0, static=0.0, transition=:instant,
    time_constant=0.1, radius=1.0, threshold=0.0, viscous=0.0) where {D} =
    ClutchP{D}(source, unidirectional, initial_locked, kinetic, static, transition, time_constant, radius, threshold,
        viscous)

port_domains(::ClutchP{D}) where {D} = (D, D)
component_states(c::ClutchP) = c.transition == :first_order ? 1 : 0
initial_states(c::ClutchP) = c.transition == :first_order ? [c.initial_locked ? 1.0 : 0.0] : Float64[]
component_internals(::ClutchP) = 1
component_inputs(c::ClutchP) = c.source == :fundamental ? 3 : 1
component_outputs(c::ClutchP) = c.source == :fundamental ? 2 : 0
component_guards(::ClutchP) = 3
guard_directions(::ClutchP) = (1, 1, 0)
initial_mode(c::ClutchP) = c.initial_locked ? 0 : FREE
reset_free_mode(::ClutchP) = FREE
reset_probe_mode(::ClutchP) = PROBE
is_linear(::ClutchP) = true

# (tK, tP, tM) [N·m 또는 N]
function torque_limits(c::ClutchP, point, view)
    if c.source == :fundamental
        return input(point, view, 1), input(point, view, 2), input(point, view, 3)
    elseif c.source == :logic
        E = input(point, view, 1)
        if c.transition == :instant
            engagement = Float64(E >= 0.5)
        elseif c.transition == :linear
            engagement = min(max(E, 0.0), 1.0)
        else
            engagement = state(point, view, 1)
        end
        return c.kinetic * engagement, c.static * engagement, -c.static * engagement
    end
    N = input(point, view, 1)
    scale = N >= c.threshold ? (N - c.threshold) * c.radius : 0.0
    return c.kinetic * scale, c.static * scale, -c.static * scale
end

slip(point, view) = -across_difference(point, view)

function evaluate!(F, J, c::ClutchP, view, p, mode)
    tau = internal(p, view, 1)
    row = view.internals[1]
    # R → C 흐름 = −τ + 점성 b (e_R − e_C)
    evaluate_through_source!(F, view, -tau + c.viscous * across_difference(p, view))
    stamp_internal_flow!(J, view, 1, 2, 1, -1.0)
    if c.viscous != 0
        stamp_conductance!(J, view, 1, 2, c.viscous)
    end
    if mode == 0
        add_equation!(F, view, 1, across_difference(p, view))
        stamp_across_difference!(J, view, 1, 1, 2)
        return nothing
    end
    kinetic, _, _ = torque_limits(c, p, view)
    target = mode == 1 ? kinetic : mode == -1 ? -kinetic : mode == PROBE ? -1.0 : 0.0
    add_equation!(F, view, 1, tau - target)
    add_jacobian!(J, row, row, 1.0)
    return nothing
end

function state_derivatives!(dx, c::ClutchP, view, p, mode)
    if c.transition == :first_order
        E = input(p, view, 1)
        dx[view.states[1]] = (Float64(E >= 0.5) - state(p, view, 1)) / c.time_constant
    end
    return nothing
end

function guards!(g, c::ClutchP, view, p, mode)
    values = (-1.0, -1.0, -1.0)
    if mode == 1
        values = (-slip(p, view), -1.0, -1.0)
    elseif mode == -1
        values = (slip(p, view), -1.0, -1.0)
    elseif mode == 0
        tau = internal(p, view, 1)
        _, upper, lower = torque_limits(c, p, view)
        values = (tau - upper, c.unidirectional ? -1.0 : lower - tau, -1.0)
    elseif mode == FREE
        values = (-1.0, -1.0, 1.0)
    end
    # 즉시 맞물림의 E = 0.5 교차는 한계를 불연속으로 바꾸므로 양방향 감시 함수로 적분기를 멈춘다 (모드는 그대로).
    if mode != FREE && c.source == :logic && c.transition == :instant
        values = (values[1], values[2], input(p, view, 1) - 0.5)
    end
    for k in 1:3
        g[view.guards[k]] = values[k]
    end
    return nothing
end

function next_mode(c::ClutchP, mode, guard)
    if mode == 0 && guard == 1
        return 1
    elseif mode == 0 && guard == 2
        return -1
    elseif abs(mode) == 1 && guard == 1
        return -mode
    end
    return mode
end

# 시작 모드: S의 부호로 미끄럼 방향을 고르고, S = 0이면 잠근다 (한계는 다음 정착 단계에서 검사한다).
function settled_mode(c::ClutchP, view, p, mode)
    if mode != FREE
        return mode
    end
    S = slip(p, view)
    # 반올림 수준의 미끄럼은 0으로 본다 (기어 비 등으로 같은 속도가 1e-17만큼 다를 수 있다).
    scale = max(abs(across(p, view, 1)), abs(across(p, view, 2)), 1.0)
    if abs(S) <= 1e-12 * scale
        return 0
    end
    if S > 0
        return 1
    elseif S < 0
        if c.unidirectional
            throw(ArgumentError("unidirectional clutch cannot start with negative slip"))
        end
        return -1
    end
    return 0
end

function velocity_reset(c::ClutchP, mode, guard, view, point)
    if abs(mode) == 1 && guard == 1
        return (0, 0.0, nothing)
    end
    return nothing
end

# 되맞춤 뒤 잠긴 모드에서 푼 전달 토크로 잠김을 확정하거나 반대쪽 미끄럼으로 보낸다.
function mode_after_reset(c::ClutchP, old_mode, new_mode, view, point)
    if new_mode != 0
        return new_mode
    end
    tau = internal(point, view, 1)
    kinetic, upper, lower = torque_limits(c, point, view)
    if tau > upper
        return 1
    elseif c.unidirectional
        return 0
    elseif tau < lower
        return -1
    elseif kinetic <= 0
        return -old_mode
    end
    return 0
end

function component_outputs!(y, c::ClutchP, view, p, mode)
    if c.source != :fundamental
        return nothing
    end
    y[view.outputs[1]] = slip(p, view)
    y[view.outputs[2]] = abs(mode) == 1 ? mode : 0
    return nothing
end


const LOCK_MARGINS = Float64[]

function NuriSystem.apply_event!(x, block::NetworkBlock, u, t, index, work::Union{NuriNetwork.NetworkWorkspace,
        NuriNetwork.SparseNetworkWorkspace})
    owner = block.owners[index]
    component = block.components[owner]
    if !(component isa ClutchP)
        return invoke(NuriSystem.apply_event!, Tuple{Any, NetworkBlock, Any, Any, Any,
            Union{NuriNetwork.NetworkWorkspace, NuriNetwork.SparseNetworkWorkspace}}, x, block, u, t, index, work)
    end
    view = block.views[owner]
    guard = index - first(view.guards) + 1
    old_mode = work.modes[owner]
    NuriNetwork.solve_network!(work, block, x, u, t)
    point = NetworkPoint(work.z, x, u, t)
    request = velocity_reset(component, old_mode, guard, view, point)
    if request === nothing
        new_mode = next_mode(component, old_mode, guard)
        work.modes[owner] = new_mode
        work.frozen[owner] = true
        work.cached = false
        return nothing
    end
    NuriNetwork.impulse_reset!(x, block, u, t, work, owner, component, view, request)
    NuriNetwork.solve_network!(work, block, x, u, t)
    point = NetworkPoint(work.z, x, u, t)
    tau = internal(point, view, 1)
    _, upper, lower = torque_limits(component, point, view)
    push!(LOCK_MARGINS, min(upper - tau, component.unidirectional ? Inf : tau - lower))
    work.modes[owner] = mode_after_reset(component, old_mode, work.modes[owner], view, point)
    work.cached = false
    return nothing
end
