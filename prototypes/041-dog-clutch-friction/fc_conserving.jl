# 시제품 041 conserving: Dog Clutch "Friction clutch approximation", 직선 보존 포트 S. 법칙은 notes.md.
# ConeClutch{:conserving} (034)처럼 클러치 모드 c (032: 1, −1 미끄럼, 0 잠김, 2 자유, 3 시험)와
# 연결 모드 l을 묶는다: mode = 10 l + (c + 1), l = zone + 5 (speed − 1).
# zone (u = dir X): 1 뒤 멈춤 (u < 0), 2 물러남 [0, gap], 3 반쯤 (gap, gap + ov), 4 결합 [gap + ov, gap + h], 5 앞 멈춤 (u > gap + h).
# speed (zone 3이고 ω_e 유한일 때만): 1 느림 (|Δω| ≤ ω_e), 2 빠름 (Δω > ω_e), 3 빠름 (Δω < −ω_e). 막힘 = zone 3이고 speed ≠ 1.
# 링 힘 F_u = b u′ + 멈춤 (뒤 k_t u + c_t u′, 앞 k_t (u − gap − h) + c_t u′, 막힘 k_t (u − gap) + c_t u′). S 흐름 = dir F_u.
# 한계: λ = 0 (zone ≤ 3), (u − gap − ov)/(h − ov) (zone 4), 1 (zone 5). tK = λ T_max, tP = 1.1 tK, tM = −tP.
# 감시 함수 7개: 1 zone 아래 경계 − u, 2 u − zone 위 경계, 3, 4 속도 띠, 5~7 클러치 (032의 1~3, 방향 1, 1, 0).
include(joinpath(@__DIR__, "fc_prototype.jl"))
import NuriNetwork: component_states, component_internals, component_guards, guard_directions, initial_states,
    initial_mode, evaluate!, state_derivatives!, guards!, next_mode, settled_mode, velocity_reset, reset_free_mode,
    reset_probe_mode, mode_after_reset
using NuriNetwork: across, state, internal, add_flow!, add_jacobian!, add_equation!, port_node, stamp_internal_flow!,
    stamp_across_difference!, clutch_slip, CLUTCH_FREE_MODE, CLUTCH_PROBE_MODE

struct DogFrictionC <: FrictionClutch
    max_torque::Float64
    gap::Float64
    height::Float64
    overlap::Float64
    back_stop::Bool
    stiffness::Float64
    damping::Float64
    viscous::Float64
    direction::Float64
    engagement_speed::Float64
    init_position::Float64
    initial_locked::Bool
    ps::Bool                 # true: PS 변속 연결 (입력 z, 링 없음, 상태 없음)
end
DogFrictionC(; max_torque=1000.0, gap=0.003, height=0.01, overlap=0.003, back_stop=true, stiffness=1e6, damping=1e3,
        viscous=100.0, direction=1.0, engagement_speed=Inf, init_position=0.0, initial_locked=false, ps=false) =
    DogFrictionC(max_torque, gap, height, overlap, ps ? false : back_stop, stiffness, damping, viscous, direction,
        ps ? Inf : engagement_speed, init_position, initial_locked, ps)

fc_mode(clutch, zone, speed) = 10 * (zone + 5 * (speed - 1)) + clutch + 1
fc_clutch(mode) = mod(mode, 10) - 1
fc_link(mode) = div(mode, 10)
fc_zone(mode) = mod(fc_link(mode) - 1, 5) + 1
fc_speed(mode) = div(fc_link(mode) - 1, 5) + 1
fc_with_clutch(mode, clutch) = fc_mode(clutch, fc_zone(mode), fc_speed(mode))
tracks_speed(c::DogFrictionC, zone) = zone == 3 && isfinite(c.engagement_speed)

port_domains(c::DogFrictionC) = c.ps ? (MechanicalRotational, MechanicalRotational) : (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
component_inputs(c::DogFrictionC) = c.ps ? 1 : 0
component_states(c::DogFrictionC) = c.ps ? 0 : 1
component_internals(::DogFrictionC) = 1
component_outputs(::DogFrictionC) = 1
component_guards(::DogFrictionC) = 7
guard_directions(::DogFrictionC) = (1, 1, 1, 1, 1, 1, 0)
initial_states(c::DogFrictionC) = c.ps ? Float64[] : [c.init_position]
clutch_initial_locked(c::DogFrictionC) = c.initial_locked

coupling(c::DogFrictionC, view, point) = c.ps ? input(point, view, 1) : c.direction * state(point, view, 1)

function zone_of(c::DogFrictionC, u)
    if c.back_stop && u < 0
        return 1
    elseif u <= c.gap
        return 2
    elseif u < c.gap + c.overlap
        return 3
    elseif u <= c.gap + c.height
        return 4
    end
    return 5
end

function speed_of(c::DogFrictionC, zone, slip_hr)
    if !tracks_speed(c, zone)
        return 1
    elseif slip_hr > c.engagement_speed
        return 2
    elseif slip_hr < -c.engagement_speed
        return 3
    end
    return 1
end

function initial_mode(c::DogFrictionC)
    clutch = c.initial_locked ? 0 : CLUTCH_FREE_MODE
    return fc_mode(clutch, c.ps ? 2 : zone_of(c, c.direction * c.init_position), 1)
end

function fc_limits(c::DogFrictionC, view, point, mode)
    zone = fc_zone(mode)
    if zone == 4
        engagement = clamp((coupling(c, view, point) - c.gap - c.overlap) / (c.height - c.overlap), 0.0, 1.0)
    elseif zone == 5
        engagement = 1.0
    else
        engagement = 0.0
    end
    kinetic = engagement * c.max_torque
    return kinetic, 1.1 * kinetic, -1.1 * kinetic
end

function evaluate!(F, J, c::DogFrictionC, view, point, mode)
    clutch = fc_clutch(mode)
    zone = fc_zone(mode)
    blocked = zone == 3 && fc_speed(mode) != 1
    torque = internal(point, view, 1)
    row = view.internals[1]
    add_flow!(F, view, 1, -torque)
    add_flow!(F, view, 2, torque)
    stamp_internal_flow!(J, view, 1, 2, 1, -1.0)
    if c.ps
        @goto clutch_rows
    end
    # 링: S 흐름 = dir F_u.
    node = port_node(view, 3)
    u = coupling(c, view, point)
    rate = c.direction * across(point, view, 3)
    force = c.viscous * rate
    slope = c.viscous
    if zone == 1
        force += c.stiffness * u + c.damping * rate
        slope += c.damping
    elseif zone == 5
        force += c.stiffness * (u - c.gap - c.height) + c.damping * rate
        slope += c.damping
    elseif blocked
        force += c.stiffness * (u - c.gap) + c.damping * rate
        slope += c.damping
    end
    add_flow!(F, view, 3, c.direction * force)
    add_jacobian!(J, node, node, slope)
    @label clutch_rows
    if clutch == 0
        add_equation!(F, view, 1, across(point, view, 1) - across(point, view, 2))
        stamp_across_difference!(J, view, 1, 1, 2)
        return nothing
    end
    kinetic, _, _ = fc_limits(c, view, point, mode)
    if clutch == 1
        target = kinetic
    elseif clutch == -1
        target = -kinetic
    elseif clutch == CLUTCH_PROBE_MODE
        target = -1.0
    else
        target = 0.0
    end
    add_equation!(F, view, 1, torque - target)
    add_jacobian!(J, row, row, 1.0)
    return nothing
end

state_derivatives!(dx, c::DogFrictionC, view, point, mode) = (c.ps || (dx[view.states[1]] = across(point, view, 3)); nothing)
component_outputs!(y, c::DogFrictionC, view, point, mode) = (y[view.outputs[1]] = c.ps ? input(point, view, 1) : state(point, view, 1); nothing)

function zone_bounds(c::DogFrictionC, zone)
    lower = (-Inf, c.back_stop ? 0.0 : -Inf, c.gap, c.gap + c.overlap, c.gap + c.height)[zone]
    upper = (0.0, c.gap, c.gap + c.overlap, c.gap + c.height, Inf)[zone]
    return lower, upper
end

function guards!(g, c::DogFrictionC, view, point, mode)
    clutch = fc_clutch(mode)
    zone = fc_zone(mode)
    speed = fc_speed(mode)
    u = coupling(c, view, point)
    lower, upper = zone_bounds(c, zone)
    g[view.guards[1]] = isfinite(lower) ? lower - u : -1.0
    g[view.guards[2]] = isfinite(upper) ? u - upper : -1.0
    g[view.guards[3]] = -1.0
    g[view.guards[4]] = -1.0
    if tracks_speed(c, zone)
        slip_hr = across(point, view, 1) - across(point, view, 2)
        if speed == 1
            g[view.guards[3]] = slip_hr - c.engagement_speed
            g[view.guards[4]] = -slip_hr - c.engagement_speed
        elseif speed == 2
            g[view.guards[3]] = c.engagement_speed - slip_hr
        else
            g[view.guards[4]] = c.engagement_speed + slip_hr
        end
    end
    if clutch == 1
        values = (-clutch_slip(c, point, view), -1.0, -1.0)
    elseif clutch == -1
        values = (clutch_slip(c, point, view), -1.0, -1.0)
    elseif clutch == 0
        torque = internal(point, view, 1)
        _, upper_limit, lower_limit = fc_limits(c, view, point, mode)
        values = (torque - upper_limit, lower_limit - torque, -1.0)
    elseif clutch == CLUTCH_FREE_MODE
        values = (-1.0, -1.0, 1.0)
    else
        values = (-1.0, -1.0, -1.0)
    end
    g[view.guards[5]] = values[1]
    g[view.guards[6]] = values[2]
    g[view.guards[7]] = values[3]
    return nothing
end

is_small_slip(c, view, point) = abs(clutch_slip(c, point, view)) <= 1e-12 * max(abs(across(point, view, 1)), abs(across(point, view, 2)), 1.0)

# 사건 뒤 부품은 얼려 다시 정리하지 않으므로, zone 밖 감시 사건이 zone 경계와 같은 순간에 오면 zone을 놓친다
# (FC1 BDF rtol 1e-8: 2.4 s에 감시 5가 먼저 와서 zone 4에 남았고 λ < 0이 되었다). 점의 u로 zone을 맞춘다.
function fc_sync_zone(c::DogFrictionC, view, point, mode)
    u = coupling(c, view, point)
    zone = fc_zone(mode)
    clutch = fc_clutch(mode)
    # 경계에서 반올림 거리 안이면 움직이는 쪽으로 넘긴다: 재시작 뒤 감시 함수의 왼쪽 값은 t + δ에서 읽으므로
    # 경계를 δ 안에 지나는 교차는 사건이 되지 않는다 (NuriODE `set_event_left!`). PS는 입력 기울기를 모르므로 λ를 [0, 1]로 자른다.
    tolerance = 1e-12 * (c.gap + c.height)
    rate = c.ps ? 0.0 : c.direction * across(point, view, 3)
    while true
        lower, upper = zone_bounds(c, zone)
        if u < lower || (u - lower <= tolerance && rate < 0)
            zone -= 1
        elseif u > upper || (upper - u <= tolerance && rate > 0)
            zone += 1
        else
            break
        end
    end
    if zone == fc_zone(mode)
        return mode
    end
    slip_hr = across(point, view, 1) - across(point, view, 2)
    return fc_mode(clutch, zone, speed_of(c, zone, slip_hr))
end

next_mode(c::DogFrictionC, mode, guard, view, point) = fc_next_impl(c, mode, guard, view, point)

function fc_next_impl(c::DogFrictionC, mode, guard, view, point)
    clutch = fc_clutch(mode)
    zone = fc_zone(mode)
    speed = fc_speed(mode)
    slip_hr = across(point, view, 1) - across(point, view, 2)
    if guard >= 5
        # 미끄럼 모드의 감시 5 (S가 0을 지남)는 사건에서는 velocity_reset (잠김)이 먼저 받는다. 모드 정리에서
        # 반올림 수준의 S (잠김 뒤 BDF/NDF의 Δω 7e-15)로 방향을 뒤집지 않는다 (FC1 NDF rtol 1e-6에서 거꾸로 미끄러졌다).
        if abs(clutch) == 1 && guard == 5 && is_small_slip(c, view, point)
            return mode
        end
        return fc_sync_zone(c, view, point, fc_with_clutch(mode, next_mode(c, clutch, guard - 4)))
    end
    if guard == 3
        speed = speed == 1 ? 2 : 1
        return fc_sync_zone(c, view, point, fc_mode(clutch, zone, speed))
    elseif guard == 4
        speed = speed == 1 ? 3 : 1
        return fc_sync_zone(c, view, point, fc_mode(clutch, zone, speed))
    end
    new_zone = guard == 1 ? zone - 1 : zone + 1
    new_speed = speed_of(c, new_zone, slip_hr)
    # 마찰이 생기는 순간 (zone 3 → 4): 한계 0 동안 반올림으로 들어간 미끄럼 모드를 잠근다 (034 규칙).
    if new_zone == 4 && zone == 3 && abs(clutch) == 1 && is_small_slip(c, view, point)
        clutch = 0
    end
    return fc_mode(clutch, new_zone, new_speed)
end

function settled_mode(c::DogFrictionC, view, point, mode)
    clutch = fc_clutch(mode)
    if clutch != CLUTCH_FREE_MODE
        return mode
    end
    if is_small_slip(c, view, point)
        return fc_with_clutch(mode, 0)
    end
    return fc_with_clutch(mode, clutch_slip(c, point, view) > 0 ? 1 : -1)
end

function velocity_reset(c::DogFrictionC, mode, guard, view, point)
    if abs(fc_clutch(mode)) == 1 && guard == 5
        return (fc_with_clutch(mode, 0), 0.0, nothing)
    end
    return nothing
end
reset_free_mode(c::DogFrictionC, mode) = fc_with_clutch(mode, CLUTCH_FREE_MODE)
reset_probe_mode(c::DogFrictionC, mode) = fc_with_clutch(mode, CLUTCH_PROBE_MODE)

function mode_after_reset(c::DogFrictionC, old_mode, new_mode, view, point)
    if fc_clutch(new_mode) != 0
        return new_mode
    end
    torque = internal(point, view, 1)
    kinetic, upper, lower = fc_limits(c, view, point, new_mode)
    if torque > upper
        return fc_with_clutch(new_mode, 1)
    elseif torque < lower
        return fc_with_clutch(new_mode, -1)
    elseif kinetic <= 0
        return fc_with_clutch(new_mode, -fc_clutch(old_mode))
    end
    return new_mode
end

# 시험 모델 (fc_probe3.m, fc_probe4.m과 같다).
function conserving_probe(clutch; jh=1.0, wh=10.0, jr=2.0, wr=0.0, tau=0.0, mass=0.5, f1=0.0, f2=0.0, t2=1.0)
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

const CONSERVING_CASES = Dict(
    "H1" => ((f1=50.0,), (;), 0.2),
    "H2" => ((f1=-50.0,), (;), 0.2),
    "H3" => ((wh=0.1, f1=50.0), (;), 0.2),
    "H5" => ((f1=50.0,), (engagement_speed=1.0,), 0.2),
    "H6" => ((f1=50.0, f2=-100.0, t2=0.1), (;), 0.2),
    "H7" => ((f1=-50.0,), (direction=-1.0,), 0.2),
    "H8" => ((wh=0.5, f1=50.0), (engagement_speed=1.0,), 0.2),
    "H9" => ((f1=100.0,), (stiffness=1e4, damping=10.0), 0.3),
    "B1" => ((tau=-50.0, f1=50.0), (engagement_speed=1.0,), 0.4),
    "B2" => ((wh=0.5, tau=100.0), (engagement_speed=1.0, init_position=0.005), 0.1),
    "B3" => ((wh=0.0, tau=100.0), (init_position=0.008, initial_locked=true), 0.1),
    "B4" => ((wh=0.0, tau=100.0), (init_position=0.008,), 0.1),
    "B5" => ((wh=5.0,), (init_position=0.008,), 0.1),
)

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ENV["FC_BB"]
    names = isempty(ARGS) ? sort(collect(keys(CONSERVING_CASES))) : ARGS
    for name in names
        probe, extra, t_end = CONSERVING_CASES[name]
        m = reduce(hcat, [parse.(Float64, split(l, ",")) for l in readlines(joinpath(folder, "fc_$name.csv"))])
        line = @sprintf("%-3s", name)
        for (label, method) in (("DP", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)),
                ("BDF", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)))
            try
                r = simulate(conserving_probe(DogFrictionC(; extra...); probe...), method; t_end, n_steps=size(m, 2) - 1)
                y = r.outputs["net"]   # 행: T, X, ω_H, θ_H, ω_R, θ_R
                times = [e.time_s for e in r.events]
                keep = [all(abs(t - e) > 1e-9 for e in times) for t in m[1, :]]
                dT = maximum(abs.(m[2, keep] .- y[1, keep]))
                dX = maximum(abs.(m[3, keep] .- y[2, keep]))
                dW = max(maximum(abs.(m[4, keep] .- y[3, keep])), maximum(abs.(m[5, keep] .- y[5, keep])))
                line *= @sprintf("  %s T %.1e X %.1e ω %.1e 사건 %d", label, dT, dX, dW, length(r.events))
            catch e
                line *= "  $label 오류 " * sprint(showerror, e)[1:min(end, 150)]
            end
        end
        println(line)
    end
end
