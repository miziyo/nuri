# 시제품 039 둘째 판: 감시 함수와 모드가 있는 Dog Clutch "Dynamic with backlash" (PS와 conserving).
# 법칙은 bl_prototype.jl과 같다. 모든 뜀과 꺾임을 모드 경계로 둔다 (모드 안에서는 매끄럽다).
#
# 모드 = 구역 + 5 (각 영역 − 1) + 15 (속도 − 1) + 45 (토크 부호 − 1) + 90 n, n = 이빨 번호 (정수, 음수 가능).
#   이빨 n의 데드존 가운데는 φ = n p다. 감은 각 d = φ − n p는 모드 안에서 φ의 1차식이다 (round로 접지 않는다).
#   round로 접으면 감시 함수가 이빨 반대쪽 (d = ±p/2)에서 뛰어, 큰 걸음이 그 뜀을 넘을 때 접촉 사건을 놓친다 (G3, DormandPrince).
#   구역 (u = 결합 좌표): 1 뒤 멈춤 (u < 0), 2 물러남 [0, gap], 3 반쯤 (gap, gap + ov), 4 결합 [gap + ov, gap + h], 5 앞 멈춤 (u > gap + h).
#     PS는 구역 2 (풂)와 4 (결합)만 쓴다. 결합 상한이 없다.
#   각 영역 (주기 p = 2π/N 안의 감은 각 d): 1 음의 면 [−p/2, −δ/2), 2 데드존 [−δ/2, δ/2], 3 양의 면 (δ/2, p/2].
#     따라가는 곳: PS 구역 4, conserving 구역 3, 4, 5. 그 밖은 영역 2, n = 0으로 둔다.
#     이음매: 영역 3에서 d > p/2이면 (영역 1, n + 1), 영역 1에서 d < −p/2이면 (영역 3, n − 1).
#   속도 (|Δω|와 engagement_velocity ω_e): 1 느림, 2 빠름 (Δω > ω_e), 3 빠름 (Δω < −ω_e). 따라가는 곳: conserving 구역 3, ω_e 유한.
#   토크 부호: 1 T ≥ 0, 2 T < 0. 따라가는 곳: conserving 구역 4, 5의 면 접촉 (영역 1, 3). 축 마찰 μ|T|/R의 꺾임을 위한 것이다.
include(joinpath(@__DIR__, "bl_prototype.jl"))
import NuriNetwork: component_guards, guard_directions, guards!, next_mode, initial_mode

struct DogBacklashG <: Component
    law::DogBacklashP
end
const ZONE_BACK = 1
const ZONE_RETRACTED = 2
const ZONE_PARTIAL = 3
const ZONE_ENGAGED = 4
const ZONE_FRONT = 5

conserving_linkage(c::DogBacklashG) = c.law.conserving
port_domains(c::DogBacklashG) = port_domains(c.law)
component_inputs(c::DogBacklashG) = component_inputs(c.law)
component_outputs(::DogBacklashG) = 1
component_states(c::DogBacklashG) = component_states(c.law)
initial_states(c::DogBacklashG) = initial_states(c.law)
is_linear(c::DogBacklashG) = !c.law.conserving
component_guards(::DogBacklashG) = 7
guard_directions(::DogBacklashG) = (1, 1, 1, 1, 1, 1, 1)
initial_mode(::DogBacklashG) = encode_mode(ZONE_RETRACTED, 2, 1, 1, 0)

encode_mode(zone, region, speed, sign, tooth) = zone + 5 * (region - 1) + 15 * (speed - 1) + 45 * (sign - 1) + 90 * tooth
function decode_mode(mode)
    k = mode - 1
    tooth = fld(k, 90)
    k = mod(k, 90)
    zone = k % 5 + 1
    region = (k ÷ 5) % 3 + 1
    speed = (k ÷ 15) % 3 + 1
    sign = k ÷ 45 + 1
    return zone, region, speed, sign, tooth
end

tooth_period(law) = 2pi / law.teeth
function region_bounds(law, region)
    p = tooth_period(law)
    half = law.backlash / 2
    if region == 1
        return -p / 2, -half
    elseif region == 2
        return -half, half
    end
    return half, p / 2
end
segment_angle(law, phi, tooth) = phi - tooth_period(law) * tooth

engaged_zone(zone) = zone == ZONE_ENGAGED || zone == ZONE_FRONT
tracks_region(law, zone) = law.conserving ? zone >= ZONE_PARTIAL : zone == ZONE_ENGAGED
tracks_speed(law, zone) = law.conserving && zone == ZONE_PARTIAL && isfinite(law.engagement_speed)
tracks_sign(law, zone, region) = law.conserving && engaged_zone(zone) && region != 2

slip_speed(view, point) = across(point, view, 1) - across(point, view, 2)

# 모드 안의 토크 T [N·m]와 ∂T/∂ω.
function guarded_torque(law, view, point, zone, region, tooth)
    if !engaged_zone(zone) || region == 2
        return 0.0, 0.0
    end
    d = segment_angle(law, state(point, view, 1), tooth)
    omega = slip_speed(view, point)
    half = law.backlash / 2
    if region == 3
        return law.stiffness * (d - half) + law.damping * omega, law.damping
    end
    return law.stiffness * (d + half) + law.damping * omega, law.damping
end

function zone_bounds(law, zone)
    gap = law.gap
    if zone == ZONE_BACK
        return -Inf, 0.0
    elseif zone == ZONE_RETRACTED
        lower = law.conserving && law.back_stop ? 0.0 : -Inf
        upper = law.conserving ? gap : gap + law.overlap
        return lower, upper
    elseif zone == ZONE_PARTIAL
        return gap, gap + law.overlap
    elseif zone == ZONE_ENGAGED
        upper = law.conserving ? gap + law.height : Inf
        return gap + law.overlap, upper
    end
    return gap + law.height, Inf
end

function evaluate!(F, J, c::DogBacklashG, view, point, mode)
    law = c.law
    zone, region, speed, sign, tooth = decode_mode(mode)
    torque, slope = guarded_torque(law, view, point, zone, region, tooth)
    add_flow!(F, view, 1, torque)
    add_flow!(F, view, 2, -torque)
    stamp_conductance!(J, view, 1, 2, slope)
    if !law.conserving
        return nothing
    end
    u = law.direction * state(point, view, 2)
    rate = law.direction * across(point, view, 3)
    force = law.viscous * rate
    conductance = law.viscous
    stop_depth = 0.0
    in_stop = false
    if zone == ZONE_BACK
        stop_depth = u
        in_stop = true
    elseif zone == ZONE_PARTIAL && (region != 2 || speed != 1)
        stop_depth = u - law.gap
        in_stop = true
    elseif zone == ZONE_FRONT
        stop_depth = u - law.gap - law.height
        in_stop = true
    end
    if in_stop
        force += law.stop_stiffness * stop_depth + law.stop_damping * rate
        conductance += law.stop_damping
    end
    node_s = port_node(view, 3)
    if tracks_sign(law, zone, region)
        # |T| = s T, s = +1 (부호 1) 또는 −1 (부호 2). F_Z = μ s T / R tanh(4 u'/v_th).
        s = sign == 1 ? 1.0 : -1.0
        factor = tanh(4 * rate / 1e-3)
        scale = law.tooth_friction * s * torque / law.radius
        force += scale * factor
        conductance += scale * 4 / 1e-3 * (1 - factor^2)
        # ∂F_Z/∂ω_H = μ s c / R tanh(·), ∂F_Z/∂ω_R는 그 반대. S 흐름은 dir · F_u다.
        cross = law.direction * law.tooth_friction * s * slope / law.radius * factor
        add_jacobian!(J, node_s, port_node(view, 1), cross)
        add_jacobian!(J, node_s, port_node(view, 2), -cross)
    end
    add_flow!(F, view, 3, law.direction * force)
    add_jacobian!(J, node_s, node_s, conductance)
    return nothing
end

state_derivatives!(dx, c::DogBacklashG, view, point, mode) = state_derivatives!(dx, c.law, view, point, mode)
component_outputs!(y, c::DogBacklashG, view, point, mode) = component_outputs!(y, c.law, view, point, mode)

function guards!(g, c::DogBacklashG, view, point, mode)
    law = c.law
    zone, region, speed, sign, tooth = decode_mode(mode)
    for k in 1:7
        g[view.guards[k]] = -1.0
    end
    u = law.conserving ? law.direction * state(point, view, 2) : input(point, view, 1)
    lower, upper = zone_bounds(law, zone)
    if isfinite(lower)
        g[view.guards[1]] = lower - u
    end
    if isfinite(upper)
        g[view.guards[2]] = u - upper
    end
    if tracks_region(law, zone)
        d = segment_angle(law, state(point, view, 1), tooth)
        region_lower, region_upper = region_bounds(law, region)
        g[view.guards[3]] = region_lower - d
        g[view.guards[4]] = d - region_upper
    end
    if tracks_speed(law, zone)
        omega = slip_speed(view, point)
        limit = law.engagement_speed
        if speed == 1
            g[view.guards[5]] = omega - limit
            g[view.guards[6]] = -omega - limit
        elseif speed == 2
            g[view.guards[5]] = limit - omega
        else
            g[view.guards[6]] = limit + omega
        end
    end
    if tracks_sign(law, zone, region)
        torque, _ = guarded_torque(law, view, point, zone, region, tooth)
        g[view.guards[7]] = sign == 1 ? -torque : torque
    end
    return nothing
end

# φ가 든 이빨 n = round(φ/p)와 그 안의 영역을 정한다.
function classify_region(law, phi)
    tooth = round(Int, phi / tooth_period(law))
    w = segment_angle(law, phi, tooth)
    half = law.backlash / 2
    if w > half
        return 3, tooth
    elseif w < -half
        return 1, tooth
    end
    return 2, tooth
end
function classify_speed(law, omega)
    if omega > law.engagement_speed
        return 2
    elseif omega < -law.engagement_speed
        return 3
    end
    return 1
end

# 새 구역·영역에서 따라가지 않는 값은 기본값으로, 새로 따라가는 값은 점의 값으로 정한다.
function complete_mode(law, view, point, zone, region, speed, sign, tooth, old_zone, old_region, guard)
    if tracks_region(law, zone)
        if !tracks_region(law, old_zone)
            region, tooth = classify_region(law, state(point, view, 1))
        end
    else
        region = 2
        tooth = 0
    end
    if tracks_speed(law, zone)
        if !tracks_speed(law, old_zone)
            speed = classify_speed(law, slip_speed(view, point))
        end
    else
        speed = 1
    end
    if tracks_sign(law, zone, region)
        # 사건 뒤 회로망은 이 부품을 얼려 다시 정리하지 않는다 (apply_event!의 frozen). 그러므로 부호 사건 (감시 7)이 아니면
        # 그 점의 T로 부호를 다시 정한다. 이음매를 넘으면 T가 뛰어 부호가 바뀔 수 있다 (BK3, t = 0.0704 s).
        if guard != 7
            torque, _ = guarded_torque(law, view, point, zone, region, tooth)
            if torque == 0
                # 데드존에서 면으로 들어가는 순간 T = c ω다 (토크가 0인 경계는 ω의 부호로 정한다).
                torque = slip_speed(view, point)
            end
            sign = torque >= 0 ? 1 : 2
        end
    else
        sign = 1
    end
    return encode_mode(zone, region, speed, sign, tooth)
end

function next_mode(c::DogBacklashG, mode, guard, view, point)
    law = c.law
    zone, region, speed, sign, tooth = decode_mode(mode)
    old_zone = zone
    old_region = region
    if guard == 1
        zone = law.conserving ? zone - 1 : ZONE_RETRACTED
    elseif guard == 2
        zone = law.conserving ? zone + 1 : ZONE_ENGAGED
    elseif guard == 3
        if region == 1
            region = 3
            tooth -= 1
        else
            region -= 1
        end
    elseif guard == 4
        if region == 3
            region = 1
            tooth += 1
        else
            region += 1
        end
    elseif guard == 5
        speed = speed == 1 ? 2 : 1
    elseif guard == 6
        speed = speed == 1 ? 3 : 1
    else
        sign = sign == 1 ? 2 : 1
    end
    return complete_mode(law, view, point, zone, region, speed, sign, tooth, old_zone, old_region, guard)
end

# 출력 격자가 사건 시각과 1e-9 s 안에서 겹치는 점은 뺀다 (Simscape는 사건 뒤 값, Nuri는 사건 전 값을 적는다).
function away_from_events(times, result)
    event_times = [e.time_s for e in result.events]
    return [all(abs(t - e) > 1e-9 for e in event_times) for t in times]
end

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ENV["BL_BB"]
    include(joinpath(ENV["SCRATCH"], "rattle_system.jl"))
    methods = (("DP", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)), ("BDF", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)))
    cons_cases = merge(CONS_CASES, Dict(
        "R1" => ((force=50.0, mass=1.0), (;), 0.1),
        "R2" => ((force=50.0, mass=1.0), (stop_damping=10.0,), 0.1),
        "R3" => ((force=-50.0, mass=1.0), (stop_damping=10.0,), 0.1),
        "R4" => ((force=50.0, mass=1.0), (init_angle=25 * pi / 180, stop_damping=10.0), 0.1),
        "R5" => ((force=5.0, mass=1.0), (viscous=0.0,), 0.2),
    ))
    for (cases, conserving) in ((PS_CASES, false), (cons_cases, true))
        for name in sort(collect(keys(cases)))
            probe, extra, t_end = cases[name]
            clutch = DogBacklashG(DogBacklashP(; conserving, PS_BASE..., extra...))
            prefix = conserving ? "cons" : "bl"
            m = reduce(hcat, [parse.(Float64, split(l, ",")) for l in readlines(joinpath(folder, "$(prefix)_$name.csv"))])
            line = @sprintf("%s %-3s", prefix, name)
            for (label, method) in methods
                try
                    r = simulate(probe_system(clutch; probe...), method; t_end, n_steps=4000)
                    y = r.outputs["net"]
                    keep = away_from_events(m[1, :], r)
                    dt = maximum(abs.(m[2, keep] .- y[1, keep]))
                    dx = maximum(abs.(m[3, :] .- y[2, :]))
                    line *= @sprintf("  %s 토크 %.1e X %.1e 사건 %d", label, dt, dx, length(r.events))
                catch e
                    line *= "  $label 오류 " * sprint(showerror, e)[1:min(end, 80)]
                end
            end
            println(line)
        end
    end
    for (name, z, omega_h) in [("G1", (:const, 0.012), 80.0), ("G2", (:ramp, 1.0), 80.0), ("G3", (:const, 0.012), 3.0)]
        m = reduce(hcat, [parse.(Float64, split(l, ",")) for l in readlines(joinpath(folder, "bl_$name.csv"))])
        clutch = DogBacklashG(DogBacklashP(; stiffness=100.0, damping=0.1))
        line = "rattle $name"
        for (label, method) in methods
            try
                r = simulate(rattle_system(clutch, z, omega_h), method; t_end=1.0, n_steps=4000)
                keep = away_from_events(m[1, :], r)
                dt = maximum(abs.(m[2, keep] .- r.outputs["net"][1, keep]))
                line *= @sprintf("  %s 토크 %.1e 사건 %d", label, dt, length(r.events))
            catch e
                line *= "  $label 오류 " * sprint(showerror, e)[1:min(end, 80)]
            end
        end
        println(line)
    end
end
