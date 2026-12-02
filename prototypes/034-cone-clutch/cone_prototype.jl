# 시제품 034: Simscape Driveline Cone Clutch.
# PS 연결은 032 LoadedContactRotationalFriction (r_eff = 원뿔 유효 반지름)과 같다.
# conserving 연결은 클러치 모드 c와 연결 모드 l을 한 정수로 묶은 부품 ConeLinkP로 짧게 구현한다.
# 사용 (저장소 최상위): julia --project=. prototypes/034-cone-clutch/cone_prototype.jl [K1 K2 K3 K4]
# 필요: NuriNetwork의 5인자 next_mode, 2인자 reset_free_mode/reset_probe_mode (interface.patch).
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_inputs, component_states, component_internals, component_outputs,
    component_guards, guard_directions, initial_states, is_linear, evaluate!, state_derivatives!,
    component_outputs!, guards!, initial_mode, next_mode, settled_mode, velocity_reset, reset_free_mode,
    reset_probe_mode, mode_after_reset, torque_limits, clutch_initial_locked
using NuriNetwork: port_node, add_jacobian!, add_flow!, add_equation!, across, internal, state,
    stamp_internal_flow!, stamp_across_difference!

cone_radius(d_o, d_i, theta) = (d_o^3 - d_i^3) / (d_o^2 - d_i^2) / (3 * sin(theta))

# 연결 모드 l: −1 뒤 접촉, 0 빈 구간, 1 링 접촉 (N < N_min), 2 링 접촉 (N ≥ N_min).
# 클러치 모드 c: 032와 같다 (−1, 0, 1, 2 자유, 3 시험).
encode_mode(c, l) = 10 * (l + 1) + (c + 1)
clutch_part(mode) = mod(mode, 10) - 1
link_part(mode) = div(mode, 10) - 1

struct ConeLinkP <: FrictionClutch
    radius::Float64
    mu_s::Float64
    mu_k::Float64
    force_min::Float64
    locked::Bool
    gap::Float64
    k::Float64
    c::Float64
    b_l::Float64
    dir::Float64
    back_stop::Bool
    x0::Float64
end

port_domains(::ConeLinkP) = (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
component_inputs(::ConeLinkP) = 0
component_states(::ConeLinkP) = 1
component_internals(::ConeLinkP) = 1
component_outputs(::ConeLinkP) = 1
component_guards(::ConeLinkP) = 5
# 감시 함수 순서: 연결 2개 (1, 2), 클러치 3개 (3~5, 032의 1~3). 모드 정착이 연결 모드를 먼저 맞추게 한다.
guard_directions(::ConeLinkP) = (1, 1, 1, 1, 0)
initial_states(c::ConeLinkP) = [c.x0]
is_linear(::ConeLinkP) = true
clutch_initial_locked(c::ConeLinkP) = c.locked

# 링 접촉의 수직력 N = k (s − gap) + c v_s (s = x dir, v_s = v dir).
normal_force(c::ConeLinkP, x, v) = c.k * (x * c.dir - c.gap) + c.c * v * c.dir

function cone_limits(c::ConeLinkP, point, view, link)
    if link != 2
        return 0.0, 0.0, 0.0
    end
    scale = (normal_force(c, state(point, view, 1), across(point, view, 3)) - c.force_min) * c.radius
    return c.mu_k * scale, c.mu_s * scale, -c.mu_s * scale
end

function initial_mode(c::ConeLinkP)
    clutch = c.locked ? 0 : 2
    s = c.x0 * c.dir
    if s >= c.gap
        link = 1
    elseif c.back_stop && s < 0
        link = -1
    else
        link = 0
    end
    return encode_mode(clutch, link)
end

function evaluate!(F, J, c::ConeLinkP, view, p, mode)
    clutch = clutch_part(mode)
    link = link_part(mode)
    torque = internal(p, view, 1)
    row = view.internals[1]
    add_flow!(F, view, 1, -torque)
    add_flow!(F, view, 2, torque)
    stamp_internal_flow!(J, view, 1, 2, 1, -1.0)
    # 연결 힘 f_S = F_back + F_stroke + b_l v (S에서 부품으로).
    x = state(p, view, 1)
    v = across(p, view, 3)
    conductance = c.b_l
    force = c.b_l * v
    if link == -1
        force += c.k * x + c.c * v
        conductance += c.c
    elseif link >= 1
        force += c.k * (x - c.gap * c.dir) + c.c * v
        conductance += c.c
    end
    add_flow!(F, view, 3, force)
    node_s = port_node(view, 3)
    add_jacobian!(J, node_s, node_s, conductance)
    if clutch == 0
        add_equation!(F, view, 1, across(p, view, 1) - across(p, view, 2))
        stamp_across_difference!(J, view, 1, 1, 2)
        return nothing
    end
    kinetic, _, _ = cone_limits(c, p, view, link)
    slope = 0.0
    if link == 2
        slope = c.mu_k * c.radius * c.c * c.dir
    end
    if clutch == 1
        target = kinetic
        target_slope = slope
    elseif clutch == -1
        target = -kinetic
        target_slope = -slope
    elseif clutch == 3
        target = -1.0
        target_slope = 0.0
    else
        target = 0.0
        target_slope = 0.0
    end
    add_equation!(F, view, 1, torque - target)
    add_jacobian!(J, row, row, 1.0)
    add_jacobian!(J, row, node_s, -target_slope)
    return nothing
end

function state_derivatives!(dx, ::ConeLinkP, view, p, mode)
    dx[view.states[1]] = across(p, view, 3)
    return nothing
end

function component_outputs!(y, ::ConeLinkP, view, p, mode)
    y[view.outputs[1]] = state(p, view, 1)
    return nothing
end

function guards!(g, c::ConeLinkP, view, p, mode)
    clutch = clutch_part(mode)
    link = link_part(mode)
    slip = across(p, view, 2) - across(p, view, 1)
    if clutch == 1
        values = (-slip, -1.0, -1.0)
    elseif clutch == -1
        values = (slip, -1.0, -1.0)
    elseif clutch == 0
        torque = internal(p, view, 1)
        _, upper, lower = cone_limits(c, p, view, link)
        values = (torque - upper, lower - torque, -1.0)
    elseif clutch == 2
        values = (-1.0, -1.0, 1.0)
    else
        values = (-1.0, -1.0, -1.0)
    end
    s = state(p, view, 1) * c.dir
    if link == 0
        link_values = (s - c.gap, c.back_stop ? -s : -1.0)
    elseif link == -1
        link_values = (s, -1.0)
    else
        n = normal_force(c, state(p, view, 1), across(p, view, 3))
        if link == 1
            link_values = (c.gap - s, n - c.force_min)
        else
            link_values = (c.gap - s, c.force_min - n)
        end
    end
    g[view.guards[1]] = link_values[1]
    g[view.guards[2]] = link_values[2]
    for k in 1:3
        g[view.guards[k + 2]] = values[k]
    end
    return nothing
end

function next_mode(c::ConeLinkP, mode, guard, view, p)
    clutch = clutch_part(mode)
    link = link_part(mode)
    if guard >= 3
        new_clutch = invoke(next_mode, Tuple{FrictionClutch, Any, Any}, c, clutch, guard - 2)
        return encode_mode(new_clutch, link)
    end
    if guard == 1
        if link == 0
            n = normal_force(c, state(p, view, 1), across(p, view, 3))
            new_link = n >= c.force_min ? 2 : 1
        else
            new_link = 0
        end
    else
        if link == 0
            new_link = -1
        elseif link == 1
            new_link = 2
        else
            new_link = 1
        end
    end
    # 마찰이 0에서 생기는 순간 (l = 2로 들어감) 미끄럼이 반올림 수준이면 잠근다.
    # 미끄럼 감시 함수가 정확히 0에서 시작하면 0 지남을 놓쳐 마찰이 미끄럼을 키운다.
    if new_link == 2 && link != 2 && abs(clutch) == 1
        slip = across(p, view, 2) - across(p, view, 1)
        scale = max(abs(across(p, view, 1)), abs(across(p, view, 2)), 1.0)
        if abs(slip) <= 1e-12 * scale
            clutch = 0
        end
    end
    return encode_mode(clutch, new_link)
end

function settled_mode(c::ConeLinkP, view, p, mode)
    clutch = invoke(settled_mode, Tuple{FrictionClutch, Any, Any, Any}, c, view, p, clutch_part(mode))
    return encode_mode(clutch, link_part(mode))
end

function velocity_reset(c::ConeLinkP, mode, guard, view, p)
    clutch = clutch_part(mode)
    if abs(clutch) == 1 && guard == 3
        return (encode_mode(0, link_part(mode)), 0.0, nothing)
    end
    return nothing
end

reset_free_mode(::ConeLinkP, mode) = encode_mode(2, link_part(mode))
reset_probe_mode(::ConeLinkP, mode) = encode_mode(3, link_part(mode))

function mode_after_reset(c::ConeLinkP, old_mode, new_mode, view, p)
    link = link_part(new_mode)
    if clutch_part(new_mode) != 0
        return new_mode
    end
    torque = internal(p, view, 1)
    kinetic, upper, lower = cone_limits(c, p, view, link)
    old_clutch = clutch_part(old_mode)
    if torque > upper
        return encode_mode(1, link)
    elseif torque < lower
        return encode_mode(-1, link)
    elseif kinetic <= 0
        return encode_mode(-old_clutch, link)
    end
    return encode_mode(0, link)
end

const STOP_S = Dict("K1" => 6.0, "K2" => 5.0, "K3" => 8.0, "K4" => 6.0)
const DEFAULT_RADIUS = cone_radius(0.15, 0.1, 12 * pi / 180)

# K1: PS, 기본 원뿔, 관성 0.3 (B, 10 rad/s, 토크 0.6 sin 2t) − 관성 1 (F) + 감쇠 0.5 + 스프링 2, N = 17 − 17 cos 1.5t.
# K2: PS, 원뿔 0.2/0.12 m, 20°, μs 0.4, μk 0.3, N_min 5, 처음 잠김, 관성 0.2 (B) − 0.5 (F) + 스프링 5, 토크 1 + 1.5 sin πt, N = 20.
# K3: conserving dir +1 (기본 연결), 질량 0.5 (S), 힘 5 + 30 sin t (S), 회전 쪽은 K1과 같다, 8 s.
# K4: conserving dir −1, 뒤 멈춤 없음, 처음 잠김 (x0 = −0.00302, 예압 20 N), μs 0.4, μk 0.3, N_min 2,
#     질량 0.5 (S), 힘 −(14 + 16 cos 1.3t) (S), 회전 쪽은 K2의 관성·스프링·토크, 6 s.
function build(name; linear_solver=:auto)
    net = PhysicalNetwork()
    sources = Pair{String, Any}[]
    add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
    add_component!(net, "sensF", RotationalMotionSensor(), "f", "ground")
    if name == "K1" || name == "K3"
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=10.0), "b")
        add_component!(net, "JF", Inertia(; inertia_kg_m2=1.0), "f")
    else
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.2), "b")
        add_component!(net, "JF", Inertia(; inertia_kg_m2=0.5), "f")
    end
    if name == "K1"
        add_component!(net, "clutch", LoadedContactRotationalFriction(; effective_radius_m=DEFAULT_RADIUS,
            static_coefficient=0.35, kinetic_coefficient=0.3, threshold_force_N=1.0), "b", "f")
        push!(sources, "N" => SineWave(; amplitude=17.0, bias=17.0, angular_frequency_rad_s=1.5, phase_rad=-pi / 2))
    elseif name == "K2"
        add_component!(net, "clutch", LoadedContactRotationalFriction(; effective_radius_m=cone_radius(0.2, 0.12, 20 * pi / 180),
            static_coefficient=0.4, kinetic_coefficient=0.3, threshold_force_N=5.0, initial_state=:locked), "b", "f")
        push!(sources, "N" => Constant(20.0))
    elseif name == "K3"
        add_component!(net, "sensS", TranslationalMotionSensor(), "s", "ground")
        add_component!(net, "M", Mass(; mass_kg=0.5), "s")
        add_component!(net, "clutch", ConeLinkP(DEFAULT_RADIUS, 0.35, 0.3, 1.0, false, 0.003, 1e6, 1e3, 100.0, 1.0, true, 0.0),
            "b", "f", "s")
        add_component!(net, "push", ControlledForceSource(), "s", "ground")
        push!(sources, "Fs" => SineWave(; amplitude=30.0, bias=5.0, angular_frequency_rad_s=1.0))
    else
        add_component!(net, "sensS", TranslationalMotionSensor(), "s", "ground")
        add_component!(net, "M", Mass(; mass_kg=0.5), "s")
        add_component!(net, "clutch", ConeLinkP(DEFAULT_RADIUS, 0.4, 0.3, 2.0, true, 0.003, 1e6, 1e3, 100.0, -1.0, false, -0.00302),
            "b", "f", "s")
        add_component!(net, "push", ControlledForceSource(), "s", "ground")
        push!(sources, "Fs" => SineWave(; amplitude=-16.0, bias=-14.0, angular_frequency_rad_s=1.3, phase_rad=pi / 2))
    end
    if name == "K1" || name == "K3"
        add_component!(net, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "f", "ground")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=2.0), "f", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "tau" => SineWave(; amplitude=0.6, angular_frequency_rad_s=2.0))
    else
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=5.0), "f", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "tau" => SineWave(; amplitude=1.5, bias=1.0, frequency_Hz=0.5))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    for (port, (label, block)) in enumerate(sources)
        add_block!(system, label, block)
        connect!(system, (label, 1), ("net", port))
    end
    return system
end

# 단위 테스트 5의 모델: 관성 둘 (J 1, 1), 질량 0.5 (s), 힘 F_s 상수, 토크 0 (b). 출력 7행이 X다.
function linkage_model(force; x0=0.0, locked=false, dir=1.0)
    net = PhysicalNetwork()
    add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
    add_component!(net, "sensF", RotationalMotionSensor(), "f", "ground")
    add_component!(net, "JB", Inertia(; inertia_kg_m2=1.0), "b")
    add_component!(net, "JF", Inertia(; inertia_kg_m2=1.0), "f")
    add_component!(net, "sensS", TranslationalMotionSensor(), "s", "ground")
    add_component!(net, "M", Mass(; mass_kg=0.5), "s")
    add_component!(net, "clutch", ConeLinkP(DEFAULT_RADIUS, 0.35, 0.3, 1.0, locked, 0.003, 1e6, 1e3, 100.0, dir, true, x0), "b", "f", "s")
    add_component!(net, "push", ControlledForceSource(), "s", "ground")
    add_component!(net, "src", ControlledTorqueSource(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    add_block!(system, "Fs", Constant(force)); connect!(system, ("Fs", 1), ("net", 1))
    add_block!(system, "tau", Constant(0.0)); connect!(system, ("tau", 1), ("net", 2))
    return system
end

# 출력: 센서 행 [ω_B, θ_B, ω_F, θ_F, (v_S, 센서 변위)], 클러치 X (7행). 비교는 ω_B, ω_F (K3, K4는 X도).
const OUTPUT_ROWS = Dict("K1" => [1, 3], "K2" => [1, 3], "K3" => [1, 3, 7], "K4" => [1, 3, 7])
model_outputs(result, name) = result.outputs["net"][OUTPUT_ROWS[name], :]

function main(names)
    for name in names
        fine = simulate(build(name), BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15); t_end=STOP_S[name], n_steps=100)
        reference = model_outputs(fine, name)
        @printf("%s: 사건 %d개 %s\n   출력 끝 %s\n", name, length(fine.events),
            join([@sprintf("%.4f", e.time_s) for e in fine.events], " "), string(round.(reference[:, end]; sigdigits=6)))
        for (label, kind) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-9)
                result = nothing
                seconds = @elapsed result = simulate(build(name), kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol);
                    t_end=STOP_S[name], n_steps=100)
                outputs = model_outputs(result, name)
                error = maximum(maximum(abs.(outputs[k, :] .- reference[k, :])) / maximum(abs, reference[k, :]) for k in axes(reference, 1))
                @printf("   %-6s rtol %.0e  오차 %.1e  사건 %d  %.3f s\n", label, rtol, error, length(result.events), seconds)
            end
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(isempty(ARGS) ? ["K1", "K2", "K3", "K4"] : ARGS)
end
