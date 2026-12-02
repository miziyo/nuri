# 시제품 039: Dog Clutch "Dynamic with backlash" (PS와 conserving 변속 연결). 검은 상자 시험으로 정한 법칙 (notes.md).
# 이 판은 감시 함수가 없다 (법칙 확인용). 포트 H (1), R (2), [conserving: S (3) 직선].
# 상태: φ = φ0 + ∫ (ω_H − ω_R) [rad], conserving은 X = init_pos + ∫ v_S [m]도.
# 결합 E ⇔ u ≥ gap + overlap, u = PS: 입력 z, conserving: dir · X.
# 토크 (H → R 흐름): φ_w = mod(φ + π/N, 2π/N) − π/N. E가 참이고 φ_w > δ/2면 k (φ_w − δ/2) + c ω, φ_w < −δ/2면 k (φ_w + δ/2) + c ω, 그 밖 0.
# conserving 축 힘 (u 방향 저항, S 흐름 = dir · F_u):
#   F_u = b u' + [E] μ_K |T| / R_m tanh(4 u'/v_th) + 멈춤 (뒤 u < 0, 앞 u > gap + h, 막힘 u > gap이고 풂이며 (|φ_w| > δ/2 또는 |Δω| > ω_eng)),
#   멈춤 힘 = k_t · 들어간 깊이 + c_t u' (들어간 동안). v_th = 1e-3 m/s.
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_inputs, component_outputs, component_states, initial_states, is_linear,
    evaluate!, state_derivatives!, component_outputs!
using NuriNetwork: across, input, state, add_flow!, add_jacobian!, port_node, stamp_conductance!

struct DogBacklashP <: Component
    conserving::Bool
    stiffness::Float64      # k [N·m/rad]
    damping::Float64        # c [N·m·s/rad]
    backlash::Float64       # δ [rad]
    teeth::Int
    gap::Float64
    height::Float64
    overlap::Float64
    init_angle::Float64
    # conserving
    radius::Float64
    tooth_friction::Float64
    stop_stiffness::Float64
    stop_damping::Float64
    viscous::Float64
    back_stop::Bool
    engagement_speed::Float64
    direction::Float64
    init_position::Float64
    stop_law::Symbol        # 멈춤 힘 법칙 비교용: :unclamped, :clamp (max(0, ·)), :compression (감쇠는 압축에서만)
end
DogBacklashP(; conserving=false, stiffness=1e7, damping=100.0, backlash=10 * pi / 180, teeth=6, gap=0.003, height=0.01,
        overlap=0.003, init_angle=0.0, radius=0.05, tooth_friction=0.05, stop_stiffness=1e6, stop_damping=1e3,
        viscous=100.0, back_stop=true, engagement_speed=Inf, direction=1.0, init_position=0.0, stop_law=:unclamped) =
    DogBacklashP(conserving, stiffness, damping, backlash, teeth, gap, height, overlap, init_angle, radius, tooth_friction,
        stop_stiffness, stop_damping, viscous, back_stop, engagement_speed, direction, init_position, stop_law)

port_domains(c::DogBacklashP) = c.conserving ? (MechanicalRotational, MechanicalRotational, MechanicalTranslational) :
    (MechanicalRotational, MechanicalRotational)
component_inputs(c::DogBacklashP) = c.conserving ? 0 : 1
component_outputs(::DogBacklashP) = 1
component_states(c::DogBacklashP) = c.conserving ? 2 : 1
initial_states(c::DogBacklashP) = c.conserving ? [c.init_angle, c.init_position] : [c.init_angle]
is_linear(::DogBacklashP) = false

wrapped_angle(c::DogBacklashP, phi) = mod(phi + pi / c.teeth, 2pi / c.teeth) - pi / c.teeth
engagement_coordinate(c::DogBacklashP, view, point) = c.conserving ? c.direction * state(point, view, 2) : input(point, view, 1)

# 결합일 때의 토크 T와 ∂T/∂ω.
function backlash_torque(c::DogBacklashP, view, point)
    u = engagement_coordinate(c, view, point)
    if u < c.gap + c.overlap
        return 0.0, 0.0
    end
    w = wrapped_angle(c, state(point, view, 1))
    omega = across(point, view, 1) - across(point, view, 2)
    half = c.backlash / 2
    if w > half
        return c.stiffness * (w - half) + c.damping * omega, c.damping
    elseif w < -half
        return c.stiffness * (w + half) + c.damping * omega, c.damping
    end
    return 0.0, 0.0
end

function evaluate!(F, J, c::DogBacklashP, view, point, mode)
    torque, slope = backlash_torque(c, view, point)
    add_flow!(F, view, 1, torque)
    add_flow!(F, view, 2, -torque)
    stamp_conductance!(J, view, 1, 2, slope)
    if !c.conserving
        return nothing
    end
    u = engagement_coordinate(c, view, point)
    rate = c.direction * across(point, view, 3)
    force = c.viscous * rate
    conductance = c.viscous
    engaged = u >= c.gap + c.overlap
    if engaged
        scale = c.tooth_friction * abs(torque) / c.radius
        factor = tanh(4 * rate / 1e-3)
        force += scale * factor
        conductance += scale * 4 / 1e-3 * (1 - factor^2)
    end
    w = wrapped_angle(c, state(point, view, 1))
    omega = across(point, view, 1) - across(point, view, 2)
    blocked = !engaged && (abs(w) > c.backlash / 2 || abs(omega) > c.engagement_speed)
    depths = Float64[]
    if c.back_stop && u < 0
        push!(depths, u)
    end
    if u > c.gap + c.height
        push!(depths, u - c.gap - c.height)
    end
    if blocked && u > c.gap
        push!(depths, u - c.gap)
    end
    for depth in depths
        # 깊이는 양 (앞, 막힘) 또는 음 (뒤)이다. 들어가는 방향의 속도는 depth와 같은 부호다.
        spring_force = c.stop_stiffness * depth
        damping_force = c.stop_damping * rate
        if c.stop_law == :compression && rate * depth < 0
            damping_force = 0.0
        end
        total = spring_force + damping_force
        if c.stop_law == :clamp && total * depth < 0
            continue
        end
        force += total
        if damping_force != 0
            conductance += c.stop_damping
        end
    end
    add_flow!(F, view, 3, c.direction * force)
    node = port_node(view, 3)
    add_jacobian!(J, node, node, conductance)
    return nothing
end

function state_derivatives!(dx, c::DogBacklashP, view, point, mode)
    dx[view.states[1]] = across(point, view, 1) - across(point, view, 2)
    if c.conserving
        dx[view.states[2]] = across(point, view, 3)
    end
    return nothing
end

function component_outputs!(y, c::DogBacklashP, view, point, mode)
    y[view.outputs[1]] = c.conserving ? state(point, view, 2) : input(point, view, 1)
    return nothing
end

# 검은 상자 시험 모델: 각속도 원천 (ω, n − 기준) → 토크 센서 (n − h) → 클러치 (h − 기준[, s]).
# PS: z 입력 (상수, 램프, 삼각형). conserving: 힘 원천 F (s − 기준), 직선 스프링 (선택), 직선 운동 센서.
conserving_linkage(c::DogBacklashP) = c.conserving

function probe_system(clutch; omega=0.0, z=nothing, force=0.0, spring=0.0, mass=0.0)
    net = PhysicalNetwork()
    add_component!(net, "src", ControlledAngularVelocitySource(), "n", "ground")
    add_component!(net, "ts", TorqueSensor(), "n", "h")
    if conserving_linkage(clutch)
        add_component!(net, "dog", clutch, "h", "ground", "s")
        add_component!(net, "fs", ControlledForceSource(), "s", "ground")
        if spring > 0
            add_component!(net, "ks", TranslationalSpring(; stiffness_N_m=spring), "s", "ground")
        end
        add_component!(net, "ms", TranslationalMotionSensor(), "s", "ground")
        if mass > 0
            add_component!(net, "m", Mass(; mass_kg=mass), "s")
        end
    else
        add_component!(net, "dog", clutch, "h", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    add_block!(system, "w", Constant(omega))
    connect!(system, ("w", 1), ("net", 1))
    if conserving_linkage(clutch)
        add_block!(system, "f", Constant(force))
        connect!(system, ("f", 1), ("net", 2))
    else
        kind, value = z
        if kind == :const
            add_block!(system, "z", Constant(value))
        elseif kind == :ramp
            add_block!(system, "z", NuriSystem.Ramp(; slope=value, start_time_s=0.0))
        else
            add_block!(system, "za", NuriSystem.Ramp(; slope=value[1], start_time_s=0.0))
            add_block!(system, "zb", NuriSystem.Ramp(; slope=2 * value[1], start_time_s=value[2]))
            add_block!(system, "z", NuriSystem.Sum([1.0, -1.0]))
            connect!(system, ("za", 1), ("z", 1))
            connect!(system, ("zb", 1), ("z", 2))
        end
        connect!(system, ("z", 1), ("net", 2))
    end
    return system
end

const PS_BASE = (stiffness=100.0, damping=1.0)
const PS_CASES = Dict(
    "K1" => ((z=(:const, 0.012), omega=0.1), (;), 8.0),
    "K2" => ((z=(:const, 0.012), omega=-0.1), (;), 8.0),
    "K4" => ((z=(:ramp, 0.001), omega=0.02), (;), 13.0),
    "K5" => ((z=(:const, 0.012), omega=0.1), (init_angle=3 * pi / 180,), 8.0),
    "L1" => ((z=(:ramp, 0.001), omega=0.02), (overlap=0.001,), 13.0),
    "L3" => ((z=(:tri, (0.001, 10.0)), omega=0.02), (;), 20.0),
    "L8" => ((z=(:ramp, 0.002), omega=0.2), (;), 5.0),
)
const CONS_CASES = Dict(
    "C1" => ((force=50.0,), (;), 0.2),
    "C2" => ((force=-50.0,), (;), 0.2),
    "C3" => ((force=50.0, omega=0.1), (engagement_speed=0.05,), 0.2),
    "C4" => ((force=50.0, omega=0.02), (engagement_speed=0.05,), 0.2),
    "C5" => ((force=5.0,), (init_angle=25 * pi / 180,), 0.2),
    "D1" => ((force=5.0,), (init_angle=4 * pi / 180,), 0.2),
    "D6" => ((force=5.0, omega=0.5, spring=1000.0), (;), 0.5),
    "D7" => ((force=8.0, omega=0.5, spring=1000.0), (;), 0.5),
    "D8" => ((force=6.5, omega=0.5, spring=1000.0), (;), 0.5),
    "E3" => ((force=-50.0,), (direction=-1.0,), 0.2),
    "E4" => ((omega=0.5,), (init_position=0.008,), 0.5),
    "E5" => ((force=8.0, omega=-0.5, spring=1000.0), (;), 0.5),
    "E6" => ((force=-50.0,), (init_position=0.01, init_angle=20 * pi / 180), 0.1),
)

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ENV["BL_BB"]
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
    for (cases, conserving) in ((PS_CASES, false), (CONS_CASES, true))
        for name in sort(collect(keys(cases)))
            probe, extra, t_end = cases[name]
            clutch = DogBacklashP(; conserving, PS_BASE..., extra...)
            prefix = conserving ? "cons" : "bl"
            m = reduce(hcat, [parse.(Float64, split(l, ",")) for l in readlines(joinpath(folder, "$(prefix)_$name.csv"))])
            try
                r = simulate(probe_system(clutch; probe...), method; t_end, n_steps=4000)
                y = r.outputs["net"]
                torque = y[1, :]
                x_out = y[2, :]
                # Simscape 열: [t, T, X, (z 또는 S 위치), ...]. 토크 부호는 첫 비교에서 정한다.
                dt = maximum(abs.(m[2, :] .- torque))
                dt_neg = maximum(abs.(m[2, :] .+ torque))
                dx = maximum(abs.(m[3, :] .- x_out))
                @printf("%s %-3s 토크 차이 %.2e (부호 반대 %.2e), X 차이 %.2e, 토크 최대 %.3g\n", prefix, name, dt, dt_neg, dx, maximum(abs, m[2, :]))
            catch e
                println(prefix, " ", name, " 오류: ", sprint(showerror, e)[1:min(end, 160)])
            end
        end
    end
end
