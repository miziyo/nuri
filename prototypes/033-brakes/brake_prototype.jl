# 시제품 033: Simscape Driveline Band Brake, Double-Shoe Brake (소스 공개, 매끄러운 tanh 마찰, 한 포트)와
# Disc Friction Clutch (032 핵심 + 압력 입력)를 짧게 구현하고 시험 모델 D1~D4를 푼다.
# 사용 (저장소 최상위): julia --project=. prototypes/033-brakes/brake_prototype.jl
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_inputs, evaluate!, is_linear
using NuriNetwork: port_node, add_jacobian!, add_flow!, across, input

# 브레이크 토크 τ = F⁺ L tanh(4 ω / ω_thr) + b ω (S에서 부품으로 흐른다. 축에는 −τ). F⁺ = F (F > 0), 0 (그 밖).
struct DrumBrakeP <: Component
    lever_arm::Float64     # L [m]
    viscous::Float64       # b [N·m·s/rad]
    threshold::Float64     # ω_thr [rad/s]
end
port_domains(::DrumBrakeP) = (MechanicalRotational,)
component_inputs(::DrumBrakeP) = 1
is_linear(::DrumBrakeP) = false

band_lever_arm(; r_drum=0.15, phi_wrap=270 * pi / 180, mu=0.3) = (exp(mu * phi_wrap) - 1) * r_drum

function double_shoe_lever_arm(; r_drum=0.15, r_act=0.1, r_pin=0.125, theta_pin=15 * pi / 180,
        theta_0=5 * pi / 180, theta_shoe=120 * pi / 180, mu=0.3)
    theta_max = min(theta_shoe, pi)
    M_N = r_drum * r_pin / sin(theta_max) * ((theta_shoe - theta_0) / 2 - (sin(2 * theta_shoe) - sin(2 * theta_0)) / 4)
    a_T = r_drum^2 * (cos(theta_0) - cos(theta_shoe)) / sin(theta_max)
    cylinder_arm = r_act + r_pin * cos(theta_pin)
    M_F = mu * r_drum / sin(theta_max) * ((cos(theta_0) - cos(theta_shoe)) * r_drum +
        (cos(2 * theta_shoe) - cos(2 * theta_0)) * r_pin / 4)
    locking = mu * (4 * r_drum / r_pin * (cos(theta_0) - cos(theta_shoe)) + cos(2 * theta_shoe) - cos(2 * theta_0)) /
        (2 * theta_shoe - 2 * theta_0 - sin(2 * theta_shoe) + sin(2 * theta_0))
    return mu * a_T * cylinder_arm * (1 / (M_N - M_F) + 1 / (M_N + M_F)), locking
end

function evaluate!(F, J, c::DrumBrakeP, view, p, mode)
    omega = across(p, view, 1)
    force = input(p, view, 1)
    engaged = force > 0 ? force : 0.0
    factor = tanh(4 * omega / c.threshold)
    torque = engaged * c.lever_arm * factor + c.viscous * omega
    slope = engaged * c.lever_arm * (4 / c.threshold) * (1 - factor^2) + c.viscous
    add_flow!(F, view, 1, torque)
    node = port_node(view, 1)
    add_jacobian!(J, node, node, slope)
    return nothing
end

const STOP_S = Dict("D1" => 6.0, "D2" => 6.0, "D3" => 6.0, "D4" => 5.0)

# D1: 밴드 브레이크 (기본 기하), 관성 0.2 (8 rad/s), 토크 1 + 0.8 sin 2t, F = 3 + 4 sin(1.2 t) N (0을 지난다), 6 s.
# D2: 더블 슈 브레이크 (기본 기하), 관성 0.5 (6 rad/s) + 비틀림 스프링 3과 관성 0.3 (축 사이), 토크 0.5 sin 3t (첫 관성),
#     F = 20 + 15 sin(0.8 t) N, 6 s.
# D3: 디스크 마찰 클러치 (반지름 0.13 m, 면 4, 피스톤 0.001 m², 감소 1, 문턱 100 Pa, μs 0.35, μk 0.3),
#     관성 0.3 (B, 10 rad/s, 토크 0.6 sin 2t) − 관성 1 (F) + 감쇠 0.5 + 스프링 2, P = 10000 − 10000 cos(1.5 t) Pa, 6 s.
# D4: 디스크 마찰 클러치 (고리 지름 0.15/0.1 m, 면 2, 피스톤 0.002 m², 감소 0.9, μs 0.4, μk 0.3, 점성 0.01),
#     관성 0.2 (B, 토크 1 + 1.5 sin 2πt/2) − 관성 0.5 (F) + 스프링 5 (F-기준), P = 25000 Pa 상수, 5 s.
function build(name; linear_solver=:auto)
    net = PhysicalNetwork()
    sources = Pair{String, Any}[]
    if name == "D1"
        add_component!(net, "sens", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.2, initial_velocity_rad_s=8.0), "a")
        add_component!(net, "brake", DrumBrakeP(band_lever_arm(), 0.01, 0.01), "a")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "F" => SineWave(; amplitude=4.0, bias=3.0, angular_frequency_rad_s=1.2),
            "tau" => SineWave(; amplitude=0.8, bias=1.0, angular_frequency_rad_s=2.0))
    elseif name == "D2"
        add_component!(net, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(net, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=6.0), "a")
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=6.0), "b")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=3.0), "a", "b")
        lever, _ = double_shoe_lever_arm()
        add_component!(net, "brake", DrumBrakeP(lever, 0.01, 0.01), "b")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "F" => SineWave(; amplitude=15.0, bias=20.0, angular_frequency_rad_s=0.8),
            "tau" => SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
    elseif name == "D3"
        add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(net, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=10.0), "b")
        add_component!(net, "JF", Inertia(; inertia_kg_m2=1.0), "f")
        # 디스크 클러치 = 하중 접촉 회전 마찰 (N = P nS A d_f, N_min = p_min nS A d_f)
        add_component!(net, "clutch", LoadedContactRotationalFriction(; effective_radius_m=0.13,
            static_coefficient=0.35, kinetic_coefficient=0.3, threshold_force_N=100 * 4 * 0.001), "b", "f")
        add_component!(net, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "f", "ground")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=2.0), "f", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "P" => (SineWave(; amplitude=10000.0, bias=10000.0, angular_frequency_rad_s=1.5, phase_rad=-pi / 2),
            4 * 0.001), "tau" => SineWave(; amplitude=0.6, angular_frequency_rad_s=2.0))
    else
        add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(net, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.2), "b")
        add_component!(net, "JF", Inertia(; inertia_kg_m2=0.5), "f")
        add_component!(net, "clutch", LoadedContactRotationalFriction(; geometry=:annular, outer_diameter_m=0.15,
            inner_diameter_m=0.1, static_coefficient=0.4, kinetic_coefficient=0.3, threshold_force_N=100 * 2 * 0.002 * 0.9,
            viscous_N_m_s_rad=0.01), "b", "f")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=5.0), "f", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "P" => (Constant(25000.0), 2 * 0.002 * 0.9),
            "tau" => SineWave(; amplitude=1.5, bias=1.0, frequency_Hz=0.5))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    for (port, (label, block)) in enumerate(sources)
        if block isa Tuple
            add_block!(system, label, block[1])
            add_block!(system, label * "_gain", Gain(block[2]))
            connect!(system, (label, 1), (label * "_gain", 1))
            connect!(system, (label * "_gain", 1), ("net", port))
        else
            add_block!(system, label, block)
            connect!(system, (label, 1), ("net", port))
        end
    end
    return system
end

const OUTPUT_ROWS = Dict("D1" => [1, 2], "D2" => [1, 3], "D3" => [1, 3], "D4" => [1, 3])
model_outputs(result, name) = result.outputs["net"][OUTPUT_ROWS[name], :]

function main(names)
    for name in names
        fine = simulate(build(name), BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15); t_end=STOP_S[name], n_steps=100)
        reference = model_outputs(fine, name)
        @printf("%s: 사건 %d개 %s, 출력 끝 %s\n", name, length(fine.events), join([@sprintf("%.3f", e.time_s) for e in fine.events], " "),
            string(round.(reference[:, end]; digits=4)))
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
    main(isempty(ARGS) ? ["D1", "D2", "D3", "D4"] : ARGS)
end
