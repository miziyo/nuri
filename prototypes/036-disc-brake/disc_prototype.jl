# 시제품 036: Simscape Driveline Disc Brake (암호화 소스, 검은 상자 시험으로 정한 법칙).
# τ = k_v ω + P⁺ A R_m N [√(2e)(μ_s − μ_k) r exp(−r²) + μ_k tanh(ω/ω_C)], r = ω/ω_St,
# ω_St = √2 ω_brk, ω_C = ω_brk/10, A = π D_b²/4, P⁺ = max(P, 0) [Pa]. S에서 부품으로 흐른다 (축에는 −τ).
# 사용 (저장소 최상위): julia --project=. prototypes/036-disc-brake/disc_prototype.jl
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_inputs, evaluate!, is_linear
using NuriNetwork: port_node, add_jacobian!, add_flow!, across, input

struct DiscBrakeP <: Component
    torque_per_Pa::Float64   # A R_m N [m³]
    mu_s::Float64
    mu_k::Float64
    breakaway::Float64       # ω_brk [rad/s]
    viscous::Float64         # k_v [N·m·s/rad]
end
DiscBrakeP(; r_mean=0.15, bore=0.01, n_pads=2, mu_s=0.9, mu_k=0.7, breakaway=0.1, viscous=0.0) =
    DiscBrakeP(pi * bore^2 / 4 * r_mean * n_pads, mu_s, mu_k, breakaway, viscous)
port_domains(::DiscBrakeP) = (MechanicalRotational,)
component_inputs(::DiscBrakeP) = 1
is_linear(::DiscBrakeP) = false

function evaluate!(F, J, c::DiscBrakeP, view, p, mode)
    omega = across(p, view, 1)
    pressure = input(p, view, 1)
    engaged = pressure > 0 ? pressure : 0.0
    scale = engaged * c.torque_per_Pa
    stribeck_velocity = sqrt(2) * c.breakaway
    coulomb_velocity = c.breakaway / 10
    ratio = omega / stribeck_velocity
    gaussian = exp(-ratio^2)
    factor = tanh(omega / coulomb_velocity)
    stribeck = sqrt(2 * exp(1)) * (c.mu_s - c.mu_k) * scale
    kinetic = c.mu_k * scale
    torque = c.viscous * omega + stribeck * ratio * gaussian + kinetic * factor
    slope = c.viscous + (stribeck / stribeck_velocity) * (1 - 2 * ratio^2) * gaussian + (kinetic / coulomb_velocity) * (1 - factor^2)
    add_flow!(F, view, 1, torque)
    node = port_node(view, 1)
    add_jacobian!(J, node, node, slope)
    return nothing
end

const STOP_S = Dict("R1" => 6.0, "R2" => 6.0)

# R1: 관성 0.2 (8 rad/s), 토크 1 + 0.8 sin 2t, Disc Brake 기본값, P = 2e5 + 4e5 sin 1.2t Pa (0을 지난다), 6 s.
# R2: 관성 0.5 (a, 6 rad/s), 비틀림 스프링 3 (a − b), 관성 0.3 (b, 6 rad/s), 토크 0.5 sin 3t (a),
#     Disc Brake (b; R_m 0.12, D_b 0.015, N 4, μ_s 0.5, μ_k 0.4, ω_brk 0.25, k_v 0.3), P = 0.5e5 + 2e5 sin 0.8t Pa (0을 지난다), 6 s.
function build(name; linear_solver=:auto)
    net = PhysicalNetwork()
    sources = Pair{String, Any}[]
    if name == "R1"
        add_component!(net, "sens", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.2, initial_velocity_rad_s=8.0), "a")
        add_component!(net, "brake", DiscBrakeP(), "a")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "P" => SineWave(; amplitude=4e5, bias=2e5, angular_frequency_rad_s=1.2),
            "tau" => SineWave(; amplitude=0.8, bias=1.0, angular_frequency_rad_s=2.0))
    else
        add_component!(net, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(net, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=6.0), "a")
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=6.0), "b")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=3.0), "a", "b")
        add_component!(net, "brake", DiscBrakeP(; r_mean=0.12, bore=0.015, n_pads=4, mu_s=0.5, mu_k=0.4, breakaway=0.25, viscous=0.3), "b")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "P" => SineWave(; amplitude=2e5, bias=0.5e5, angular_frequency_rad_s=0.8),
            "tau" => SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    for (port, (label, block)) in enumerate(sources)
        add_block!(system, label, block)
        connect!(system, (label, 1), ("net", port))
    end
    return system
end

const OUTPUT_ROWS = Dict("R1" => [1, 2], "R2" => [1, 3])
model_outputs(result, name) = result.outputs["net"][OUTPUT_ROWS[name], :]

function main(names)
    for name in names
        fine = simulate(build(name), BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15); t_end=STOP_S[name], n_steps=100)
        reference = model_outputs(fine, name)
        @printf("%s: 사건 %d개, 출력 끝 %s\n", name, length(fine.events), string(round.(reference[:, end]; sigdigits=6)))
        for (label, kind) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-9)
                result = nothing
                seconds = @elapsed result = simulate(build(name), kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol);
                    t_end=STOP_S[name], n_steps=100)
                outputs = model_outputs(result, name)
                error = maximum(maximum(abs.(outputs[k, :] .- reference[k, :])) / maximum(abs, reference[k, :]) for k in axes(reference, 1))
                @printf("   %-6s rtol %.0e  오차 %.1e  %.3f s\n", label, rtol, error, seconds)
            end
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(isempty(ARGS) ? ["R1", "R2"] : ARGS)
end
