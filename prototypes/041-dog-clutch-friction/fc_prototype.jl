# 시제품 041: Dog Clutch "Friction clutch approximation" (PS). 법칙은 notes.md.
# FrictionClutch (032)의 감싸개: tK = λ T_max, tP = 1.1 tK, tM = −tP, λ = clamp((z − gap − ov)/(h − ov), 0, 1).
# 포트 H (1 = B), R (2 = F). 입력 z [m], 출력 X = z.
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF
using Printf
import NuriNetwork: port_domains, component_inputs, component_outputs, component_outputs!, clutch_initial_locked,
    has_clutch_threshold, clutch_threshold_margin, torque_limits
using NuriNetwork: input, FrictionClutch

struct DogFrictionP <: FrictionClutch
    max_torque::Float64
    gap::Float64
    height::Float64
    overlap::Float64
    initial_locked::Bool
end
DogFrictionP(; max_torque=1000.0, gap=0.003, height=0.01, overlap=0.003, initial_locked=false) =
    DogFrictionP(max_torque, gap, height, overlap, initial_locked)

port_domains(::DogFrictionP) = (MechanicalRotational, MechanicalRotational)
component_inputs(::DogFrictionP) = 1
component_outputs(::DogFrictionP) = 1
component_outputs!(y, ::DogFrictionP, view, point, mode) = (y[view.outputs[1]] = input(point, view, 1); nothing)
clutch_initial_locked(c::DogFrictionP) = c.initial_locked
has_clutch_threshold(::DogFrictionP) = true
clutch_threshold_margin(c::DogFrictionP, point, view) = input(point, view, 1) - c.gap - c.overlap
function torque_limits(c::DogFrictionP, point, view)
    z = input(point, view, 1)
    engagement = clamp((z - c.gap - c.overlap) / (c.height - c.overlap), 0.0, 1.0)
    kinetic = engagement * c.max_torque
    return (kinetic, 1.1 * kinetic, -1.1 * kinetic)
end

# 시험 모델 (fc_probe2.m과 같다): JH — ts — 클러치 H, 클러치 R — JR, 토크 원천 τ_H (JH), z 신호.
# 신호: (:const, 값), (:ramp, 기울기), (:ramp2, 처음 값, 기울기, 시작 시각).
function signal_block(spec)
    if spec[1] == :const
        return Constant(spec[2])
    elseif spec[1] == :ramp
        return NuriSystem.Ramp(; slope=spec[2])
    end
    return NuriSystem.Ramp(; slope=spec[3], start_time_s=spec[4], initial_output=spec[2])
end

function friction_probe(clutch; jh=1.0, wh=0.0, jr=2.0, wr=0.0, tau=(:const, 0.0), z=(:const, 0.013))
    net = PhysicalNetwork()
    add_component!(net, "jh", Inertia(; inertia_kg_m2=jh, initial_velocity_rad_s=wh), "a")
    add_component!(net, "jr", Inertia(; inertia_kg_m2=jr, initial_velocity_rad_s=wr), "b")
    add_component!(net, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(net, "ts", TorqueSensor(), "a", "h")
    add_component!(net, "dog", clutch, "h", "b")
    add_component!(net, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(net, "sr", RotationalMotionSensor(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    add_block!(system, "tau", signal_block(tau))
    add_block!(system, "z", signal_block(z))
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("z", 1), ("net", 2))
    return system
end

const FRICTION_CASES = Dict(
    "G1" => ((wh=10.0, z=(:const, 0.013)), (;), 0.1),
    "G2" => ((wh=10.0, z=(:const, 0.0075)), (;), 0.1),
    "G3" => ((tau=(:ramp, 1000.0), z=(:const, 0.0075)), (;), 0.5),
    "G4" => ((wh=0.1, z=(:const, 0.00601)), (;), 0.1),
    "G5" => ((wh=10.0, z=(:ramp, 0.01)), (;), 1.5),
    "G6" => ((tau=(:const, 100.0), z=(:ramp2, 0.0075, -0.001, 0.1)), (;), 1.5),
    "G8" => ((tau=(:const, 100.0), z=(:const, 0.004)), (initial_locked=true,), 0.5),
)

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ENV["FC_BB"]
    for name in sort(collect(keys(FRICTION_CASES)))
        probe, extra, t_end = FRICTION_CASES[name]
        m = reduce(hcat, [parse.(Float64, split(l, ",")) for l in readlines(joinpath(folder, "fc_$name.csv"))])
        line = @sprintf("%-3s", name)
        for (label, method) in (("DP", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)),
                ("BDF", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)))
            try
                r = simulate(friction_probe(DogFrictionP(; extra...); probe...), method; t_end, n_steps=size(m, 2) - 1)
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
