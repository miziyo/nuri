# 038 시험 모델 G1~G3 (시제품 DogClutchP). 사용 (저장소 최상위): julia --project=. prototypes/038-dog-clutch/dog_models.jl
# G1 (논리): 관성 H 0.5 (5 rad/s), 토크 1 (H), 감쇠 0.2 (H − 기준), 관성 R 1 (0), 토크 4 (R), 감쇠 0.1 (R − 기준).
#     S: 0.52 s에 1, 3.03 s에 0, 3.12 s에 1 (계단). 속도 띠 진입으로 결합, 계단으로 풂, 계단으로 다시 결합 (충격). 5 s.
# G2 (논리, 기어): 관성 H 1 (0.3 rad/s), 토크 0.5 sin 3t (H), 클러치, Simple Gear 비 3 (클러치 R → 관성 R, 반대 방향),
#     관성 R 2 (0), 비틀림 스프링 4 (관성 R − 기준), S: 0.21 s에 1, 2.53 s에 0, 3.47 s에 1. 6 s.
# G3 (PS): 관성 H 0.4 (3 rad/s), 토크 0.6 sin 2t (H), 관성 R 0.6 (3.8 rad/s), 감쇠 0.05 (R − 기준), 스프링 0.5 (R − 기준),
#     z = 0.008 + 0.007 sin 1.5t [m] (6 mm 위로 지나면 결합 시도, 3 mm 아래로 지나면 풂). 6 s.
include(joinpath(@__DIR__, "dog_prototype.jl"))

function build_model(name; linear_solver=:auto)
    net = PhysicalNetwork()
    sources = Pair{String, Any}[]
    if name == "G1"
        add_component!(net, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(net, "sensR", RotationalMotionSensor(), "r", "ground")
        add_component!(net, "JH", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=5.0), "h")
        add_component!(net, "JR", Inertia(; inertia_kg_m2=1.0), "r")
        add_component!(net, "dog", DogClutchP(), "h", "r")
        add_component!(net, "dH", RotationalDamper(; damping_N_m_s_rad=0.2), "h", "ground")
        add_component!(net, "dR", RotationalDamper(; damping_N_m_s_rad=0.1), "r", "ground")
        add_component!(net, "srcH", ControlledTorqueSource(), "h", "ground")
        add_component!(net, "srcR", ControlledTorqueSource(), "r", "ground")
        push!(sources, "S" => [(0.52, 1.0), (3.03, -1.0), (3.12, 1.0)], "tauH" => Constant(1.0), "tauR" => Constant(4.0))
    elseif name == "G2"
        add_component!(net, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(net, "sensR", RotationalMotionSensor(), "j", "ground")
        add_component!(net, "JH", Inertia(; inertia_kg_m2=1.0, initial_velocity_rad_s=0.3), "h")
        add_component!(net, "JR", Inertia(; inertia_kg_m2=2.0), "j")
        add_component!(net, "dog", DogClutchP(), "h", "r")
        add_component!(net, "gear", SimpleGear(; ratio=3.0), "r", "j")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=4.0), "j", "ground")
        add_component!(net, "srcH", ControlledTorqueSource(), "h", "ground")
        push!(sources, "S" => [(0.21, 1.0), (2.53, -1.0), (3.47, 1.0)],
            "tauH" => SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
    else
        add_component!(net, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(net, "sensR", RotationalMotionSensor(), "r", "ground")
        add_component!(net, "JH", Inertia(; inertia_kg_m2=0.4, initial_velocity_rad_s=3.0), "h")
        add_component!(net, "JR", Inertia(; inertia_kg_m2=0.6, initial_velocity_rad_s=3.8), "r")
        add_component!(net, "dog", DogClutchP(; position_linkage=true), "h", "r")
        add_component!(net, "dR", RotationalDamper(; damping_N_m_s_rad=0.05), "r", "ground")
        add_component!(net, "kR", RotationalSpring(; stiffness_N_m_rad=0.5), "r", "ground")
        add_component!(net, "srcH", ControlledTorqueSource(), "h", "ground")
        push!(sources, "S" => SineWave(; amplitude=0.007, bias=0.008, angular_frequency_rad_s=1.5),
            "tauH" => SineWave(; amplitude=0.6, angular_frequency_rad_s=2.0))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    for (port, (label, source)) in enumerate(sources)
        if source isa Vector
            names = String[]
            for (k, (time, delta)) in enumerate(source)
                add_block!(system, "$(label)$k", NuriSystem.Step(time, 0.0, delta; zero_crossing=true))
                push!(names, "$(label)$k")
            end
            add_block!(system, "$(label)sum", NuriSystem.Sum(fill(1.0, length(names))))
            for (k, block_name) in enumerate(names)
                connect!(system, (block_name, 1), ("$(label)sum", k))
            end
            connect!(system, ("$(label)sum", 1), ("net", port))
        else
            add_block!(system, label, source)
            connect!(system, (label, 1), ("net", port))
        end
    end
    return system
end

const MODEL_STOP_S = Dict("G1" => 5.0, "G2" => 6.0, "G3" => 6.0)
# 출력: [ω_H, ω_R, X] (센서 H 1행, 센서 R 3행, 클러치 X 5행).
model_outputs(result) = result.outputs["net"][[1, 3, 5], :]

if abspath(PROGRAM_FILE) == @__FILE__
    for name in ("G1", "G2", "G3")
        fine = simulate(build_model(name), DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15); t_end=MODEL_STOP_S[name], n_steps=100)
        reference = model_outputs(fine)
        @printf("%s: 사건 %s\n", name, join([@sprintf("%.4f(%s)", e.time_s, e.block) for e in fine.events], " "))
        for (label, kind) in (("DOPRI5", DormandPrince), ("BDF", BDF))
            for rtol in (1e-6, 1e-9)
                result = simulate(build_model(name), kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=MODEL_STOP_S[name], n_steps=100)
                outputs = model_outputs(result)
                error = maximum(maximum(abs.(outputs[k, :] .- reference[k, :])) / max(maximum(abs, reference[k, :]), 1e-300) for k in 1:2)
                @printf("   %-6s rtol %.0e  오차 %.1e  사건 %d\n", label, rtol, error, length(result.events))
            end
        end
    end
end
