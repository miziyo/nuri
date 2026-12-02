# Synchronizer를 Nuri 부품 셋 (dog, cone, detent)과 안쪽 마디 sc로 손으로 조립해 Simscape SY1~SY3과 비교한다.
# 실행: julia --project=. prototypes/044-synchronizer/sy_nuri.jl <simscape csv 폴더>
using NuriNetwork
using NuriSystem
using NuriODE
using Printf

# dog 모델 (clutch, backlash, dynamicmodal)에 맞는 Dog Clutch 부품. Synchronizer 기본 매개변수.
function sy_dog(model)
    common = (; shift_linkage=:conserving, ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003,
        back_stop=true, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=100.0)
    if model == "clutch"
        return FrictionDogClutch(; common..., max_torque_N_m=1000.0, mean_radius_m=0.05)
    elseif model == "backlash"
        return BacklashDogClutch(; common...)
    end
    return ModalDogClutch(; ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003, back_stop=true,
        engaged_viscous_N_s_m=100.0)
end

# 중심 매듭 (0)을 뺀 12점 표. `:force` 13점과 같은 곡선이다 (중심 양쪽 기울기가 같다).
function sy_detent()
    ratios = [-1, -5 / 6, -2 / 3, -1 / 2, -1 / 3, -1 / 6, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]
    values = [0, -0.25, -0.75, -1, -0.75, -0.25, 0.25, 0.75, 1, 0.75, 0.25, 0]
    if get(ENV, "SY_FORCE_DETENT", "") == "1"
        return TranslationalDetent(; peak_force_N=500.0, notch_width_m=0.003)
    end
    return TranslationalDetent(; parameterization=:tlu, relative_positions_m=ratios .* 0.0015,
        forces_N=values .* 500.0, interpolation=:linear)
end

function sy_system(name, model)
    network = PhysicalNetwork()
    add_component!(network, "sh", RotationalMotionSensor(), "h", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "h")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "r")
    add_component!(network, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "h", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    add_component!(network, "dog", sy_dog(model), "h", "r", "s")
    add_component!(network, "cone", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003,
        linkage_viscous_N_s_m=0.0), "r", "h", "sc")
    add_component!(network, "det", sy_detent(), "s", "sc")
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "f", NuriSystem.Sum(ones(3)))
    if name == "SY4"
        for (k, (time_s, delta)) in enumerate([(0.0, 300.0), (0.5, 400.0), (2.0, -1500.0)])
            add_block!(system, "f_$k", NuriSystem.Step(time_s, 0.0, delta; zero_crossing=true))
            connect!(system, ("f_$k", 1), ("f", k))
        end
    else
        add_block!(system, "f_1", NuriSystem.Ramp(; slope=800.0, start_time_s=0.0))
        add_block!(system, "f_2", NuriSystem.Ramp(; slope=-800.0, start_time_s=0.9))
        add_block!(system, "f_3", NuriSystem.Step(2.0, 0.0, -1500.0; zero_crossing=true))
        for k in 1:3
            connect!(system, ("f_$k", 1), ("f", k))
        end
    end
    connect!(system, ("f", 1), ("net", 1))
    return system
end

function read_csv(path)
    rows = [parse.(Float64, split(line, ',')) for line in eachline(path) if !isempty(strip(line))]
    return reduce(vcat, permutedims.(rows))
end

folder = ARGS[1]
names = length(ARGS) >= 2 ? split(ARGS[2], ",") : ["SY1", "SY2", "SY3", "SY4"]
models = Dict("SY1" => "clutch", "SY2" => "backlash", "SY3" => "dynamicmodal", "SY4" => "clutch")
for name in names
    model = models[name]
    system = sy_system(name, model)
    result = try
        simulate(system, NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11); t_end=3.0, n_steps=3000)
    catch error
        println(name, " 실패: ", sprint(showerror, error)[1:min(end, 300)])
        continue
    end
    y = result.outputs["net"]
    println("  Nuri 시각 수 ", length(result.t), ", 처음 시각 ", result.t[1:4])
    if name == "SY1"
        println("출력 행 수 ", size(y, 1))
    end
    # 출력: sh (ω, θ), sr (ω, θ), dog X, cone X (부품 추가 순서)
    nuri = hcat(y[1, :], y[3, :], y[5, :], y[6, :])
    simscape = read_csv(joinpath(folder, "sy_$name.csv"))[:, 2:5]
    for i in 1:4
        scale_i = maximum(abs.(simscape[:, i]))
        first_bad = findfirst(abs.(nuri[:, i] .- simscape[:, i]) .> 1e-3 * scale_i)
        if first_bad !== nothing
            @printf("  출력 %d: 처음 차이 > 1e-3 시각 %.4f s (Nuri %.6g, Simscape %.6g)
", i, result.t[first_bad],
                nuri[first_bad, i], simscape[first_bad, i])
        end
    end
    if get(ENV, "SY_ROWS", "") != ""
        for row in parse.(Int, split(ENV["SY_ROWS"], ","))
            @printf("  t %.3f Nuri [%.6g, %.6g, %.6g, %.6g] Simscape [%.6g, %.6g, %.6g, %.6g]
", result.t[row], nuri[row, :]..., simscape[row, :]...)
        end
        println("  사건: ", [(round(event.time_s; digits=6), event.block, event.index) for event in result.events][1:min(end, 30)])
    end
    differences = [maximum(abs.(nuri[:, i] .- simscape[:, i])) / maximum(abs.(simscape[:, i])) for i in 1:4]
    @printf("%s (%s): 끝 Nuri ω_H %.9g ω_R %.9g X1 %.6g X2 %.6g | 상대 차이 [ω_H, ω_R, X1, X2] = %s | 사건 %d\n", name, model,
        nuri[end, 1], nuri[end, 2], nuri[end, 3], nuri[end, 4], join((@sprintf("%.2e", d) for d in differences), ", "),
        length(result.events))
end
