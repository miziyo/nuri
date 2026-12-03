# Double-Sided Synchronizer를 Nuri 부품 다섯 (dog A, dog B, cone A, cone B, detent)과 안쪽 마디 sc로 손으로 조립해
# Simscape DS1~DS3 (ds_probe.m)과 비교한다. 실행: julia --project=<저장소> ds_nuri.jl <simscape csv 폴더> [DS1,DS2,DS3]
using NuriNetwork
using NuriSystem
using NuriODE
using Printf

if !@isdefined(sy_detent)
    include(joinpath(@__DIR__, "sy_nuri_defs.jl"))
end

# Simscape: A는 direction −1, B는 +1, back_stop 없음, dog visc_fric_transl/2 (dynamicmodal의 engaged/disengaged는 그대로).
function ds_dog(model, direction; initial_engaged=false, initial_position_m=0.0)
    common = (; shift_linkage=:conserving, ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003,
        back_stop=false, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=50.0, direction,
        initial_position_m)
    if model == "clutch"
        return FrictionDogClutch(; common..., max_torque_N_m=1000.0, mean_radius_m=0.05, initial_engaged)
    elseif model == "backlash"
        return BacklashDogClutch(; common...)
    end
    return ModalDogClutch(; ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003, back_stop=false,
        engaged_viscous_N_s_m=100.0, direction, initial_position_m)
end

function ds_system(model)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "ha", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "sb", RotationalMotionSensor(), "hb", "ground")
    add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "ha")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=-10.0), "hb")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "r")
    add_component!(network, "da", RotationalDamper(; damping_N_m_s_rad=0.05), "ha", "ground")
    add_component!(network, "db", RotationalDamper(; damping_N_m_s_rad=0.05), "hb", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    # 부품 순서는 046 합성 부품과 같다: dog A, cone A, dog B, cone B, detent (출력 7행 X1, 8행 X2).
    add_component!(network, "dog_a", ds_dog(model, :negative), "ha", "r", "s")
    add_component!(network, "cone_a", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003, back_stop=false,
        linkage_viscous_N_s_m=0.0, direction=:negative), "r", "ha", "sc")
    add_component!(network, "dog_b", ds_dog(model, :positive), "hb", "r", "s")
    add_component!(network, "cone_b", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003, back_stop=false,
        linkage_viscous_N_s_m=0.0, direction=:positive), "r", "hb", "sc")
    add_component!(network, "det", sy_detent(), "s", "sc")
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    add_component!(network, "ms", TranslationalMotionSensor(), "s", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "f", NuriSystem.Sum(ones(4)))
    add_block!(system, "f_1", NuriSystem.Ramp(; slope=800.0, start_time_s=0.0))
    add_block!(system, "f_2", NuriSystem.Ramp(; slope=-800.0, start_time_s=0.9))
    add_block!(system, "f_3", NuriSystem.Step(1.5, 0.0, -1500.0; zero_crossing=true))
    add_block!(system, "f_4", NuriSystem.Step(2.5, 0.0, 780.0; zero_crossing=true))
    for k in 1:4
        connect!(system, ("f_$k", 1), ("f", k))
    end
    connect!(system, ("f", 1), ("net", 1))
    return system
end

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ARGS[1]
    names = length(ARGS) >= 2 ? split(ARGS[2], ",") : ["DS1", "DS2", "DS3"]
    models = Dict("DS1" => "clutch", "DS2" => "backlash", "DS3" => "dynamicmodal")
    for name in names
        result = try
            simulate(ds_system(models[name]), NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11); t_end=3.0, n_steps=3000)
        catch error
            println(name, " 실패: ", first(sprint(showerror, error), 300))
            continue
        end
        y = result.outputs["net"]
        # 출력 행: sa (ω, θ), sr (ω, θ), sb (ω, θ), dog_a X, cone_a X, dog_b X, cone_b X, ms (v, x)
        nuri = hcat(y[1, :], y[3, :], y[5, :], y[7, :], y[8, :], y[12, :])
        simscape = sy_read_csv(joinpath(folder, "ds_$name.csv"))[:, 2:7]
        differences = [maximum(abs.(nuri[:, i] .- simscape[:, i])) / maximum(abs.(simscape[:, i])) for i in 1:6]
        @printf("%s (%s): 끝 Nuri ω_HA %.9g ω_R %.9g ω_HB %.9g X1 %.6g X2 %.6g | 상대 차이 %s | 사건 %d\n", name, models[name],
            nuri[end, 1], nuri[end, 2], nuri[end, 3], nuri[end, 4], nuri[end, 5],
            join((@sprintf("%.2e", d) for d in differences), ", "), length(result.events))
        for i in 1:6
            scale = maximum(abs.(simscape[:, i]))
            first_bad = findfirst(abs.(nuri[:, i] .- simscape[:, i]) .> 1e-3 * scale)
            if first_bad !== nothing
                @printf("  출력 %d: 처음 차이 > 1e-3 시각 %.4f s (Nuri %.6g, Simscape %.6g)\n", i, result.t[first_bad],
                    nuri[first_bad, i], simscape[first_bad, i])
            end
        end
    end
end
