# 046 처음 상태 시험 (init_probe.m)의 Nuri 손 조립. SI1, SI2 (Synchronizer backlash, dynamicmodal의 locked), DI1~DI4 (Double-Sided A/B 잠김).
# 실행: julia --project=<저장소> init_nuri.jl <init_*.csv 폴더> [이름,...]
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "sy_nuri.jl"))
include(joinpath(@__DIR__, "ds_nuri.jl"))

function add_sources!(system, sources)
    add_block!(system, "f", NuriSystem.Sum(ones(length(sources))))
    for (k, (kind, time_s, value)) in enumerate(sources)
        if kind == :step
            add_block!(system, "f_$k", NuriSystem.Step(time_s, 0.0, value; zero_crossing=true))
        else
            add_block!(system, "f_$k", NuriSystem.Ramp(; slope=value, start_time_s=time_s))
        end
        connect!(system, ("f_$k", 1), ("f", k))
    end
    connect!(system, ("f", 1), ("net", 1))
    return system
end

function si_system(name)
    model = name == "SI1" ? "backlash" : "dynamicmodal"
    dog_x = name in ("SI3", "SI4") ? 0.014 : 0.015
    network = PhysicalNetwork()
    add_component!(network, "sh", RotationalMotionSensor(), "h", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=10.0), "h")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=10.0), "r")
    add_component!(network, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "h", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    add_component!(network, "dog", sy_dog(model; initial_position_m=dog_x), "h", "r", "s")
    add_component!(network, "cone", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003,
        linkage_viscous_N_s_m=0.0, initial_state=:locked, initial_position_m=0.0032), "r", "h", "sc")
    add_component!(network, "det", sy_detent(dog_x - 0.0032), "s", "sc")
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return add_sources!(system, [(:step, 0.5, -780.0)])
end

const DI_CASES = Dict(
    "DI1" => (side=:a, dog_locked=true, dog_x=-0.015, cone_x=-0.0032, speeds=(10.0, 10.0, -10.0), sources=[(:step, 0.5, 780.0)]),
    "DI2" => (side=:a, dog_locked=false, dog_x=-0.0042, cone_x=-0.0035, speeds=(10.0, 10.0, -10.0),
        sources=[(:step, 0.0, -450.0), (:ramp, 0.5, -800.0), (:ramp, 0.8, 800.0)]),
    "DI3" => (side=:b, dog_locked=false, dog_x=0.0042, cone_x=0.0035, speeds=(20.0, 10.0, 10.0),
        sources=[(:step, 0.0, 450.0), (:ramp, 0.5, 800.0), (:ramp, 0.8, -800.0)]),
    "DY1" => (side=:a, dog_locked=true, dog_x=0.0, cone_x=-0.0035, speeds=(10.0, 10.0, 10.0), sources=[(:step, 0.5, 300.0)]),
    "DY2" => (side=:a, dog_locked=false, dog_x=0.0, cone_x=-0.0035, speeds=(10.0, 10.0, 10.0), sources=[(:step, 0.5, 300.0)]),
    "DY4" => (side=:b, dog_locked=false, dog_x=0.0, cone_x=0.0035, speeds=(10.0, 10.0, 10.0), sources=[(:step, 0.5, 300.0)]),
    "DY5" => (side=:b, dog_locked=true, dog_x=0.0, cone_x=0.0035, speeds=(10.0, 10.0, 10.0), sources=[(:step, 0.5, 300.0)]),
    "DI4" => (side=:b, dog_locked=true, dog_x=0.015, cone_x=0.0032, speeds=(20.0, 10.0, 10.0), sources=[(:step, 0.5, -780.0)]),
)

function di_system(name)
    case = DI_CASES[name]
    cone_a_state = case.side == :a ? :locked : :unlocked
    cone_b_state = case.side == :b ? :locked : :unlocked
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "ha", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "sb", RotationalMotionSensor(), "hb", "ground")
    add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=case.speeds[1]), "ha")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=case.speeds[3]), "hb")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=case.speeds[2]), "r")
    add_component!(network, "da", RotationalDamper(; damping_N_m_s_rad=0.05), "ha", "ground")
    add_component!(network, "db", RotationalDamper(; damping_N_m_s_rad=0.05), "hb", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    add_component!(network, "dog_a", ds_dog("clutch", :negative; initial_engaged=case.dog_locked && case.side == :a,
        initial_position_m=case.dog_x), "ha", "r", "s")
    add_component!(network, "cone_a", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003, back_stop=false,
        linkage_viscous_N_s_m=0.0, direction=:negative, initial_state=cone_a_state, initial_position_m=case.cone_x), "r", "ha", "sc")
    add_component!(network, "dog_b", ds_dog("clutch", :positive; initial_engaged=case.dog_locked && case.side == :b,
        initial_position_m=case.dog_x), "hb", "r", "s")
    add_component!(network, "cone_b", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003, back_stop=false,
        linkage_viscous_N_s_m=0.0, direction=:positive, initial_state=cone_b_state, initial_position_m=case.cone_x), "r", "hb", "sc")
    add_component!(network, "det", sy_detent(case.dog_x - case.cone_x), "s", "sc")
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return add_sources!(system, case.sources)
end

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ARGS[1]
    names = length(ARGS) >= 2 ? split(ARGS[2], ",") : ["SI1", "SI2", "DI1", "DI2", "DI3", "DI4"]
    for name in names
        system = startswith(name, "SI") ? si_system(name) : di_system(name)
        result = try
            simulate(system, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15); t_end=3.0, n_steps=3000)
        catch error
            println(name, " 실패: ", first(sprint(showerror, error), 300))
            continue
        end
        y = result.outputs["net"]
        nuri = startswith(name, "SI") ? hcat(y[1, :], y[3, :], y[5, :], y[6, :]) : hcat(y[1, :], y[3, :], y[5, :], y[7, :], y[8, :])
        simscape = sy_read_csv(joinpath(folder, "init_$name.csv"))[:, 2:end]
        differences = [maximum(abs.(nuri[:, i] .- simscape[:, i])) / maximum(abs.(simscape[:, i])) for i in axes(simscape, 2)]
        @printf("%s: 끝 Nuri %s | 상대 차이 %s | 사건 %d\n", name, join((@sprintf("%.9g", v) for v in nuri[end, :]), ", "),
            join((@sprintf("%.2e", d) for d in differences), ", "), length(result.events))
        for i in axes(simscape, 2)
            scale = maximum(abs.(simscape[:, i]))
            first_bad = findfirst(abs.(nuri[:, i] .- simscape[:, i]) .> 1e-3 * scale)
            if first_bad !== nothing
                @printf("  출력 %d: 처음 차이 > 1e-3 시각 %.4f s (Nuri %.6g, Simscape %.6g)\n", i, result.t[first_bad],
                    nuri[first_bad, i], simscape[first_bad, i])
            end
        end
    end
end
