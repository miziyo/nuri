# 039 시제품 측정: 벤치마크 B1~B4의 한계를 정할 숫자 (명세 표). 사용 (저장소 최상위):
#   BK_DATA=<기준·Simscape CSV 폴더> PROBE_DATA=<backlash_probe_*.csv 폴더> julia --project=. prototypes/039-dog-clutch-models/measure.jl
ENV["BL_BB"] = get(ENV, "BL_BB", "")
include(joinpath(@__DIR__, "bl_models.jl"))
read_table(path) = reduce(hcat, [parse.(Float64, split(line, ",")) for line in readlines(path)[2:end]])

function bk_values(result)
    y = result.outputs["net"]
    return vcat(y[1:1, :], y[3:3, :], y[5:5, :], y[6:6, :])
end
function bk_error(values, reference)
    worst = 0.0
    for k in 1:4
        scale = maximum(abs, reference[k, :])
        if scale == 0
            scale = 1.0
        end
        worst = max(worst, maximum(abs.(values[k, :] .- reference[k, :])) / scale)
    end
    return worst
end

data = ENV["BK_DATA"]
println("== B1, B2, B3 ==")
for name in ("BK1", "BK2", "BK3")
    reference = read_table(joinpath(data, "backlash_dog_clutch_reference_$name.csv"))[2:5, :]
    simscape = read_table(joinpath(data, "simscape_backlash_dog_clutch_$name.csv"))[2:5, :]
    @printf("%s Simscape 대 기준해 %.2e\n", name, bk_error(simscape, reference))
    for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
        line = @sprintf("  %-6s", label)
        for rtol in (1e-6, 1e-8, 1e-10)
            result = simulate(build_bk_system(name), method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=BK_END[name], n_steps=100)
            values = bk_values(result)
            line *= @sprintf("  rtol %.0e: 기준 %.2e Simscape %.2e 사건 %d", rtol, bk_error(values, reference), bk_error(values, simscape), length(result.events))
        end
        println(line)
    end
end

# B4: 검은 상자 시험. 사건 시각과 1e-9 s 안의 기록은 뺀다.
const PROBES = [
    ("K1", false, (z=(:const, 0.012), omega=0.1), (;), 8.0),
    ("L3", false, (z=(:tri, (0.001, 10.0)), omega=0.02), (;), 20.0),
    ("L8", false, (z=(:ramp, 0.002), omega=0.2), (;), 5.0),
    ("D7", true, (force=8.0, omega=0.5, spring=1000.0), (;), 0.5),
    ("D8", true, (force=6.5, omega=0.5, spring=1000.0), (;), 0.5),
    ("E6", true, (force=-50.0,), (init_position=0.01, init_angle=20 * pi / 180), 0.1),
    ("R2", true, (force=50.0, mass=1.0), (stop_damping=10.0,), 0.1),
    ("R4", true, (force=50.0, mass=1.0), (init_angle=25 * pi / 180, stop_damping=10.0), 0.1),
]
println("== B4 ==")
probe_folder = ENV["PROBE_DATA"]
for (name, conserving, probe, extra, t_end) in PROBES
    table = read_table(joinpath(probe_folder, "backlash_probe_$name.csv"))
    line = @sprintf("%s", name)
    for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF))
        clutch = DogBacklashG(DogBacklashP(; conserving, PS_BASE..., extra...))
        result = simulate(probe_system(clutch; probe...), method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end, n_steps=1000)
        keep = away_from_events(table[1, :], result)
        y = result.outputs["net"]
        torque = maximum(abs.(table[2, keep] .- y[1, keep]))
        position = maximum(abs.(table[3, keep] .- y[2, keep]))
        line *= @sprintf("  %s 토크 %.2e X %.2e (뺀 점 %d)", label, torque, position, count(!, keep))
    end
    println(line)
end
let table = read_table(joinpath(probe_folder, "backlash_probe_G1.csv"))
    line = "G1"
    for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF))
        clutch = DogBacklashG(DogBacklashP(; stiffness=100.0, damping=0.1))
        result = simulate(rattle_system(clutch, (:const, 0.012), 80.0), method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=1.0, n_steps=1000)
        keep = away_from_events(table[1, :], result)
        y = result.outputs["net"]
        line *= @sprintf("  %s 토크 %.2e X %.2e (뺀 점 %d)", label, maximum(abs.(table[2, keep] .- y[1, keep])), maximum(abs.(table[3, keep] .- y[2, keep])), count(!, keep))
    end
    println(line)
end
