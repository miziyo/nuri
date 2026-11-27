# 시제품 018: 줄 진자 블록을 기준해와 비교한다.
# 사용 (저장소 최상위): julia --project=. prototypes/018-rope-pendulum/pendulum_check.jl 기준해폴더
include(joinpath(@__DIR__, "rope_pendulum_block.jl"))
using .RopePendulumProto
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf

folder = ARGS[1]
rows = [split(line, ",") for line in readlines(joinpath(folder, "c21_pendulum_events.csv"))[2:end]]
reference_time(kind, n=1) = parse(Float64, [r for r in rows if r[1] == kind][n][2])
f_ref = reference_time("F")
s_ref = reference_time("S")
stop_ref = reference_time("stop")
apex_ref = [parse(Float64, r[2]) for r in rows if r[1] == "apex"]
gammas = [parse(Float64, split(line, ",")[4]) for line in readlines(joinpath(folder, "c21_pendulum_kick.csv"))[2:end]]

function pendulum_system(; options...)
    system = BlockSystem()
    add_block!(system, "pendulum", RopePendulum(; options...))
    return system
end

function stop_time(result)
    for event in result.events
        if event.block == "pendulum" && event.index == 3 && abs(event.outputs["pendulum"][5]) <= pi / 10 && event.outputs["pendulum"][8] == 1.0
            return event.time_s
        end
    end
    return NaN
end

println("기준: F $(f_ref), S $(s_ref), 정지 $(stop_ref), 꼭대기 $(length(apex_ref))개")
for (name, make) in (("dopri5", r -> DormandPrince(; relative_tolerance=r, absolute_tolerance=1e-3r)),
        ("bdf", r -> BDF(; relative_tolerance=r, absolute_tolerance=1e-3r)), ("ndf", r -> NDF(; relative_tolerance=r, absolute_tolerance=1e-3r)))
    for rtol in (1e-6, 1e-8, 1e-10)
        start = time()
        result = simulate(pendulum_system(), make(rtol); t_end=10.0, n_steps=1000)
        elapsed = time() - start
        f = event_times(result, "pendulum"; index=1)
        s = event_times(result, "pendulum"; index=2)
        apex = event_times(result, "pendulum"; index=3)
        apex_swing = [e.time_s for e in result.events if e.block == "pendulum" && e.index == 3]
        @printf("%-6s rtol=%.0e F %d err %.2e | S %d err %.2e | 꼭대기 %d 최대 err %.2e | 정지 err %.2e | %.3f s\n", name, rtol,
            length(f), abs(f[1] - f_ref), length(s), abs(s[1] - s_ref), length(apex),
            length(apex) == length(apex_ref) ? maximum(abs.(apex .- apex_ref)) : NaN, abs(stop_time(result) - stop_ref), elapsed)
    end
end
