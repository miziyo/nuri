# 049 조사: 세 방법의 모드 전환 순서를 맞춰 보고 짝이 없는 전환만 출력한다.
# 실행: FIX_B=1 julia --project=<wt049> seqdiff.jl SY2 1e-8 [띠 바닥]
const MODE_LOG = Any[]
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath("C:/Users/USER/Desktop/julia/benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
NuriNetwork.CONE_FIX_B[] = get(ENV, "FIX_B", "0") == "1"
isdefined(NuriNetwork, :DOG_FIX_B) && (NuriNetwork.DOG_FIX_B[] = get(ENV, "FIX_B", "0") == "1")
name = ARGS[1]
rtol = parse(Float64, ARGS[2])
NuriNetwork.CONE_BAND_FLOOR[] = length(ARGS) >= 3 ? parse(Float64, ARGS[3]) : 0.0
logs = Dict{String,Vector{Any}}()
for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    empty!(MODE_LOG)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
    result = simulate(build_synchronizer_system(name), method; t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
    entries = [e for e in MODE_LOG if e[4] != e[5]]
    logs[label] = entries
    println(label, " events ", length(result.events), " mode changes ", length(entries))
end
labels = ["DOPRI5", "BDF", "NDF"]
for label in labels
    others = [l for l in labels if l != label]
    for entry in logs[label]
        t, component, guard, old, new, kind = entry
        missing_in = String[]
        for other in others
            found = any(e -> e[2] == component && e[4] == old && e[5] == new && abs(e[1] - t) < 2e-2, logs[other])
            if !found
                push!(missing_in, other)
            end
        end
        if !isempty(missing_in)
            @printf("%-6s t=%.6f comp=%d guard=%d %d -> %d %-8s missing in %s\n", label, t, component, guard, old, new, string(kind), join(missing_in, ","))
        end
    end
end
