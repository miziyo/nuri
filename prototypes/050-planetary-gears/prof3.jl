include("nuri_proto.jl")
using Profile
system, _ = nuri_system("RV1")
method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
simulate(system, method; t_end=4.0, n_steps=200)
Profile.clear()
@profile for _ in 1:20
    simulate(system, method; t_end=4.0, n_steps=200)
end
data, lidict = Profile.retrieve()
counts = Dict{String, Int}()
# 백트레이스마다 맨 위 프레임이 promotion.jl == 이면 그 위 Nuri 프레임 셋을 센다.
i = 1
while i <= length(data)
    j = i
    while j <= length(data) && data[j] != 0
        j += 1
    end
    frames = [lidict[ip] for ip in data[i:j-1]]
    flat = reduce(vcat, frames; init=Base.StackTraces.StackFrame[])
    if !isempty(flat) && string(flat[1].file) == "promotion.jl" || (!isempty(flat) && endswith(string(flat[1].file), "promotion.jl"))
        key = join([string(f.func, ":", basename(string(f.file)), ":", f.line) for f in flat[2:min(end, 5)]], " <- ")
        counts[key] = get(counts, key, 0) + 1
    end
    global i = j + 1
end
for (k, v) in sort(collect(counts); by=last, rev=true)[1:min(end, 6)]
    println(v, "  ", k)
end
