# SY2: BDF rtol 1e-11, 1e-12와 DOPRI5 rtol 1e-12의 오차 (DOPRI5 rtol 1e-13 대비)를 0.01 s마다 0~1.2 s 출력한다.
# 내부 상태 전체 (회로망 상태 벡터)도 비교한다. 실행: julia --project=. error_growth.jl
using Printf
include(joinpath(@__DIR__, "..", "046-synchronizer", "reference.jl"))
function run(method)
    result = simulate(sy_system(get(ARGS, 1, "SY2"), get(ARGS, 2, "backlash")), method; t_end=1.2, n_steps=120)
    return result
end
reference = run(DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16))
cases = [("BDF11", BDF(; relative_tolerance=1e-11, absolute_tolerance=1e-14)), ("BDF12", BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)),
    ("DOP12", DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))]
results = [(label, run(m)) for (label, m) in cases]
println("states field names: ", propertynames(reference))
y_ref = reference.outputs["net"]
@printf("%6s %s\n", "t", join(([label * " ω_H  ω_R  X1  X2" for (label, _) in results]), " | "))
for k in 1:121
    parts = String[]
    for (label, r) in results
        y = r.outputs["net"]
        push!(parts, join((@sprintf("%.0e", abs(y[i, k] - y_ref[i, k]) / max(maximum(abs.(y_ref[i, :])), 1e-300)) for i in (1, 3, 5, 6)), " "))
    end
    if k % 5 == 1 || 60 <= k <= 75
        @printf("%6.2f %s\n", reference.t[k], join(parts, " | "))
    end
end
