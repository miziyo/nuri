using Printf
include(joinpath(@__DIR__, "..", "046-synchronizer", "reference.jl"))
# 1. 기록 개수와 상관없는 끝 값
for (label, m) in (("BDF", BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)), ("NDF", NDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)),
        ("DOPRI5", DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15)))
    a = simulate(sy_system("SY1", "clutch"), m; t_end=1.1, n_steps=11).outputs["net"][:, end]
    b = simulate(sy_system("SY1", "clutch"), m; t_end=1.1, n_steps=1100).outputs["net"][:, end]
    println("records ", label, " equal=", a == b, " maxdiff=", maximum(abs.(a .- b)))
end
# 2. DS2, SY2 rtol 1e-11, 1e-12 기준해 오차
for name in ("DS2", "SY2")
    reference = sy_read_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "synchronizer_reference_$name.csv"))[:, 2:end]
    for (label, t) in (("BDF", BDF), ("NDF", NDF)), rtol in (1e-11, 1e-12)
        _, c = sy_columns(name, t(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol), 300)
        e = maximum(maximum(abs.(c[:, i] .- reference[:, i])) / maximum(abs.(reference[:, i])) for i in axes(reference, 2))
        @printf("%s %s %.0e: %.2e\n", name, label, rtol, e)
    end
end
# 3. SY1 0~0.03 s (첫 사건 전) ω 오차, 기록 30개
ref = simulate(sy_system("SY1", "clutch"), DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16); t_end=0.03, n_steps=30).outputs["net"]
for (label, t) in (("BDF", BDF), ("NDF", NDF))
    parts = String[]
    for rtol in (1e-10, 1e-11, 1e-12, 1e-13)
        y = simulate(sy_system("SY1", "clutch"), t(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=0.03, n_steps=30).outputs["net"]
        e = maximum(maximum(abs.(y[i, :] .- ref[i, :])) / max(maximum(abs.(ref[i, :])), 1.0) for i in (1, 3))
        push!(parts, @sprintf("%.0e:%.1e", rtol, e))
    end
    println("smooth ", label, " ", join(parts, " "))
end
