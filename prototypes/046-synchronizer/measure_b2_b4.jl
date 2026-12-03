# 046 B2 (rtol 1e-10 결과 대 Simscape CSV 301개)와 B4 (처음 상태 시험 대 Simscape 3001개) 측정.
# 실행: julia --project=<저장소> measure_b2_b4.jl <init csv 폴더>
using Printf
include(joinpath(@__DIR__, "reference.jl"))
include(joinpath(@__DIR__, "init_nuri.jl"))
relative(a, b) = maximum(maximum(abs.(a[:, i] .- b[:, i])) / maximum(abs.(b[:, i])) for i in axes(b, 2))
data = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
for name in ["SY1", "SY2", "SY3", "SY4", "SY5", "SY6", "DS1", "DS2", "DS3"]
    simscape = sy_read_csv(joinpath(data, "simscape_synchronizer_$name.csv"))[:, 2:end]
    values = String[]
    for method_type in (DormandPrince, BDF, NDF)
        result, columns = sy_columns(name, method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13), 300)
        push!(values, @sprintf("%.2e", relative(columns, simscape)))
    end
    println("B2 ", name, " ", join(values, ", "))
end
for name in ["SI1", "SI3", "SI4", "DY1", "DY2", "DY4", "DY5"]
    simscape = sy_read_csv(joinpath(ARGS[1], "init_$name.csv"))[:, 2:end]
    values = String[]
    for method_type in (DormandPrince, BDF)
        system = startswith(name, "SI") ? si_system(name) : di_system(name)
        result = simulate(system, method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=3.0, n_steps=3000)
        y = result.outputs["net"]
        columns = startswith(name, "SI") ? hcat(y[1, :], y[3, :], y[5, :], y[6, :]) : hcat(y[1, :], y[3, :], y[5, :], y[7, :], y[8, :])
        push!(values, @sprintf("%.2e (사건 %d)", relative(columns, simscape), length(result.events)))
    end
    println("B4 ", name, " ", join(values, ", "))
end
