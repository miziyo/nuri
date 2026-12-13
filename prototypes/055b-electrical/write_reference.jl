# 055b 시제품: 시험 회로 C1~C5의 기준해를 기록 시각 101개에서 CSV로 쓴다.
# 사용: julia --project=. prototypes/055b-electrical/write_reference.jl
# 출력: benchmarks/data/electrical_variable_reference_C<k>.csv (열 t_s, y1, y2, ...)
using Printf
include(joinpath(@__DIR__, "circuits.jl"))

for k in 1:CIRCUIT_COUNT
    _, _, t_end, exact = circuit(Val(k))
    times = collect(range(0, t_end; length=101))
    rows = map(exact, times)
    path = joinpath(@__DIR__, "..", "..", "benchmarks", "data", "electrical_variable_reference_C$k.csv")
    open(path, "w") do io
        println(io, join(["t_s"; ["y$j" for j in eachindex(rows[1])]], ","))
        for (t, row) in zip(times, rows)
            println(io, join([@sprintf("%.17e", value) for value in [t; row]], ","))
        end
    end
    println("C$k: ", path)
end
