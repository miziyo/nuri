# 055a 시제품: B1 (해석해) 한계를 정하려고 11개 회로 × 세 방법 × rtol 1e-6, 1e-8, 1e-10 (atol = 1e-3 rtol)을 잰다.
# 희소·조밀 차이와 Simscape 차이 (rtol 1e-10)도 쓴다.
include(joinpath(@__DIR__, "circuits.jl"))
include(joinpath(@__DIR__, "compare_simscape.jl"))  # read_simscape (비교 줄도 다시 찍는다)

using Printf
for k in 1:CIRCUIT_COUNT
    cells = String[]
    for (name, method_type) in (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))
        errs = Float64[]
        for rtol in (1e-6, 1e-8, 1e-10)
            _, values, reference = run_circuit(k, method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol))
            push!(errs, relative_error(values, reference))
        end
        push!(cells, join([@sprintf("%.2e", e) for e in errs], ", "))
    end
    simscape = read_simscape(k)[2:end, :]
    rows = [row for row in axes(simscape, 1) if !any(isnan, simscape[row, :])]
    b2 = Float64[]
    sparse_dense = 0.0
    for method_type in (DormandPrince, BDF, NDF)
        method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        _, dense_values, _ = run_circuit(k, method; solver=:dense)
        _, sparse_values, _ = run_circuit(k, method; solver=:sparse)
        push!(b2, relative_error(dense_values[rows, :], simscape[rows, :]))
        sparse_dense = max(sparse_dense, maximum(abs, dense_values - sparse_values) / max(1, maximum(abs, dense_values)))
    end
    println("| A$k | ", join(cells, " | "), " | ", join([@sprintf("%.2e", e) for e in b2], ", "), " | ", @sprintf("%.1e", sparse_dense), " |")
end
