# 055b 시제품: 회로 C1~C5의 기준해 대비 오차 (rtol 1e-6, 1e-8, 1e-10, atol 1e-3 rtol)와
# rtol 1e-10에서 Simscape 대비 차이를 잰다. 한계값을 정할 때 쓴다.
# 사용: julia --project=. prototypes/055b-electrical/measure.jl
using DelimitedFiles
using Printf
include(joinpath(@__DIR__, "circuits.jl"))

data_dir = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
read_rows(path) = permutedims(readdlm(path, ',', Float64; skipstart=1)[:, 2:end])
for k in 1:CIRCUIT_COUNT
    reference = read_rows(joinpath(data_dir, "electrical_variable_reference_C$k.csv"))
    simscape = read_rows(joinpath(data_dir, "simscape_electrical_variable_C$k.csv"))
    for (name, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
        errors = Float64[]
        simscape_error = NaN
        for rtol in (1e-6, 1e-8, 1e-10)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            _, values, _ = run_circuit(k, method)
            push!(errors, relative_error(values, reference))
            if rtol == 1e-10
                simscape_error = relative_error(values, simscape)
            end
        end
        @printf("C%d %-6s %.2e %.2e %.2e | simscape %.2e\n", k, name, errors..., simscape_error)
    end
end
