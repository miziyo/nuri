# 055a 시제품: Simscape 결과 (benchmarks/data/simscape_electrical_twoports_A*.csv)를 해석해와 Nuri BDF 1e-10 결과에 비교한다.
include(joinpath(@__DIR__, "circuits.jl"))

function read_simscape(k)
    lines = readlines(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_electrical_twoports_A$k.csv"))
    rows = [parse.(Float64, split(line, ",")) for line in lines[2:end]]
    return reduce(hcat, rows)
end

for k in 1:CIRCUIT_COUNT
    data = read_simscape(k)
    _, values, reference = run_circuit(k, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13))
    simscape = data[2:end, :]
    rows = [row for row in axes(simscape, 1) if !any(isnan, simscape[row, :])]
    simscape_exact = relative_error(simscape[rows, :], reference[rows, :])
    nuri_simscape = relative_error(values[rows, :], simscape[rows, :])
    println("A$k: Simscape−해석해 $(round(simscape_exact; sigdigits=3)), Nuri−Simscape $(round(nuri_simscape; sigdigits=3))")
end
