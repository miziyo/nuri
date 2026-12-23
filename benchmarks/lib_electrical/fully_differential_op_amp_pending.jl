# 작업 312d: Fully Differential Op-Amp에서 BDF 첫 걸음 문제로 아직 비교하지 못하는 5사례 (G1b, G1d, G2b, G2c, G4).
# 공통 BDF 시작 걸음이 고쳐지면 이 사례를 `FD_COMPARED_CASES`로 옮기고 이 파일을 지운다.
# 실행: julia --project=. benchmarks/lib_electrical/fully_differential_op_amp_pending.jl
include("fully_differential_op_amp_fixtures.jl")
using .ElectricalFullyDifferentialFixtures
using NuriODE: BDF
using NuriSystem: simulate
using Printf

for name in ("G1b", "G1d", "G2b", "G2c", "G4")
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_311y_$(FD_CSV_NAMES[name]).csv")
    record = fd_simscape_record(path, name)
    times_s = fd_case_times(name)
    try
        result = simulate(fd_case_system(name), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-13);
            t_end=times_s[end], n_steps=length(times_s) - 1)
        voltage, current = fd_errors(name, result.outputs["net"], record)
        @printf("%s voltage=%.3e current=%.3e\n", name, voltage, current)
    catch error
        println(name, " ", sprint(showerror, error))
    end
end
