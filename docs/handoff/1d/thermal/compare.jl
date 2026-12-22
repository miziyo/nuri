# 저장소 루트에서 실행한다. 설계 조건은 MATLAB 회로의 입력 7개뿐이다.
using Test
include(joinpath(@__DIR__, "..", "..", "..", "..", "benchmarks", "lib_fluid_systems", "bench_refrigeration_cycle_thermal.jl"))
const Thermal = RefrigerationThermalComparison

function compare_file(io, k, speed)
    result = Thermal.thermal_case(k, speed, "dense")
    name, reference = Thermal.thermal_reference(k, speed)
    predicted = result.outputs["net"]
    for (index, column) in enumerate((2, 3, 4, 6))
        signal = ("Qc", "Qe", "Pwr", "mdot")[index]
        scale = maximum(abs, reference[column, :])
        difference = abs.(predicted[index, :] - reference[column, :])
        worst = argmax(difference)
        threshold = scale == 0 ? 1e-10 : 1e-7
        metric = scale == 0 ? "absolute" : "relative"
        error = scale == 0 ? difference[worst] : difference[worst] / scale
        status = error < threshold ? "pass" : "below_target"
        record = (name, k, speed, signal, result.t[worst], predicted[index, worst],
            reference[column, worst], difference[worst], metric, error, threshold, status)
        println(io, join(record, ','))
    end
end

open(joinpath(@__DIR__, "comparison.csv"), "w") do io
    println(io, "file,case,speed,signal,worst_s,predicted,simscape,absolute_gap,metric,error,criterion,status")
    for k in 1:5
        compare_file(io, k, 1.0)
    end
    for k in (1, 5), speed in (0.5, 1.25, 0.0)
        compare_file(io, k, speed)
    end
end
