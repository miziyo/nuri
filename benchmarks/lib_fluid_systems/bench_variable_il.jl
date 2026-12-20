# 회전축과 두 저수조를 연결한 가변 용량 펌프·모터의 CLI 회로를 검증한다.
module VariableILBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

# MATLAB R2026a에서 만든 두 저수조·회전축 회로와 같은 TOML 사례를 실행한다.
# 유량과 토크를 각 신호의 최대 절댓값으로 정규화한다. 영점도 빠짐없이 포함한다.
@testset "503b 가변 용량 펌프·모터 (IL)" begin
    for name in ("Pump", "Motor")
        file = "variable_$(lowercase(name))_il.toml"
        example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file)
        result = run_case(load_case(example))
        path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_variable_il_$name.csv")
        rows = readlines(path)[2:end]
        @test length(rows) == 101
        @test size(result.outputs["net"]) == (2, length(rows))
        reference = zeros(2, length(rows))
        for (i, row) in enumerate(rows)
            t, flow, torque = parse.(Float64, split(row, ','))
            @test result.t[i] ≈ t
            reference[:, i] .= (flow, torque)
        end
        for (k, signal) in enumerate(("mdot_A", "torque_R"))
            difference = result.outputs["net"][k, :] - reference[k, :]
            error_ratio = maximum(abs, difference) / maximum(abs, reference[k, :])
            println("VARIABLE_IL $name $signal simscape=$error_ratio")
            @test error_ratio <= 1e-8
        end
    end
end

end
