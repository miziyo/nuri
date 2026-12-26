# 작업 공간 수식이 있는 최대 시간 간격을 초 단위로 읽는다.
module MaximumStepTests

using Test
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function step(text; model="Test")
    warnings = String[]
    names = Dict{String, Examples.ExpressionValue}("frequency" => 250.0)
    netlist = (; model, workspace=names, settings=Dict("MaxStep" => text))
    result = Examples.example_maximum_step(netlist, warnings)
    return result, length(warnings)
end

@testset "최대 시간 간격의 식과 기존 상한" begin
    @test step("0.002") == (0.002, 0)
    @test step("1e-4") == (1e-4, 0)
    @test step("0") == (0.0, 0)
    @test step("1/frequency/10") == (0.0004, 0)
    @test step("1/5e3/21") == (1/5e3/21, 0)
    @test step("auto") == (Inf, 0)
    @test step("Inf") == (Inf, 0)
    @test step("unknown") == (Inf, 1)
    @test step("[1,2]") == (Inf, 1)
    name = "ConfiguringAngleDependentBrakeIrregularity"
    @test step("auto"; model=name) == (2e-3, 0)
    @test step("1/100"; model=name) == (2e-3, 0)
    @test step("1/1000"; model=name) == (1e-3, 0)
end

end
