# 한 값, 배열, 함수 호출을 같은 구문으로 적는 부품의 첨자 처리.
module ComponentIndexTests

using Test
include("SimscapeExamples.jl")
const Examples = SimscapeExamples
const Syntax = Examples.SscSyntax

function expression(text)
    reader = Syntax.SscReader(Syntax.ssc_tokens(text), 1)
    return Syntax.read_expression!(reader)
end

@testset "한 값의 첨자와 함수 호출" begin
    names = Dict{String, Any}("gain" => 4.5, "table" => [1.0 2.0; 3.0 4.0], "mark" => Examples.SscText("state"))
    scope = Examples.SscEnvironment(names, nothing, nothing)
    for evaluate in (Examples.evaluate_reference, Examples.evaluate_node)
        @test evaluate(expression("gain(1)"), scope) == 4.5
        @test evaluate(expression("gain(1, 1)"), scope) == 4.5
        @test evaluate(expression("gain(end)"), scope) == 4.5
        @test evaluate(expression("gain(end, end)"), scope) == 4.5
        @test only(evaluate(expression("gain(:)"), scope)) == 4.5
        @test evaluate(expression("mark(1)"), scope).text == "state"
        @test evaluate(expression("table(1, end)"), scope) == 2.0
        @test evaluate(expression("table(2)"), scope) == 3.0
        @test evaluate(expression("sin(0)"), scope) == 0.0
        @test_throws ArgumentError evaluate(expression("gain(0)"), scope)
        @test_throws ArgumentError evaluate(expression("gain(2)"), scope)
        @test_throws ArgumentError evaluate(expression("gain(1, 2)"), scope)
        @test_throws BoundsError evaluate(expression("gain(table(3, 1))"), scope)
    end
end

end
