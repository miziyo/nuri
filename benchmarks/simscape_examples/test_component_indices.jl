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

@testset "스칼라와 배열의 크기" begin
    names = Dict{String, Any}("gain" => 4.5, "table" => [1.0 2.0 3.0; 4.0 5.0 6.0])
    scope = Examples.SscEnvironment(names, nothing, nothing)
    evaluate(text) = Examples.evaluate_node(expression(text), scope)
    @test evaluate("size(gain)") == [1.0 1.0]
    @test evaluate("length(table)") == 3.0
    @test evaluate("numel(table)") == 6.0
    @test evaluate("size(table)") == [2.0 3.0]
    @test evaluate("size(table, 1)") == 2.0
    @test evaluate("size(table, 2)") == 3.0
    @test evaluate("size(table, 3)") == 1.0
    @test evaluate("ones(size(table))") == ones(2, 3)
    @test evaluate("zeros(size(gain))") == 0.0
    @test evaluate("zeros(2)") == zeros(2, 2)
    @test evaluate("zeros(2, 3)") == zeros(2, 3)
    @test evaluate("repmat(gain, size(table))") == fill(4.5, 2, 3)
    @test evaluate("repmat(table, 2, 1)") == repeat(names["table"], 2, 1)
    @test evaluate("table.^2.*table") == names["table"] .^ 3
    @test evaluate("table.^2 .* table") == names["table"] .^ 3
    @test evaluate("table*table'") == names["table"] * names["table"]'
    @test evaluate("2.e-3") == 0.002
    @test evaluate("2.") == 2.0
    @test evaluate(".25") == 0.25
    @test evaluate("2.*3") == 6.0
    @test expression("2./3").args[1] == "./"
    tokens = Syntax.ssc_tokens("2.^3")
    @test last(tokens).kind == :newline
    @test [token.text for token in tokens[1:end-1]] == ["2", ".^", "3"]
    @test_throws ArgumentError evaluate("size(table, 0)")
    @test_throws ArgumentError evaluate("zeros(1.5, 1)")
    @test evaluate("ones([2, 3, 4])") == ones(2, 3, 4)
    @test evaluate("reshape(table, 3, 2)") == [1.0 5.0; 4.0 3.0; 2.0 6.0]
    @test evaluate("reshape(table, [1, 6])") == [1.0 4.0 2.0 5.0 3.0 6.0]
    @test evaluate("size(repmat(table, 1, 1, 3))") == [2.0 3.0 3.0]
    @test evaluate("numel(repmat(table, 1, 1, 3))") == 18.0
    @test evaluate("reshape(repmat(table, 1, 1, 2), 2, 6)") == hcat(names["table"], names["table"])
    @test_throws ArgumentError evaluate("ones([2; 3])")
    @test_throws ArgumentError evaluate("reshape(table, 2, 4)")
end

@testset "신호 벡터의 최솟값과 최댓값" begin
    names = Dict{String, Any}("signal" => Examples.SscText("port"))
    scope = Examples.SscEnvironment(names, nothing, nothing)
    evaluate(text) = Examples.evaluate_node(expression(text), scope)
    @test evaluate("max(signal)").text == "port"
    @test evaluate("min(signal, 2)").text == "min(port, 2.0)"
    @test evaluate("max(signal, [1, 2])")[2].text == "max(port, 2.0)"
    @test evaluate("min([1, 2], signal)")[1].text == "min(1.0, port)"
    @test evaluate("max([1, signal])").text == "max(1.0, port)"
    @test evaluate("min([signal; 3])").text == "min(port, 3.0)"
    @test evaluate("max([1, signal], 2)")[1] == 2
    @test evaluate("max([1, signal], 2)")[2].text == "max(port, 2.0)"
    @test evaluate("min([1, 3], 2)") == [1.0 2.0]
end

@testset "매개변수의 유한성" begin
    names = Dict{String, Any}("signal" => Examples.SscText("port"), "table" => [NaN 1.0; -Inf 0.0])
    scope = Examples.SscEnvironment(names, nothing, nothing)
    evaluate(text) = Examples.evaluate_node(expression(text), scope)
    @test evaluate("isfinite(2)")
    @test !evaluate("isfinite(Inf)")
    @test evaluate("isfinite(table)") == [false true; false true]
    @test !evaluate("all(isfinite(table))")
    @test_throws ArgumentError evaluate("isfinite(signal)")
    @test_throws ArgumentError evaluate("isfinite(1, 2)")
end

@testset "여러 단자에 접지와 같은 신호를 복제" begin
    library = Examples.SscLibrary(String[])
    instance = (library=library, terminals=Examples.SscTerminal[], passed=Set{String}())
    pins = [Examples.SscTerminal("pin$i", "p", "signal", false) for i in 1:3]
    source = Examples.SscTerminal("source", "v", "signal", true)
    names = Dict{String, Any}("pins" => pins, "source" => source, "n" => 3.0)
    scope = Examples.SscEnvironment(names, nothing, instance)
    connect(text) = Examples.add_connection!(instance, (:call, expression(text)), scope)
    connect("connect(pins, repmat(*, n, 1))")
    @test library.joins == [("pin$i", "ground") for i in 1:3]
    empty!(library.joins)
    connect("connect(*, pins)")
    @test library.joins == [("pin$i", "ground") for i in 1:3]
    empty!(library.joins)
    connect("connect(pins, repmat(source, [n 1]))")
    @test library.joins == [("pin$i", "source") for i in 1:3]
    @test_throws DimensionMismatch connect("connect(pins, repmat(*, 2, 1))")
    @test_throws ArgumentError connect("connect(*, *)")
    @test expression("pins(:)").args[2].kind == :all
end

end
