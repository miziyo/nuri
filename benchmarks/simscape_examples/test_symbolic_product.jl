# 전류와 계수의 행렬 곱을 수치로 계산한 경우와 기호를 대입한 경우 사이에서 확인한다.
module SymbolicMatrixTests

using Test
include("SimscapeExamples.jl")
const Examples = SimscapeExamples
const Syntax = Examples.SscSyntax

function read_value(text, names)
    reader = Syntax.SscReader(Syntax.ssc_tokens(text), 1)
    expression = Syntax.read_expression!(reader)
    return Examples.evaluate_node(expression, Examples.SscEnvironment(names, nothing, nothing))
end

function substituted(value, names)
    if value isa Examples.SscText
        return read_value(value.text, names)
    end
    return value
end

@testset "기호가 있는 .ssc 행렬 곱" begin
    currents = Dict{String, Any}("ia" => 2.5, "ib" => -3.0, "ic" => 0.5, "scale" => -0.125)
    symbols = Dict{String, Any}(key => Examples.SscText(key) for key in keys(currents))
    for text in ("[1 -2 0; 0 3 1] * [ia;ib;ic]",
                 "[ia, ib, ic] * [1;2;3]",
                 "[ia; ib] * [ib, ic]",
                 "[ia, 0; -1, ib] * [scale, 1; 1, ic]",
                 "[1 2;3 4] * [ia;ib] + [ic;scale]",
                 "[ia ib;ib ic]' * [ic;ia]",
                 "[ia ib;ib ic] .* [1 0;-2 1]",
                 "scale * [ia, ib, ic]")
        result = read_value(text, symbols)
        expected = read_value(text, currents)
        numeric = result isa AbstractArray ? map(value -> substituted(value, currents), result) : substituted(result, currents)
        @test Examples.simplify(numeric) == Examples.simplify(expected)
    end

    names = Dict{String, Any}("left" => Examples.SscText("ia"), "right" => Examples.SscText("ib"))
    product = read_value("[left, 0; 0, right] * [1;0]", names)
    @test size(product) == (2, 1)
    @test product[1].text == "ia"
    @test product[2] == 0.0
    @test read_value("[left right] * [0;0]", names) == 0.0
    @test_throws DimensionMismatch read_value("[left right] * [1 2]", names)
    @test_throws ArgumentError Examples.combine_arrays("*", fill(names["left"], 2, 2, 2), [1.0 2.0; 3.0 4.0])
    @test Examples.combine_arrays("*", [1 2; 3 4], [1.0, 2.0]) == [5.0, 11.0]

    # 6상 기호 전류와 숫자 행렬을 곱한다. 길이가 서로 다르고 영인 항도 섞여 있다.
    for count in (2, 3, 4, 6, 7, 12)
        coeff = [mod(3i + k, 5) - 2 for i in 1:3, k in 1:count]
        values = [(-1.0)^k * k / 2 for k in 1:count]
        variables = [Examples.SscText("v$k") for k in 1:count]
        scope = Dict{String, Any}("v$k" => values[k] for k in 1:count)
        column = Examples.combine_arrays("*", coeff, variables)
        @test size(column) == (3, 1)
        @test [substituted(item, scope) for item in vec(column)] == coeff * values
        energy = Examples.combine_arrays("*", permutedims(variables), variables)
        @test substituted(energy, scope) == sum(abs2, values)
    end
end

end
