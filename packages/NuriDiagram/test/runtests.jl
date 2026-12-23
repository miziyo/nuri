# NuriDiagram 단위 시험: 블록 목록과 겉모양, 1D 그림의 읽기와 고치기.
using Test

@testset "NuriDiagram" begin
    for name in ("catalog_tests.jl", "diagram_tests.jl")
        path = joinpath(@__DIR__, name)
        if isfile(path)
            include(path)
        end
    end
end
