using Test
using NuriCore

@testset "Nuri benchmarks" begin
    for (directory, _, files) in walkdir(@__DIR__)
        for file in sort(files)
            if startswith(file, "bench_") && endswith(file, ".jl")
                include(joinpath(directory, file))
            end
        end
    end
end
