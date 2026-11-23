# 벤치마크 파일을 이름순으로 찾아 실행한다.
# 수치 출력의 순서는 기존 디렉터리 순회와 파일 정렬 순서를 따른다.

using Test
using NuriCore

include("integrated_cubic_loop.jl")

@testset "Nuri benchmarks" begin
    for (directory, _, files) in walkdir(@__DIR__)
        for file in sort(files)
            if startswith(file, "bench_") && endswith(file, ".jl")
                include(joinpath(directory, file))
            end
        end
    end
end
