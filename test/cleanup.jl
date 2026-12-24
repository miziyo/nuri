# 문서 서명, 조건식 표기, 파일 인코딩을 검사해 정리 규칙의 회귀를 막는다.

using NuriCore
using NuriHeat
using NuriNetwork
using NuriODE
using NuriSystem

function cleanup_source_files()
    files = String[]
    for source_root in ("src", "packages", "test", "benchmarks", "bin")
        for (directory, _, names) in walkdir(joinpath(ROOT, source_root))
            for name in names
                if endswith(name, ".jl")
                    push!(files, joinpath(directory, name))
                end
            end
        end
    end
    return sort!(files)
end

@testset "정리 규칙과 공개 문서" begin
    source_files = cleanup_source_files()
    # 금지 표기를 조합하여 검사 코드 자체에는 그 표기를 쓰지 않는다.
    forbidden_conditions = ("if " * "!(", "== " * "false", "== " * "true")
    forbidden_template = "인자와 " * "단위:"
    for file in source_files
        @testset "$(relpath(file, ROOT))" begin
            bytes = read(file)
            text = String(copy(bytes))
            @test isvalid(text)
            @test !startswith(text, '\ufeff')
            @test startswith(text, "#")
            @test all(pattern -> !occursin(pattern, text), forbidden_conditions)
            @test !occursin(forbidden_template, text)
            @test !occursin(r"(?m)^(?:오류: )?별도", text)
            # 모든 문서의 첫 줄을 검사하면 다중 디스패치의 개별 문서도 빠뜨리지 않는다.
            for document in eachmatch(r"^\"\"\"\n([^\n]*)\n[\s\S]*?^\"\"\"$"m, replace(text, "\r\n" => "\n"))
                signature = document.captures[1]
                @test occursin(r"^    [A-Za-z][A-Za-z0-9_!]*(?:\(|$)", signature)
            end
        end
    end
    for package in (NuriCore, NuriHeat, NuriNetwork, NuriODE, NuriSystem)
        for name in names(package)
            if name != nameof(package)
                # 다시 export한 이름(예: NuriSystem의 ODEMethod)은 정의한 모듈에 문서가 있다.
                binding = Base.Docs.Binding(package, name)
                @test haskey(Base.Docs.meta(binding.mod), binding)
            end
        end
    end
    for filename in ("thermal_network.jl", "thermal_network_block.jl")
        text = read(joinpath(ROOT, "packages", "NuriSystem", "src", filename), String)
        @test !occursin(r"\bisa\b", text)
    end
end

# Julia 1.12부터는 한 모듈에서 같은 상수를 다시 정해도 오류가 없다. 나중 값이 먼저 있던 코드에도 쓰인다.
@testset "한 패키지에서 같은 이름의 상수를 두 번 정하지 않는다" begin
    for package in readdir(joinpath(ROOT, "packages"))
        first_file = Dict{String, String}()
        repeated = String[]
        for (directory, _, names) in walkdir(joinpath(ROOT, "packages", package, "src")), name in sort(names)
            if endswith(name, ".jl")
                for line in eachmatch(r"(?m)^const (\w+)", read(joinpath(directory, name), String))
                    constant = String(line.captures[1])
                    if haskey(first_file, constant)
                        push!(repeated, "$(constant): $(first_file[constant]), $(name)")
                    end
                    first_file[constant] = name
                end
            end
        end
        @testset "$(package)" begin
            @test isempty(repeated)
        end
    end
end
