# 변환 단계의 입력 조건과 두 가지 발열 경로를 회귀 시험한다.
using Test
using TOML
include("module_case.jl")
using .ModuleThermal

@testset "전지 모듈의 입력과 열원" begin
    original = TOML.parsefile(joinpath(@__DIR__, "module.toml"))
    generated, powers = module_case(original)
    @test length(generated["part"]) == 5
    @test length(generated["contact"]) == 4
    @test sum(values(powers)) ≈ 4.896
    for (i, expected) in enumerate([0.864, 1.296, 1.728, 1.008])
        part = generated["part"][i]
        volume = prod(only(part["geometry"]["shapes"])["size"])
        @test powers[part["name"]] ≈ expected
        @test part["source"]["volumetric"] * volume ≈ expected
    end
    direct = deepcopy(original)
    for item in direct["cell"]
        delete!(item, "resistance_Ohm")
        item["heat_W"] = powers[item["id"]]
    end
    delete!(direct["module"], "current_A")
    delete!(direct["module"], "soc")
    @test module_case(direct) == (generated, powers)
    zero = deepcopy(original)
    zero["module"]["current_A"] = 0.0
    @test all(iszero, values(last(module_case(zero))))
    for (field, value) in (("slot", [1, 1]), ("id", "C01"), ("id", "plate"), ("id", "a/b"),
                           ("slot", [2, 0]), ("slot", [1.2, 2.0]), ("resistance_Ohm", -0.1),
                           ("heat_W", 5.0), ("resistance_Ohm", NaN))
        trial = deepcopy(original)
        trial["cell"][2][field] = value
        @test_throws ArgumentError module_case(trial)
    end
    for (field, value) in (("cell_size_m", [1, 1]), ("pitch_m", [0.023, 0.032]), ("pitch_m", [0.024, 0.032]),
                           ("soc", 1.5), ("film_W_m2K", 0.0), ("plate_thickness_m", Inf))
        trial = deepcopy(original)
        trial["module"][field] = value
        @test_throws ArgumentError module_case(trial)
    end
    for field in ("plate_thickness_m", "pitch_m", "contact_W_m2K", "cell_size_m")
        trial = deepcopy(original)
        delete!(trial["module"], field)
        @test_throws ArgumentError module_case(trial)
    end
    @test_throws ArgumentError module_case(original; spacing_m=0.0)
    @test_throws ArgumentError module_case(original; spacing_m=0.01)
    mktempdir() do directory
        output = joinpath(directory, "test.toml")
        source = joinpath(@__DIR__, "module.toml")
        @test write_module_case(source, output) == powers
        @test TOML.parsefile(output) == generated
        @test_throws ArgumentError write_module_case(source, output)
    end
end
