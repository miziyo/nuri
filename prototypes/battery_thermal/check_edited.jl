# 두 브라우저에서 실제로 저장한 배치표와 원본 회로로 3D 입력까지 확인한다.
using Test
using TOML
include("launch_module.jl")
using .ModuleLauncher

function check_saved_layouts(directory)
    for name in ("raw", "given", "four", "flat")
        chromium = joinpath(directory, name * "-chromium-roundtrip.toml")
        firefox = joinpath(directory, name * "-firefox-roundtrip.toml")
        @test read(chromium) == read(firefox)
    end
    source = joinpath(@__DIR__, "drive5.toml")
    layout = joinpath(directory, "raw-firefox-roundtrip.toml")
    original = read(source)
    downloaded = read(layout)
    output = launch_module([layout, source], joinpath(directory, "edited"))
    @test basename(output) == "view.html"
    @test isfile(output)
    data = TOML.parsefile(joinpath(dirname(output), "case.toml"))
    @test data["case"]["solver"] == "heat3d_transient"
    @test length(data["part"]) == 6
    @test data["boundary"][1]["ambient"] == 293.15
    @test read(source) == original
    @test read(layout) == downloaded
    shapes = Dict(part["name"] => only(part["geometry"]["shapes"]) for part in data["part"])
    @test shapes["C01"]["center"] ≈ [0.051, 0.048, 0.032]
    @test shapes["셀-05"]["center"] ≈ [0.017, 0.016, 0.032]
    @test shapes["plate"]["size"] ≈ [0.102, 0.064, 0.008]
    for (name, shape) in shapes
        if name != "plate"
            @test shape["size"] ≈ [0.026, 0.024, 0.048]
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    @testset "배치표에서 3D 형상과 냉각 조건까지" begin
        check_saved_layouts(abspath(only(ARGS)))
    end
end
