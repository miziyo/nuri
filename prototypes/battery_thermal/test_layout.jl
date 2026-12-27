# 전지 이름, 치수, 위치, 배치 파일 선택과 원본 보존을 검사한다.
using Test
using TOML
using Base64
using NuriCore

include("launch_module.jl")
using .ModuleLauncher
using .ModuleLauncher.BatteryView

function read_layout(html)
    data = match(r"const payload=\"([A-Za-z0-9+/=]+)\";", html)
    @test !isnothing(data)
    return split(chomp(String(base64decode(data[1]))), '\n')
end

function check_layouts(output)
    root = @__DIR__
    drive = joinpath(root, "drive5.toml")
    layout = joinpath(root, "layout5.toml")
    snapshot = read(drive)
    for (key, source, sidecar, count) in (("raw", drive, nothing, 5), ("given", drive, layout, 5),
            ("four", joinpath(root, "drive4.toml"), nothing, 4), ("flat", joinpath(root, "flat1.toml"), nothing, 1))
        target = joinpath(output, key * ".html")
        @test prepare_layout(source, target; layout_file=sidecar) == abspath(target)
        html = read(target, String)
        @test !occursin("__NURI_LAYOUT__", html)
        @test !occursin(root, html)
        @test !occursin("OpenCircuitVoltage", html)
        @test !occursin("BatteryCapacity", html)
        lines = read_layout(html)
        @test String(base64decode(lines[1])) == first(splitext(basename(source)))
        @test lines[2] == (key == "raw" ? "example" : "given")
        numbers = parse.(Float64, split(lines[3], ','))
        @test length(numbers) == 16
        @test all(isfinite, numbers)
        @test length(lines) == count + 4
        @test_throws ArgumentError prepare_layout(source, target; layout_file=sidecar)
        @test html == read(target, String)
        if count == 5
            @test numbers ≈ [24, 24, 48, 8, 8, 8, 2.4, 160, 1200, 350, 2400, 900, 2700, 900, 25, 25]
            @test lines[end] == base64encode("셀-05") * ",2,2"
        end
    end
    # 회로 안에 있는 셀의 이름은 공백과 한글까지 그대로 전달한다.
    saved_cell = read(joinpath(root, "flat1.toml"), String)
    named = joinpath(output, "named.toml")
    write(named, replace(saved_cell, "C01" => "전지 셀 A"))
    editor = prepare_layout(named, joinpath(output, "named.html"))
    @test last(read_layout(read(editor, String))) == base64encode("전지 셀 A") * ",1,1"
    # 표 기반 셀은 괄호를 포함한 부품 이름이 곧 1D와 3D의 연결 키다.
    table_cell = joinpath(output, "table.toml")
    write(table_cell, replace(saved_cell, "C01" => "Battery (Table-Based)"))
    table_editor = prepare_layout(table_cell, joinpath(output, "table.html"))
    @test last(read_layout(read(table_editor, String))) == base64encode("Battery (Table-Based)") * ",1,1"
    for (index, bad) in enumerate((" 전지", "전지 ", "전지,셀", "전지/셀"))
        invalid = joinpath(output, "invalid$index.toml")
        write(invalid, replace(saved_cell, "C01" => bad))
        @test_throws ArgumentError prepare_layout(invalid, joinpath(output, "invalid$index.html"))
    end
    @test read(drive) == snapshot
    @test_throws ArgumentError prepare_layout(drive, joinpath(output, "other.toml"))
    original = NuriCore.load_case(drive)
    data = TOML.parsefile(layout)
    @test_throws ArgumentError BatteryView.layout_payload(original, drive, Dict("thermal_layout" => data["thermal_layout"]))
    for columns in (0, true, 2.5)
        @test_throws ArgumentError BatteryView.layout_slots(Dict("columns" => columns), ["A"])
    end
    @test_throws ArgumentError BatteryView.layout_slots(Dict("cell" => [Dict("id" => "A", "slot" => [0, 1])]), ["A"])
    @test_throws ArgumentError BatteryView.layout_slots(Dict("cell" => [Dict("id" => "A", "slot" => [1, 1])]), ["B"])
    wrong = deepcopy(data)
    wrong["thermal_layout"]["pitch_m"][1] = 0.001
    @test_throws ArgumentError BatteryView.layout_payload(original, drive, wrong)
    invalid = deepcopy(data)
    invalid["thermal_inertia"]["initial_K"] = NaN
    @test_throws ArgumentError BatteryView.layout_payload(original, drive, invalid)
    duplicate = TOML.parsefile(joinpath(root, "drive4.toml"))
    duplicate["thermal_layout"]["cell"][2]["slot"] = copy(duplicate["thermal_layout"]["cell"][1]["slot"])
    four = NuriCore.load_case(joinpath(root, "drive4.toml"))
    @test_throws ArgumentError BatteryView.layout_payload(four, drive, duplicate)
end

function check_launcher(folder)
    source = joinpath(@__DIR__, "drive5.toml")
    saved = joinpath(@__DIR__, "layout5.toml")
    named = joinpath(folder, "연구 전지 팩.toml")
    sidecar = joinpath(folder, "연구 전지 팩.layout.toml")
    cp(source, named)
    @test choose_inputs(String[]) == (source, nothing)
    @test choose_inputs([named]) == (named, nothing)
    @test basename(launch_module([named], folder)) == "layout.html"
    cp(saved, sidecar)
    @test choose_inputs([named]) == (named, sidecar)
    @test choose_inputs([sidecar]) == (named, sidecar)
    @test choose_inputs([sidecar, named]) == (named, sidecar)
    @test choose_inputs([named, sidecar]) == (named, sidecar)
    @test_throws ArgumentError choose_inputs([named, source])
    @test_throws ArgumentError choose_inputs([sidecar, saved])
    @test_throws ArgumentError choose_inputs([named, named, source])
    @test_throws ArgumentError choose_inputs([joinpath(folder, "missing.toml")])
    parsed = TOML.parsefile(saved)
    @test ModuleLauncher.grid_spacing(parsed, nothing) == 0.004
    @test ModuleLauncher.grid_spacing(parsed, 0.002) == 0.002
    parsed["thermal_layout"]["plate_thickness_m"] = 0.0015
    @test ModuleLauncher.grid_spacing(parsed, nothing) == 0.0015
    for spacing in (-1.0, 0.0, Inf, NaN, true)
        @test_throws ArgumentError ModuleLauncher.grid_spacing(parsed, spacing)
    end
    path = launch_module([sidecar, named], folder; edit=true)
    @test basename(dirname(path)) == "run-002"
    @test basename(path) == "layout.html"
    @test read(named) == read(source)
    @test read(sidecar) == read(saved)
    write(sidecar, read(source))
    @test_throws ArgumentError choose_inputs([named])
end

@testset "1D 회로에서 전지 배치표 편집" begin
    mktempdir() do folder
        check_layouts(folder)
        check_launcher(folder)
    end
end

# 화면 시험을 위한 공개 예제 다섯 건을 새 폴더에 만든다.
if !isempty(ARGS) && abspath(PROGRAM_FILE) == @__FILE__
    folder = abspath(only(ARGS))
    mkdir(folder)
    check_layouts(folder)
end
