# 과도 전지 결과 화면의 1D 파일 보존, 배치, 열량, 공간과 시간 대응, 오류 처리를 검사한다.
using Test
using TOML
using Base64
include("view_module.jl")
using .BatteryView

function check_bundle(folder, count)
    file = joinpath(folder, "view.html")
    html = read(file, String)
    @test startswith(html, "<!doctype html>")
    @test !occursin("__NURI_DATA__", html)
    @test !occursin(abspath(folder), html)
    @test occursin("connect-src 'none'", html)
    @test occursin("form-action 'none'", html)
    records = collect(eachmatch(r"<script type=\"application/octet-stream\" id=\"(\w+)\">([A-Za-z0-9+/=]+)</script>", html))
    @test length(records) == 3
    @test base64decode(records[1][2]) == read(joinpath(folder, "case.toml"))
    @test base64decode(records[2][2]) == read(joinpath(folder, "history.csv"))
    n_times = countlines(joinpath(folder, "history.csv")) - 1
    @test countlines(joinpath(folder, "field.csv")) == count * 9 * 9 * 13 + 1
    @test length(base64decode(records[3][2])) == 8 * count * 9 * 9 * 13 * (n_times + 3)
    @test_throws ArgumentError render_module_view(folder)
    @test read(file, String) == html
end

function check_bad_inputs(folder)
    model = read(joinpath(folder, "case.toml"), String)
    log = read(joinpath(folder, "history.csv"), String)
    field = read(joinpath(folder, "field.csv"), String)
    mktempdir() do scratch
        function reject(; input=model, rows=log, samples=field)
            write(joinpath(scratch, "case.toml"), input)
            write(joinpath(scratch, "history.csv"), rows)
            write(joinpath(scratch, "field.csv"), samples)
            @test_throws ArgumentError render_module_view(scratch)
            @test Set(readdir(scratch)) == Set(["case.toml", "history.csv", "field.csv"])
        end
        reject(; input=replace(model, "heat3d_transient" => "heat3d_steady"))
        reject(; input=replace(model, "C01" => "C01,abc"))
        reject(; rows=replace(log, "C01_peak_K" => "C02_peak_K"))
        reject(; samples=replace(field, "C01," => "C02,"; count=1))
        reject(; samples=replace(field, "part,x_m" => "part,x_cm"; count=1))
        reject(; samples=replace(field, ",z_m,0.0," => ",z_m,0.25,"; count=1))
        reject(; samples=field * "more\n")
        lines = split(field, '\n')
        for (line, column, replacement) in ((2, 2, "0.11"), (2, 5, "NaN"), (528, 5, "315.0"))
            changed = String.(lines)
            row = String.(split(changed[line], ','))
            row[column] = replacement
            changed[line] = join(row, ",")
            reject(; samples=join(changed, "\n"))
        end
    end
end

function check_modules(out)
    if ispath(out)
        throw(ArgumentError("새 시험 폴더를 지정하세요."))
    end
    mkdir(out)
    root = @__DIR__
    source = joinpath(root, "drive5.toml")
    layout = joinpath(root, "layout5.toml")
    original = read(source)
    geometry = read(layout)
    five = joinpath(out, "five")
    @testset "회로와 별도 배치 파일" begin
        result = run_module_view(source, five; spacing_m=0.004, substeps=2, layout_file=layout)
        @test read(source) == original
        @test read(layout) == geometry
        @test !haskey(TOML.parsefile(source), "thermal_layout")
        @test result.path == joinpath(five, "view.html")
        @test result.history.names == ["C01", "C02", "C03", "C04", "셀-05", "plate"]
        @test argmax(result.history.hottest.peaks_K) == 5
        @test 240 < result.history.hottest.time_s < 300
        final = last(result.history.rows)
        # 전류가 10초마다 2 A씩 변한다. I² 열원의 사다리꼴 합을 직접 센다.
        rising = sum((2 * i)^2 for i in 1:5) + 12^2 / 2
        energy_J = 0.048 * (180 * 12^2 + 2 * 10 * rising)
        @test final.input_J ≈ energy_J rtol=1e-8
        @test abs(final.balance_J) < 1e-3 * energy_J
        @test final.maximum_K < result.history.hottest.maximum_K
        parts = TOML.parsefile(joinpath(five, "case.toml"))["part"]
        @test only(parts[3]["geometry"]["shapes"])["center"] ≈ [0.080, 0.016, 0.032]
        @test only(parts[5]["geometry"]["shapes"])["center"] ≈ [0.048, 0.048, 0.032]
        @test_throws ArgumentError run_module_view(source, five; layout_file=layout)
        check_bundle(five, 6)
    end
    @testset "단일 셀 열평형" begin
        flat = joinpath(out, "flat")
        result = run_module_view(joinpath(root, "flat1.toml"), flat; spacing_m=0.004, substeps=2)
        @test all(abs(row.maximum_K - 298.15) < 1e-8 for row in result.history.rows)
        @test all(abs(row.input_W) < 1e-10 for row in result.history.rows)
        @test all(abs(row.balance_J) < 1e-6 for row in result.history.rows)
        check_bundle(flat, 2)
        check_bad_inputs(flat)
        # 1D의 공백이 있는 이름을 3D 부품과 이력 파일에서도 구별한다.
        source = joinpath(out, "spaced.toml")
        text = read(joinpath(root, "flat1.toml"), String)
        write(source, replace(text, "C01" => "Battery Equivalent Circuit"))
        folder = joinpath(out, "spaced")
        measured = run_module_view(source, folder; spacing_m=0.004, substeps=2)
        @test measured.history.names == ["Battery Equivalent Circuit", "plate"]
        @test occursin("Battery Equivalent Circuit", readline(joinpath(folder, "history.csv")))
        @test first(BatteryView.read_boxes(TOML.parsefile(joinpath(folder, "case.toml")))).name ==
            "Battery Equivalent Circuit"
        check_bundle(folder, 2)
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    @testset "Nuri 전지 결과 화면" begin
        check_modules(only(ARGS))
    end
end
