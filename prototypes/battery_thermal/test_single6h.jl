# 6시간 충·방전의 전류, 발열, 에너지와 화면의 이름을 검사한다.
using Test
using TOML
include("launch_module.jl")
using .ModuleLauncher
using .ModuleLauncher.BatteryView

@testset "괄호를 포함한 단일 셀의 6시간 열전도" begin
    path = joinpath(@__DIR__, "single6h.toml")
    original = read(path)
    folder = isempty(ARGS) ? joinpath(mktempdir(), "result") : only(ARGS)
    run = run_module_view(path, folder; spacing_m=0.004, substeps=2)
    rows = run.history.rows
    @test run.history.names == ["전지 (단일 셀)", "plate"]
    @test first(rows).time_s == 0
    @test last(rows).time_s == 21600
    @test all(row -> isfinite(row.maximum_K), rows)
    @test isfile(run.path)
    @test read(path) == original
    samples = filter(row -> isinteger(row.time_s / 12), rows)
    @test length(samples) == 1801
    @test maximum(abs(row.current_A[1]) for row in samples) ≈ 9
    @test maximum(row.input_W for row in samples) ≈ 0.486
    @test all(row -> isapprox(row.input_W, 0.006 * row.current_A[1]^2; atol=1e-11), samples)
    # 매 주기 3,600초는 일정 부하, 나머지 1,800초는 전류의 선형 변화다.
    # 50구간 사다리꼴 합으로 전류 제곱을 적분할 때 세 경사로의 추가분은 600 / 50² 초다.
    expected_J = 4 * 0.486 * (3600 + 600 + 600 / 50^2)
    @test last(rows).input_J ≈ expected_J
    @test maximum(abs(row.balance_J) for row in rows) < 1e-4 * last(rows).input_J
    println("PEAK ", run.history.hottest.maximum_K - 273.15, " ", run.history.hottest.time_s)
    println("ENERGY ", last(rows).input_J, " ", maximum(abs(row.balance_J) for row in rows))
end
