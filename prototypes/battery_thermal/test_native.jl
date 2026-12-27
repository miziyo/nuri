# 원본 회로와 3D 발열의 관계를 해석해, 포트 일치와 파일 왕복으로 검증한다.
using Test
using TOML
using NuriCore
using NuriSystem
include("native_case.jl")
using .NativeModule

const example = joinpath(@__DIR__, "series4.toml")
const original_text = read(example, String)
const original = NuriCore.load_case(example)
const layout = original.params["thermal_layout"]

@testset "직렬 회로의 방전과 발열" begin
    reference = NuriSystem.run_system_case(original)
    converted = native_module_case(original, layout)
    trace = converted.trace
    @test trace.time_s == reference.t
    @test trace.previous == reference.outputs["pack"]
    @test read(example, String) == original_text
    @test original.params == NuriCore.load_case(example).params
    @test length(trace.power_W) == 4
    for (name, expected) in zip(["C01", "C02", "C03", "C04"], [0.864, 1.296, 1.728, 1.008])
        @test all(value -> isapprox(value, -12.0), trace.current_A[name])
        @test all(value -> isapprox(value, expected), trace.power_W[name])
        @test converted.powers[name] ≈ expected
    end
    @test sum(values(converted.powers)) ≈ 4.896
    # 양의 전류가 충전이므로 방전 중에는 개방 전압에서 저항 강하를 뺀다.
    soc = 0.60 .- 12.0 .* trace.time_s ./ (3600 * 27.0)
    expected_V = 4 .* (3.0 .+ 1.2 .* soc) .- 12 * 0.034
    @test vec(trace.previous) ≈ expected_V
    @test trace.previous[end] < trace.previous[1]
    @test last(trace.time_s) ≈ 1.0
    charging = deepcopy(original)
    charging.params["block"][1]["component"][1]["i0"] = 12.0
    charged = cell_power_trace(charging, "pack")
    @test charged.previous[end] > charged.previous[1]
    @test all(isapprox(charged.power_W[name], trace.power_W[name]) for name in keys(converted.powers))
end

@testset "분극 상태와 시간 평균" begin
    dynamic = deepcopy(original)
    cell = dynamic.params["block"][1]["component"][2]
    cell["RCPairs"] = 1
    cell["R"] = [0.002, 0.002]
    cell["Tau"] = [0.5, 0.5]
    average = native_module_case(dynamic, layout)
    final = native_module_case(dynamic, layout; selection="last")
    times = average.trace.time_s
    analytic_W = 12^2 .* (0.006 .+ 0.002 .* (1 .- exp.(-times ./ 0.5)).^2)
    @test maximum(abs.(average.trace.power_W["C01"] .- analytic_W)) < 1e-6
    @test isapprox(final.powers["C01"], last(analytic_W); atol=1e-6)
    @test 0.864 < average.powers["C01"] < final.powers["C01"]
    @test average.powers["C02"] ≈ 1.296
    @test NativeModule.selected_power([0.0, 1.0, 4.0], [0.0, 2.0, 0.0], "mean") ≈ 1.0
    @test_throws ArgumentError NativeModule.selected_power([1.0, 1.0], [1.0, 2.0], "mean")
    @test_throws ArgumentError NativeModule.selected_power(times, analytic_W, "first")
    resting = deepcopy(original)
    resting.params["block"][1]["component"][1]["i0"] = 0.0
    @test all(iszero, values(native_module_case(resting, layout).powers))
end

@testset "이름 대응, 중복 발열 방지, 원본 보존" begin
    swapped = deepcopy(layout)
    reverse!(swapped["cell"])
    received = native_module_case(original, swapped)
    @test received.generated["part"][1]["name"] == "C04"
    @test received.powers["C04"] ≈ 1.008
    for invalid in ("누락", "중복", "다른 이름", "강제 발열", "중복 저항", "잘못된 회로")
        attempted = deepcopy(layout)
        item = first(attempted["cell"])
        if invalid == "누락"
            pop!(attempted["cell"])
        elseif invalid == "중복"
            item["id"] = "C02"
        elseif invalid == "다른 이름"
            item["id"] = "C99"
        elseif invalid == "강제 발열"
            item["heat_W"] = 7.0
        elseif invalid == "중복 저항"
            item["resistance_Ohm"] = 1.0
        else
            attempted["block"] = "missing"
        end
        @test_throws ArgumentError native_module_case(original, attempted)
    end
    mktempdir() do folder
        source = joinpath(folder, "circuit.toml")
        drawing = joinpath(folder, "placement.toml")
        target = joinpath(folder, "assembly.toml")
        raw = TOML.parse(original_text)
        geometry = pop!(raw, "thermal_layout")
        open(stream -> TOML.print(stream, raw), source, "w")
        open(stream -> TOML.print(stream, Dict("thermal_layout" => geometry)), drawing, "w")
        before = read(source)
        @test_throws ArgumentError convert_native(source, target)
        @test !ispath(target)
        data = convert_native(source, target; layout_file=drawing)
        @test read(source) == before
        @test TOML.parsefile(target) == data.generated
        @test NuriCore.load_case(target).solver == "heat3d_steady"
        @test_throws ArgumentError convert_native(example, target)
        @test_throws ArgumentError convert_native(source, source)
        @test read(source) == before
        @test read(example, String) == original_text
    end
end

# 독립적으로 읽은 편집기와 변환기는 관찰 부품의 Julia 타입이 서로 다르다.
module OtherBatteryTool
include("native_case.jl")
end

@testset "한 Julia에서 두 전지 도구를 함께 쓸 때의 계측" begin
    second = OtherBatteryTool.NativeModule
    @test NativeModule.OBSERVER != second.OBSERVER
    before = NativeModule.cell_power_trace(original, "pack")
    after = second.cell_power_trace(original, "pack")
    @test before.time_s == after.time_s
    @test before.current_A == after.current_A
    @test before.power_W == after.power_W
    @test before.previous == after.previous
    @test read(example, String) == original_text
end
