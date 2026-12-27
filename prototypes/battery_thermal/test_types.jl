# 자동 배치와 전지 모델별 발열, 전류 방향을 검사한다.
using Test
using NuriCore
using TOML
include("native_case.jl")
using .NativeModule

const source = NuriCore.load_case(joinpath(@__DIR__, "series4.toml"))
const automatic = deepcopy(source.params["thermal_layout"])
delete!(automatic, "cell")
automatic["columns"] = 2

function set_battery!(example, index, kind, options; thermal=false)
    parts = example.params["block"][1]["component"]
    cell = parts[index + 1]
    nodes = copy(cell["nodes"])
    if thermal
        push!(nodes, "temperature_" * string(index))
    end
    parts[index + 1] = merge(Dict{String, Any}("name" => cell["name"], "nodes" => nodes, "type" => kind), options)
    return parts[index + 1]
end

@testset "전지 순서로 자동 배치" begin
    manual = native_module_case(source, source.params["thermal_layout"])
    result = native_module_case(source, automatic)
    @test result.generated == manual.generated
    @test result.trace.ids == ["C01", "C02", "C03", "C04"]
    @test_throws ArgumentError native_module_case(source, merge(automatic, Dict("columns" => 0)))
    @test_throws ArgumentError native_module_case(source, merge(automatic, Dict("columns" => true)))
    @test_throws ArgumentError native_module_case(source, merge(automatic, Dict("cell" => [Dict("id" => "wrong")])))
    @test_throws ArgumentError native_module_case(source, merge(source.params["thermal_layout"], Dict("cell" => [Dict("slot" => [1, 2])])))
    korean = deepcopy(source)
    korean.params["block"][1]["component"][2]["name"] = "전지_가"
    @test native_module_case(korean, automatic).powers["전지_가"] ≈ 0.864
end

@testset "서로 다른 전지의 직렬 연결" begin
    mixed = deepcopy(source)
    table = Dict("SOC_vec" => [0.0, 1.0], "V0_vec" => [3.6, 3.6], "R0_vec" => [0.005, 0.005],
        "directional" => true, "R0_charge_vec" => [0.002, 0.002], "R0_discharge_vec" => [0.009, 0.009],
        "AH" => 27.0, "SOC0" => 0.6)
    set_battery!(mixed, 2, "table_battery", table)
    set_battery!(mixed, 3, "battery_system_level", Dict("Vnom" => 3.7, "V1" => 3.5, "R1" => 0.012))
    normal = native_module_case(mixed, automatic)
    @test normal.powers["C02"] ≈ 1.296
    @test normal.powers["C03"] ≈ 1.728
    @test sum(values(normal.powers)) ≈ 4.896
    @test all(values_A -> all(value -> isapprox(value, -12.0), values_A), values(normal.trace.current_A))
    mixed.params["block"][1]["component"][1]["i0"] = 12.0
    charged = native_module_case(mixed, automatic)
    @test charged.powers["C02"] ≈ 0.288
    @test all(value -> isapprox(value, 12.0), charged.trace.current_A["C02"])
    mixed.params["block"][1]["component"][1]["i0"] = 0.0
    parameters = mixed.params["block"][1]["component"][3]
    parameters["self_discharge"] = true
    parameters["R_leak"] = 1000.0
    leaking = native_module_case(mixed, automatic)
    @test leaking.powers["C02"] ≈ 3.6^2 / 1000.0
    @test iszero(leaking.powers["C03"])
    parameters["self_discharge"] = false
    parameters["R_rc"] = [[0.002, 0.002]]
    parameters["tau_rc"] = [[0.5, 0.5]]
    mixed.params["block"][1]["component"][1]["i0"] = -12.0
    final = native_module_case(mixed, automatic; selection="last")
    expected = 1.296 + 0.288 * (1 - exp(-2.0))^2
    @test isapprox(final.powers["C02"], expected; atol=1e-6)
end

@testset "열 포트와 전기화학 전지" begin
    ph = deepcopy(source)
    ph.params["block"][1]["type"] = "physical_network"
    ph.params["block"][1]["component"][1]["i0"] = -0.2
    ph.params["simulation"]["t_end"] = 0.1
    set_battery!(ph, 3, "battery_system_level", Dict("Vnom" => 3.7, "V1" => 3.5, "R1" => 0.012, "thermal_port" => "model"); thermal=true)
    set_battery!(ph, 4, "battery_single_particle", Dict{String, Any}(); thermal=true)
    run = native_module_case(ph, automatic)
    @test run.trace.ids == ["C01", "C02", "C03", "C04"]
    @test run.powers["C03"] ≈ 0.2^2 * 0.012
    @test run.powers["C04"] > 0
    @test all(isfinite, run.trace.power_W["C04"])
    @test all(value -> isapprox(value, -0.2), run.trace.current_A["C04"])
    @test size(run.trace.previous, 1) == 1
    ph.params["block"][1]["component"][1]["i0"] = 0.0
    @test native_module_case(ph, automatic).powers["C04"] ≈ 0.0
end
