# 128. 1D 회로와 3D 부품을 이은 정상 상태를 식과 비교한다.
#
# K1: 저장조 → 펌프 (압력 차 고정) → 1D 관 → 3D 관 (같은 치수, 벽에서 고른 열유속) → 저장조. 층류의 압력 강하는 하겐-푸아죄유 식이므로
#     유량 = Δp ρ π D⁴ / (128 μ (L₁ + L₂)), 출구 온도 = 입구 온도 + Q / (ṁ c_p)다. 격자 3개에서 오차가 줄고, 가장 가는 격자에서 한계 안이어야 한다.
# K2: 다른 처음 짐작에서 시작해도 답이 같다.
# K3: 닫힌 회로 (펌프, 3D 관, 벽 온도가 일정한 열교환 관, 팽창 탱크). 부품이 준 열과 열교환기가 버린 열이 같고, 탱크로 드나드는 물이 없다.
#     3D 관의 벽은 대류 조건이라서 열이 들어오는 온도에 따라 바뀐다.
#
# 쓰임: julia -t 4 --project=. benchmarks/bench_circuit_part3d.jl
module CircuitPartBenchmark

using Test
using Printf
using NuriCoupling3D
using NuriNetwork

const DIAMETER = 0.002
const PIPE_LENGTH = 0.04
const AREA = pi * DIAMETER^2 / 4
const HEAT_W = 2.0
const INLET_K = 293.15
const PUMP_PA = 30.0
const FLUID = NuriNetwork.DEFAULT_THERMAL_LIQUID
const DENSITY = NuriNetwork.tl_density(FLUID, INLET_K, 101325.0).value
const VISCOSITY = NuriNetwork.tl_dynamic_viscosity(FLUID, INLET_K, 101325.0).value
const SPECIFIC_HEAT = NuriNetwork.tl_specific_heat(FLUID, INLET_K, 101325.0).value

component(name, type, nodes; values...) =
    Dict{String, Any}("name" => name, "type" => type, "nodes" => nodes, (String(key) => value for (key, value) in values)...)
pipe(name, nodes, length_m) = component(name, "pipe_tl", nodes; length=length_m, area=AREA, Dh=DIAMETER, length_add=0.0)
pump(nodes) = component("pump", "pressure_source_tl", nodes; source_type="constant", pressure_differential=PUMP_PA, power_spec="none", area=AREA)
tank(name, node) = component(name, "reservoir_tl", [node]; reservoir_temperature=INLET_K, area=AREA)
part(nodes) = component("part", "external_part_tl", nodes; area=AREA)

function case_params(components, heat, cells; velocity, temperature=INLET_K, reference="auto", tolerance=1e-3, step_tolerance="auto")
    ports = Any[Dict{String, Any}("name" => "in", "type" => "inflow", "faces" => [3], "velocity" => velocity, "temperature" => temperature),
                Dict{String, Any}("name" => "out", "type" => "pressure", "faces" => [2])]
    flow = Dict{String, Any}("geometry" => Dict{String, Any}("step" => joinpath("examples", "step", "narrow_pipe.step"),
                                                                "step_tolerance" => step_tolerance), "port" => ports,
                             "heat" => Any[merge(Dict{String, Any}("faces" => [1]), heat)],
                             "grid" => Dict{String, Any}("type" => "uniform", "cell_size" => DIAMETER / cells))
    block = Dict{String, Any}("name" => "net", "type" => "physical_network", "component" => components)
    return Dict{String, Any}("circuit" => Dict{String, Any}("block" => Any[block]), "part" => Dict{String, Any}("flow" => flow),
                             "coupling" => Dict{String, Any}("reference_temperature" => reference, "tolerance" => tolerance))
end

run_case(params) = run_circuit_part_case(params; base_directory=joinpath(@__DIR__, ".."))

open_circuit(cells; options...) = case_params(
    Any[tank("source", "n1"), pump(["n1", "n2"]), pipe("pipe", ["n2", "n3", "wall"], PIPE_LENGTH), component("insulation", "perfect_insulator", ["wall"]),
        part(["n3", "n4"]), tank("drain", "n4")],
    Dict{String, Any}("kind" => "heat_flux", "flux" => HEAT_W / (pi * DIAMETER * PIPE_LENGTH)), cells; options...)

closed_circuit(cells; options...) = case_params(
    Any[tank("expansion", "n1"), pump(["n1", "n2"]), part(["n2", "n3"]), pipe("exchanger", ["n3", "n4", "cold"], 0.1),
        component("return_flow", "flow_rate_sensor_tl", ["n4", "n1"]), component("exchanger_heat", "heat_flow_rate_sensor", ["cold", "ambient"]),
        component("ambient", "temperature_source", ["ambient"]; temperature=INLET_K)],
    Dict{String, Any}("kind" => "convection", "h" => 2000.0, "ambient" => 320.0), cells; options...)

# 홀수를 쓴다. 관의 축이 칸 가운데에 놓여서 오차가 가장 큰 쪽이다. 짝수 (8, 12, 18)는 오차가 0.1 %보다 작아 차수를 잴 수 없다 (작업 133).
# 되풀이를 멈추는 한계 (0.1 %)와 원을 다각형으로 바꾼 오차 (0.1 %)도 유동의 오차와 비슷하므로 K1에서는 둘 다 줄인다.
const RESOLUTIONS = (7, 11, 17)

@testset "128. 1D 회로와 3D 부품" begin
    exact_flow = PUMP_PA * DENSITY * pi * DIAMETER^4 / (128 * VISCOSITY * 2 * PIPE_LENGTH)
    @testset "K1. 층류 관 두 개" begin
        flow_errors, rise_errors = Float64[], Float64[]
        local result
        for cells in RESOLUTIONS
            seconds = @elapsed result = run_case(open_circuit(cells; velocity=0.03, tolerance=1e-4, step_tolerance=1e-7))
            state = last(result.history).circuit
            push!(flow_errors, state.mass_flow_kg_s / exact_flow - 1)
            heat = last(result.history).part.heat_W
            push!(rise_errors, (state.outlet_temperature_K - INLET_K) / (HEAT_W / (exact_flow * SPECIFIC_HEAT)) - 1)
            @printf("CIRCUIT K1 D/h=%d Re=%.0f flow_error=%.5f rise_error=%.5f heat_W=%.5f solves=%d seconds=%.0f\n", cells,
                    Dict(result.report)["reynolds_number"], flow_errors[end], rise_errors[end], heat, length(result.history), seconds)
            flush(stdout)
            @test length(result.history) <= 4
        end
        order = log(abs(flow_errors[1] / flow_errors[3])) / log(RESOLUTIONS[3] / RESOLUTIONS[1])
        @printf("CIRCUIT K1 flow_order=%.2f\n", order)
        @test issorted(abs.(flow_errors); rev=true)
        @test order > 1
        @test abs(flow_errors[end]) < 0.03
        @test abs(rise_errors[end]) < 0.02
    end

    @testset "K2. 다른 처음 짐작" begin
        states = [last(run_case(open_circuit(8; velocity=velocity, temperature=temperature, reference=INLET_K)).history).circuit
                  for (velocity, temperature) in ((0.02, 285.0), (0.12, 320.0))]
        difference = abs(states[1].mass_flow_kg_s / states[2].mass_flow_kg_s - 1)
        gap = abs(states[1].outlet_temperature_K - states[2].outlet_temperature_K) / (states[1].outlet_temperature_K - states[1].inlet_temperature_K)
        @printf("CIRCUIT K2 flow_difference=%.1e temperature_difference=%.1e\n", difference, gap)
        @test difference < 2e-3
        @test gap < 2e-3
    end

    @testset "K3. 닫힌 회로의 열 균형" begin
        result = run_case(closed_circuit(8; velocity=0.05, temperature=300.0))
        outputs = result.circuit.outputs["net"][:, end]
        part_flow, part_heat = outputs[1], outputs[6]
        return_flow, exchanger_heat = outputs[7], outputs[9]
        step = last(result.history)
        @printf("CIRCUIT K3 heat_W=%.5f exchanger_W=%.5f balance=%.1e leak=%.1e solves=%d inlet_K=%.3f\n", part_heat, exchanger_heat,
                abs(part_heat - exchanger_heat) / part_heat, abs(return_flow / part_flow - 1), length(result.history), step.circuit.inlet_temperature_K)
        @test part_heat > 1
        @test exchanger_heat ≈ part_heat rtol = 1e-3
        @test step.part.heat_W ≈ part_heat rtol = 2e-3
        @test return_flow ≈ part_flow rtol = 1e-5
        @test step.part.heat_slope_W_K < 0
    end
end

end
