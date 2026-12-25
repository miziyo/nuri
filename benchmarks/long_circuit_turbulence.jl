# 137d. 난류가 흐르는 3D 관을 1D 회로와 이어 풀고, 회로가 정한 유량에서 관의 압력 강하를 마찰 식과 비교한다. 오래 걸려서 run.jl에 넣지 않는다.
# 쓰임: julia -t 2 --project=. benchmarks/long_circuit_turbulence.jl
# 회로: 펌프 → 지름 10 mm, 길이 0.1 m인 관 (3D) → 벽이 293.15 K인 1 m 관 → 펌프. 3D의 처음 짐작은 층류다.
# 판정 (풀기 전에 정함): 관의 압력 강하가 Prandtl의 매끈한 관 마찰 식과 10 % 안 (물의 점성은 처음 짐작한 온도의 값), 열의 균형 1 % 안 (비열을 4180으로 어림).
module CircuitTurbulenceBenchmark

using NuriCoupling3D
using NuriFlow3D
using Printf
using Test

const ROOT = normpath(joinpath(@__DIR__, ".."))
const DIAMETER = 0.01
const AREA = pi * DIAMETER^2 / 4

component(name, type, nodes; values...) =
    Dict{String, Any}("name" => name, "type" => type, "nodes" => nodes, (String(key) => value for (key, value) in values)...)

loop_components(part) = Any[
    component("tank", "reservoir_tl", ["n1"]; area=AREA),
    component("pump", "pressure_source_tl", ["n1", "n2"]; source_type="constant", pressure_differential=1000.0, power_spec="none", area=AREA),
    part...,
    component("exchanger", "pipe_tl", ["n3", "n1", "cold"]; length=1.0, area=AREA, Dh=DIAMETER, length_add=0.0),
    component("ambient", "temperature_source", ["cold"]; temperature=293.15)]

circuit_table(part) = Dict{String, Any}("block" => Any[Dict{String, Any}("name" => "loop", "type" => "physical_network", "component" => loop_components(part))])

function coupled_part()
    ports = Any[Dict{String, Any}("name" => "in", "type" => "inflow", "faces" => [3], "velocity" => 0.004, "temperature" => 293.15),
                Dict{String, Any}("name" => "out", "type" => "pressure", "faces" => [2])]
    flow = Dict{String, Any}("geometry" => Dict{String, Any}("step" => "examples/step/long_pipe.step"), "port" => ports,
                             "heat" => Any[Dict{String, Any}("kind" => "temperature", "temperature" => 313.15, "faces" => [1])],
                             "grid" => Dict{String, Any}("type" => "uniform", "cell_size" => DIAMETER / 16))
    return run_circuit_part_case(Dict{String, Any}("circuit" => circuit_table([component("part", "external_part_tl", ["n2", "n3"]; area=AREA)]),
                                                   "part" => Dict{String, Any}("flow" => flow)); base_directory=ROOT)
end

@testset "137d. 1D 회로와 이은 부품의 난류" begin
    elapsed = @elapsed result = coupled_part()
    simulation, report = result.flow.simulation, Dict(result.report)
    velocity = report["mass_flow_kg_s"] / (simulation.density * AREA)
    reynolds = velocity * DIAMETER / simulation.nu
    expected = NuriFlow3D.smooth_pipe_friction(reynolds) * 0.1 / DIAMETER * simulation.density * velocity^2 / 2
    error = report["pressure_drop_Pa"] / expected - 1
    carried = report["mass_flow_kg_s"] * 4180 * (report["outlet_temperature_K"] - report["inlet_temperature_K"])
    @printf("CIRCUIT_TURBULENCE Re=%.0f turbulent=%s solves=%d drop=%.2f Pa expected=%.2f error=%.4f heat=%.1f W carried=%.1f W seconds=%.0f\n",
            reynolds, NuriFlow3D.solves_turbulence(simulation), length(result.history), report["pressure_drop_Pa"], expected, error, report["heat_to_fluid_W"], carried, elapsed)
    @test NuriFlow3D.solves_turbulence(simulation)
    @test abs(error) < 0.10
    @test abs(carried / report["heat_to_fluid_W"] - 1) < 0.01
end

end
