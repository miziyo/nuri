# 135. 시간에 따라 변하는 1D 회로와 3D 부품.
#
# T1: 두꺼운 벽을 가진 관. 온도가 고른 관의 바깥 면이 시각 0에 뜨거워진 뒤, 출구와 안쪽 벽의 온도를 2차원 축대칭 기준해의 시간 변화와 비교한다.
#     격자 3개에서 오차가 줄고, 시간 간격 3개에서 2차에 가까워야 한다.
# T2: 열을 버리지 않는 닫힌 회로 (펌프, 3D 관, 단열된 1D 관). 3D 관에 열을 넣으면 물 전체의 온도가 Q / (ρ c V_전체)로 오른다.
#     3D 관의 열을 1D에서 한 번 더 세거나 빼면 기울기가 틀린다.
# T3: 펌프 압력과 열이 사인파로 변하는 닫힌 회로. 시간 간격 4개로 차수를 잰다.
# T4: 펌프 압력과 열을 바꾼 뒤 오래 기다리면, 바꾼 값으로 푼 정상 상태 (작업 128)와 같아야 한다.
#
# 쓰임: julia -t 4 --project=. benchmarks/bench_circuit_transient3d.jl
module CircuitTransientBenchmark

using Test
using Printf
import NuriFlow3D
import NuriHeat3D
using NuriCoupling3D
using NuriGeometry
using NuriNetwork

include("thick_pipe_reference.jl")

# log 오차와 log 크기를 잇는 직선의 기울기 (최소 제곱)
function observed_order(sizes, errors)
    x, y = log.(collect(sizes)), log.(abs.(collect(errors)))
    x = x .- sum(x) / length(x)
    return dot(x, y) / dot(x, x)
end

const WIDE_DIAMETER = 0.01
const VISCOSITY = 1e-6
const DENSITY = 1000.0
const CONDUCTIVITY = 0.6
const REYNOLDS = 5.0
const VELOCITY = REYNOLDS * VISCOSITY / WIDE_DIAMETER
const CAPACITY_RATIO = 0.6      # 알루미늄과 물의 ρc 비쯤

step_file(name) = read_step(joinpath(@__DIR__, "..", "examples", "step", name); tolerance_m=2e-6)

function solve_flow(cells)
    pipe = boundary_faces(step_file("straight_pipe.step"))
    ports = [NuriFlow3D.FlowPort("in", pipe, [3]; velocity=VELOCITY, profile=:developed), NuriFlow3D.FlowPort("out", pipe, [2]; pressure=0.0)]
    simulation = NuriFlow3D.InternalFlowSimulation(NuriFlow3D.FluidRegion(pipe, ports), WIDE_DIAMETER / cells; nu=VISCOSITY, density=DENSITY,
                                                   reference_velocity=VELOCITY, reference_length=WIDE_DIAMETER)
    status = NuriFlow3D.run_until_steady!(simulation; end_time=400.0, steady_tolerance=1e-3)
    return simulation, status.steady
end

# 시각마다 (출구 온도, 안쪽 벽의 평균 온도). 간격 `interval` (D/U)을 `parts`로 나눠 푼다.
function heated_pipe(simulation, across, ratio, peclet, times; parts=1)
    wall = step_file("pipe_wall.step")
    specific_heat = peclet / REYNOLDS * CONDUCTIVITY / (DENSITY * VISCOSITY)
    outside = NuriHeat3D.RegionSelector(FaceRegion(boundary_faces(wall), [1]); tolerance_cells=0.0)
    problem = NuriHeat3D.HeatProblem3D(wall; conductivity_W_mK=ratio * CONDUCTIVITY, boundary_conditions=[NuriHeat3D.TemperatureBC(outside, 1.0)],
                                       density_heat_capacity_J_m3K=CAPACITY_RATIO * DENSITY * specific_heat)
    space = NuriHeat3D.Q1Space(problem, NuriHeat3D.uniform_heat_octree(wall, 0; root_size_m=0.003 / across))
    heat = TransientHeat(simulation, NuriFlow3D.HeatBoundary[], 1; conductivity=CONDUCTIVITY, specific_heat=specific_heat,
                         solid=(faces=touching_faces(simulation, wall), problem=problem, space=space, changes_with_time=false))
    pattern, flow_rate = NuriFlow3D.flow_pattern(simulation, 1), NuriFlow3D.port_flow_rate(simulation, 1)
    start_uniform!(heat, 0.0)
    dt = step(times) / parts * WIDE_DIAMETER / VELOCITY
    history = Tuple{Float64, Float64}[]
    for number in 1:(length(times) * parts)
        outlet, _ = advance_heat!(heat, dt, pattern, flow_rate, 0.0)
        if number % parts == 0
            fluid, _ = heat_solutions(heat, 0.0)
            push!(history, (outlet, fluid.wall_temperatures_K[end][1]))
        end
    end
    return history
end

largest_error(history, reference, place) = maximum(abs(a[place] - b[place]) for (a, b) in zip(history, reference))

const DIAMETER = 0.002
const PIPE_LENGTH = 0.04
const AREA = pi * DIAMETER^2 / 4
const INLET_K = 293.15
const PUMP_PA = 30.0
const HEAT_W = 2.0
const FLUID = NuriNetwork.DEFAULT_THERMAL_LIQUID
const WATER_J_M3K = NuriNetwork.tl_density(FLUID, INLET_K, 101325.0).value * NuriNetwork.tl_specific_heat(FLUID, INLET_K, 101325.0).value

component(name, type, nodes; values...) =
    Dict{String, Any}("name" => name, "type" => type, "nodes" => nodes, (String(key) => value for (key, value) in values)...)
pipe(name, nodes, length_m) = component(name, "pipe_tl", nodes; length=length_m, area=AREA, Dh=DIAMETER, length_add=0.0)
sine(; keywords...) = Dict{String, Any}("name" => "signal", "type" => "sine_wave", (String(key) => value for (key, value) in keywords)...)
flux(watts) = watts / (pi * DIAMETER * PIPE_LENGTH)

# 펌프 → 3D 관 → 1D 관 → 펌프. 1D 관의 벽은 단열이거나 `INLET_K`다. 탱크는 압력만 정한다. `signal`은 펌프 압력을 주는 블록이다.
function closed_circuit(cells; heat_W, signal, cooled, profile=nothing, time=nothing, line_m=0.1)
    pump = component("pump", "pressure_source_tl", ["n1", "n2"]; source_type="controlled", power_spec="none", area=AREA)
    # 탱크의 입구로 열이 전도된다 (k A/D, 넓이의 제곱근에 비례). 열을 버리지 않는 회로에서는 입구를 아주 좁게 해서 이 열을 없앤다.
    tank_area = cooled ? AREA : 1e-10
    components = Any[component("tank", "reservoir_tl", ["n1"]; reservoir_temperature=INLET_K, area=tank_area), pump, component("part", "external_part_tl", ["n2", "n3"]; area=AREA),
                     pipe("line", ["n3", "n1", "wall"], line_m)]
    append!(components, cooled ? [component("ambient", "temperature_source", ["wall"]; temperature=INLET_K)] : [component("insulation", "perfect_insulator", ["wall"])])
    ports = Any[Dict{String, Any}("name" => "in", "type" => "inflow", "faces" => [3], "velocity" => 0.05, "temperature" => INLET_K),
                Dict{String, Any}("name" => "out", "type" => "pressure", "faces" => [2])]
    heat = Dict{String, Any}("faces" => [1], "kind" => "heat_flux", "flux" => flux(heat_W))
    if profile !== nothing
        heat["time_profile"] = profile
    end
    flow = Dict{String, Any}("geometry" => Dict{String, Any}("step" => joinpath("examples", "step", "narrow_pipe.step")), "port" => ports, "heat" => Any[heat],
                             "grid" => Dict{String, Any}("type" => "uniform", "cell_size" => DIAMETER / cells))
    block = Dict{String, Any}("name" => "net", "type" => "physical_network", "component" => components)
    connection = Dict{String, Any}("from" => "signal:1", "to" => "net:1")
    params = Dict{String, Any}("circuit" => Dict{String, Any}("block" => Any[signal, block], "connection" => Any[connection]),
                               "part" => Dict{String, Any}("flow" => flow), "coupling" => Dict{String, Any}("reference_temperature" => INLET_K, "tolerance" => 1e-4))
    if time !== nothing
        params["time"] = Dict{String, Any}(time)
    end
    return run_circuit_part_case(params; base_directory=joinpath(@__DIR__, ".."))
end

constant_signal(value) = Dict{String, Any}("name" => "signal", "type" => "constant", "value" => value)

@testset "135. 시간에 따라 변하는 1D 회로와 3D 부품" begin
    @testset "T1. 뜨거워지는 두꺼운 관" begin
        times = 0.5:0.5:8.0         # D/U. 유체는 4 D/U에 관을 지난다
        grids = ((8, 2), (12, 3), (16, 4))
        flows = [solve_flow(cells) for (cells, _) in grids]
        @test all(last, flows)
        for (ratio, peclet) in ((3.0, 20.0), (3.0, 200.0), (300.0, 200.0))
            reference = thick_pipe_history(ratio, peclet, CAPACITY_RATIO, times)
            finer = thick_pipe_history(ratio, peclet, CAPACITY_RATIO, times; steps_per_time=40, fluid_rings=70, solid_rings=30, smallest=0.0028)
            # 바깥 면의 온도가 갑자기 바뀐 직후에는 시간 간격의 오차가 크다. 격자의 오차만 보도록 간격을 D/U의 1/32로 줄인다.
            histories = [heated_pipe(simulation, across, ratio, peclet, times; parts=16) for ((simulation, _), (_, across)) in zip(flows, grids)]
            outlet_errors = [largest_error(history, reference, 1) for history in histories]
            wall_errors = [largest_error(history, reference, 2) for history in histories]
            order = -observed_order(first.(grids), outlet_errors)
            @printf("TRANSIENT T1 ks/kf=%g Pe=%g outlet_errors=%.4f %.4f %.4f order=%.2f wall_errors=%.4f %.4f %.4f reference_change=%.1e last_outlet=%.4f\n", ratio, peclet,
                    outlet_errors..., order, wall_errors..., largest_error(finer, reference, 1), reference[end][1])
            flush(stdout)
            @test largest_error(finer, reference, 1) < 1e-3
            @test outlet_errors[end] < 0.01
            @test wall_errors[end] < 0.02
            @test order > 1
        end

        simulation = flows[1][1]
        finest = heated_pipe(simulation, 2, 3.0, 20.0, times; parts=32)
        parts = (1, 2, 4)
        errors = [largest_error(heated_pipe(simulation, 2, 3.0, 20.0, times; parts=count)[4:end], finest[4:end], 1) for count in parts]
        order = -observed_order(parts, errors)
        @printf("TRANSIENT T1 time_errors=%.2e %.2e %.2e time_order=%.2f\n", errors..., order)
        @test order > 1.7
    end

    @testset "T2. 열을 버리지 않는 닫힌 회로" begin
        profile = Dict{String, Any}("type" => "table", "times" => [0.0, 1.0], "factors" => [0.0, 1.0])
        # 물의 온도가 많이 오르면 1D의 밀도와 비열이 변하므로 (3D는 고정) 적은 열을 쓴다.
        heat_W = 0.1 * HEAT_W
        for line_m in (0.04, 0.2)
            result = closed_circuit(8; heat_W=heat_W, signal=constant_signal(PUMP_PA), cooled=false, profile=profile, time=Dict("end_time" => 30.0, "step" => 0.1), line_m=line_m)
            late = [entry for entry in result.steps if entry.time_s >= 15]
            slope = (late[end].inlet_temperature_K - late[1].inlet_temperature_K) / (late[end].time_s - late[1].time_s)
            expected = heat_W / (WATER_J_M3K * AREA * (PIPE_LENGTH + line_m))
            report = Dict(result.report)
            @printf("TRANSIENT T2 line_m=%.2f slope_K_s=%.5f error=%.4f stored_heat_error=%.1e\n", line_m, slope, slope / expected - 1, report["stored_heat_error"])
            flush(stdout)
            @test slope ≈ expected rtol = 0.01
            @test abs(report["stored_heat_error"]) < 1e-3
        end
    end

    @testset "T3. 사인파로 변하는 펌프와 열" begin
        signal() = sine(; amplitude=6.0, bias=PUMP_PA, frequency_SI=0.1)
        profile = Dict{String, Any}("type" => "sine", "frequency_hz" => 0.125, "amplitude" => 0.5)
        steps = (0.5, 0.25, 0.125, 0.0625)
        results = [closed_circuit(8; heat_W=HEAT_W, signal=signal(), cooled=true, profile=profile, time=Dict("end_time" => 10.0, "step" => dt)) for dt in steps]
        # 앞의 간격과 함께 있는 시각에서 비교한다.
        for (name, field, scale) in (("outlet", :outlet_temperature_K, 1.0), ("inlet", :inlet_temperature_K, 1.0), ("flow", :mass_flow_kg_s, 1e4))
            changes = map(zip(results, results[2:end])) do (coarse, fine)
                maximum(abs(getfield(a, field) - getfield(b, field)) for (a, b) in zip(coarse.steps, fine.steps[1:2:end])) * scale
            end
            order = observed_order(steps[1:3], changes)
            @printf("TRANSIENT T3 %s changes=%.2e %.2e %.2e order=%.2f\n", name, changes..., order)
            flush(stdout)
            @test order > 1.5
        end
    end

    @testset "T4. 오래 기다린 뒤의 정상 상태" begin
        ramp = Dict{String, Any}("name" => "signal", "type" => "ramp", "slope" => 0.0, "initial_output" => PUMP_PA)
        profile = Dict{String, Any}("type" => "table", "times" => [0.0, 1.0, 3.0], "factors" => [1.0, 1.0, 1.5])
        moved = closed_circuit(8; heat_W=HEAT_W, signal=ramp, cooled=true, profile=profile, time=Dict("end_time" => 60.0, "step" => 0.25))
        steady = closed_circuit(8; heat_W=1.5 * HEAT_W, signal=constant_signal(PUMP_PA), cooled=true)
        a, b = Dict(moved.report), Dict(steady.report)
        rise = b["outlet_temperature_K"] - INLET_K
        errors = [(a[name] - b[name]) / rise for name in ("inlet_temperature_K", "outlet_temperature_K", "wall_temperature_max_K")]
        flow_error = a["mass_flow_kg_s"] / b["mass_flow_kg_s"] - 1
        @printf("TRANSIENT T4 inlet=%.1e outlet=%.1e wall=%.1e flow=%.1e\n", errors..., flow_error)
        @test maximum(abs, errors) < 2e-3
        @test abs(flow_error) < 2e-3
    end
end

end
