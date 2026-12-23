# 작업 501n: 3-Zone Pipe (2P)를 Simscape 동적 기록 (Z1, Z2)과 탐침 기록 (K1, G1, G2)에 맞춘다.
# 기록과 회로는 benchmarks/matlab/simscape_lib_fluid_systems_three_zone_pipe_2p(_probe).m에 있다.
# 회로: 저장조 (5e5 Pa) → 질량 유량 원천 → 관 → 저장조 (101325 Pa), 관 벽 열 포트는 온도 원천.
using NuriODE: BDF

function three_zone_record(name)
    path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_three_zone_pipe_2p_$name.csv")
    header, rows... = readlines(path)
    names = [String(split(column, '[')[1]) for column in split(header, ',')]
    values = Matrix{Float64}(undef, length(rows), length(names))
    for (i, row) in enumerate(rows)
        values[i, :] = parse.(Float64, split(row, ','))
    end
    return Dict(name => values[:, k] for (k, name) in enumerate(names))
end

const THREE_ZONE_AREA = π / 4 * 4e-4
const THREE_ZONE_BASE = (length_m=5, area_m2=THREE_ZONE_AREA, hydraulic_diameter_m=0.02, external_heat_coefficient=2000)
const THREE_ZONE_GEOMETRY_2 = (length_m=3, area_m2=2e-4, hydraulic_diameter_m=0.012, external_heat_coefficient=800,
    wall_thickness_m=0.001, wall_conductivity=50, wall_specific_heat=460, wall_density=7800, external_fin_ratio=2,
    external_fin_efficiency=0.7, internal_fin_ratio=0.6, internal_fin_efficiency=0.8, elevation_gain_m=2,
    added_length_m=0.7, roughness_m=5e-5, laminar_nusselt=4, shape_factor=60, laminar_reynolds=2300,
    turbulent_reynolds=5000)
# K1: Colburn 계수를 아주 크게 둬 벽과 유체 온도가 같아지는 극한이다.
const THREE_ZONE_LARGE_COLBURN = (heat_coefficient_spec=:colburn, colburn_liquid=[1e9, 1e-12, 1e-12],
    colburn_mixture=[1e9, 1e-12, 1e-12], colburn_vapor=[1e9, 1e-12, 1e-12])

# (관 키워드, 유량 [kg/s], 입구 u [J/kg], 출구 저장조 u [J/kg], 바깥 온도 [K], 램프 기울기 [K/s])
const THREE_ZONE_CASES = Dict(
    "Z1" => ((; THREE_ZONE_BASE..., wall_thickness_m=0.001, initial_mass_flow_kg_s=0.02), 0.02, 3e5, 2.7e6, 700.0, 0.0),
    "Z2" => ((; THREE_ZONE_BASE..., length_m=10, wall_thickness_m=0.0005, elevation_gain_m=1, initial_temperature_K=450,
        initial_mass_flow_kg_s=0.01), 0.01, 2.75e6, 3e5, 300.0, 20.0),
    "probe_K1" => ((; THREE_ZONE_BASE..., THREE_ZONE_LARGE_COLBURN..., initial_mass_flow_kg_s=0.02), 0.02, 3e5, 2.7e6,
        500.0, 0.0),
    "probe_G1" => ((; THREE_ZONE_GEOMETRY_2..., initial_mass_flow_kg_s=0.02), 0.02, 3.5e5, 2.7e6, 600.0, 0.0),
    "probe_G2" => ((; THREE_ZONE_GEOMETRY_2..., initial_temperature_K=450, initial_mass_flow_kg_s=0.02), 0.02, 2.7e6,
        3e5, 310.0, 0.0))

"""
    three_zone_network(name)

시험 회로다. 바깥 온도는 T_H + s (t − 20)⁺ − s (t − 30)⁺ (Z2만 s ≠ 0). 출력: z 액체, 2상, 기체.
"""
function three_zone_network(name)
    keywords, flow, inlet_energy, outlet_energy, external_temperature, slope = THREE_ZONE_CASES[name]
    net = PhysicalNetwork()
    add_component!(net, "tank1", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=5e5,
        energy_spec=:internal_energy, reservoir_internal_energy_J_kg=inlet_energy), "s")
    add_component!(net, "source", FlowRateSource2P(; power_spec=:none), "s", "a")
    add_component!(net, "pipe", ThreeZonePipe2P(; keywords...), "a", "b", "h")
    add_component!(net, "tank2", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=101325,
        energy_spec=:internal_energy, reservoir_internal_energy_J_kg=outlet_energy), "b")
    add_component!(net, "env", ControlledTemperatureSource(), "ground", "h")
    system = BlockSystem()
    add_block!(system, "flow", Constant(flow))
    add_block!(system, "base", Constant(external_temperature))
    add_block!(system, "rise", Ramp(; slope=slope, start_time_s=20))
    add_block!(system, "fall", Ramp(; slope=-slope, start_time_s=30))
    add_block!(system, "sum", Sum([1, 1, 1]))
    connect!(system, ("base", 1), ("sum", 1))
    connect!(system, ("rise", 1), ("sum", 2))
    connect!(system, ("fall", 1), ("sum", 3))
    add_block!(system, "net", NetworkBlock(net))
    connect!(system, ("flow", 1), ("net", 1))
    connect!(system, ("sum", 1), ("net", 2))
    return system
end

@testset "501n. 3-Zone Pipe (2P)" begin
    @testset "1. 매개변수와 시작값" begin
        @test_throws ArgumentError ThreeZonePipe2P(; length_m=0)
        @test_throws ArgumentError ThreeZonePipe2P(; laminar_reynolds=5000, turbulent_reynolds=4000)
        @test_throws ArgumentError ThreeZonePipe2P(; heat_coefficient_spec=:dittus)
        pipe = ThreeZonePipe2P(; THREE_ZONE_BASE..., initial_temperature_K=293.15)
        @test NuriNetwork.component_states(pipe) == 13
        @test NuriNetwork.component_outputs(pipe) == 3
        states = NuriNetwork.initial_states(pipe)
        record = three_zone_record("Z1")
        # 시작 질량과 에너지는 Simscape 첫 기록과 같다.
        @test abs(states[4] - record["mass"][1]) <= 1e-9 * record["mass"][1]
        @test abs(states[2] - record["u_in"][1]) <= 1e-6 * record["u_in"][1]
    end

    @testset "2. Simscape 기록 (영역 길이 분율)" begin
        # Z2는 2상 → 기체 전환 순간 (t ≈ 32.8 s)에 영역 끝이 조금 늦어 9.5e-3까지 다르다 (보고서 "알려진 차이").
        limits = Dict("Z1" => 1e-4, "Z2" => 2e-2, "probe_K1" => 1e-4, "probe_G1" => 1e-4, "probe_G2" => 1e-3)
        for name in ("Z1", "Z2", "probe_K1", "probe_G1", "probe_G2")
            record = three_zone_record(name)
            time = record["t_s"]
            result = simulate(three_zone_network(name), BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8);
                t_end=time[end], n_steps=length(time) - 1)
            outputs = result.outputs["net"]
            for (k, column) in enumerate(("z_liq", "z_mix", "z_vap"))
                error = maximum(abs, outputs[k, :] .- record[column])
                println("THREE_ZONE $name $column error=$error")
                @test error <= limits[name]
            end
        end
    end

    @testset "3. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict("type" => "three_zone_pipe_2p",
            "length_m" => 3.0, "heat_coefficient_spec" => "colburn", "colburn_liquid" => [0.03, 0.8, 0.4],
            "energy_spec" => "quality", "initial_quality" => 0.2))
        @test component isa ThreeZonePipe2P
        @test component.colburn
        @test component.length_m == 3.0
    end
end
