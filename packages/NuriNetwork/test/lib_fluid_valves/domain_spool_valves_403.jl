# 작업 403: 분야별 (G, TL, MA, 2P) 방향 밸브. 스풀 위치가 일정하면 경로마다 같은 면적의 고정 국부 조임을 둔 망과 같은 해다.

# 분야별 공급 저장조, 탱크 저장조, 체적실 하나 (열 저항 + 벽 열 질량, 압력 센서)를 만든다.
function domain_valve_supply(domain)
    if domain === :G
        return ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=3e5, area_m2=1e-3)
    elseif domain === :TL
        return ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=5e5, area_m2=1e-3)
    elseif domain === :MA
        return ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, area_m2=1e-3)
    end
    return Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=3e5, energy_spec=:superheating,
        reservoir_superheating_K=20.0, area_m2=1e-3)
end

function domain_valve_tank(domain)
    if domain === :G
        return ReservoirG(; area_m2=1e-3)
    elseif domain === :TL
        return ReservoirTL(; area_m2=1e-3)
    elseif domain === :MA
        return ReservoirMA(; area_m2=1e-3)
    end
    return Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=1.5e5, energy_spec=:superheating,
        reservoir_superheating_K=10.0, area_m2=1e-3)
end

function domain_valve_chamber(domain)
    if domain === :G
        return ConstantVolumeChamberG(; volume_m3=1e-3, initial_pressure_Pa=1.5e5)
    elseif domain === :TL
        return ConstantVolumeChamberTL(; volume_m3=1e-3, initial_pressure_Pa=2e5)
    elseif domain === :MA
        return ConstantVolumeChamberMA(; volume_m3=1e-3, initial_pressure_Pa=1.2e5)
    end
    return ConstantVolumeChamber2P(; volume_m3=1e-3, energy_spec=:temperature, initial_pressure_Pa=2e5,
        initial_temperature_K=420.0)
end

# 체적실 압력 센서 (절대 압력).
function domain_valve_sensor(domain)
    if domain === :G
        return PressureTemperatureSensorG()
    elseif domain === :TL
        return PressureTemperatureSensorTL()
    elseif domain === :MA
        return PressureTemperatureSensorMA()
    end
    return PressureInternalEnergySensor2P()
end

# 4방향 망: P (공급), T (탱크), A와 B (체적실). parts는 (이름, 부품, 절점들) 목록이다.
function domain_four_way_network(domain, parts)
    network = PhysicalNetwork()
    if domain === :MA
        add_component!(network, "properties", MoistAirPropertiesMA(), "p")
    elseif domain === :TwoPhase
        add_component!(network, "properties", TwoPhaseFluidProperties2P(), "p")
    end
    add_component!(network, "supply", domain_valve_supply(domain), "p")
    add_component!(network, "tank", domain_valve_tank(domain), "t")
    for (name, component, nodes) in parts
        add_component!(network, name, component, nodes...)
    end
    for side in ("a", "b")
        add_component!(network, "chamber_$side", domain_valve_chamber(domain), side, "h$side")
        add_component!(network, "wall_resistance_$side", ThermalResistance(; resistance_K_W=0.5), "h$side", "w$side")
        wall_temperature_K = domain === :TwoPhase ? 420.0 : 293.15
        wall = ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=500, initial_temperature_K=wall_temperature_K)
        add_component!(network, "wall_$side", wall, "w$side")
        add_component!(network, "sensor_$side", domain_valve_sensor(domain), side)
    end
    return network
end

function domain_network_outputs(network, inputs)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (k, value) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude=0.0, bias=value, frequency_Hz=1.0, phase_rad=0.0))
        connect!(system, ("u$k", 1), ("net", k))
    end
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    return simulate(system, method; t_end=0.1, n_steps=10).outputs["net"]
end

const DOMAIN_VALVE_CASES = (
    (:G, FourWayThreePositionValveG, LocalRestrictionG),
    (:TL, FourWayThreePositionValveTL, LocalRestrictionTL),
    (:MA, FourWayThreePositionValveMA, LocalRestrictionMA),
    (:TwoPhase, FourWayThreePositionValve2P, LocalRestriction2P),
)

@testset "403. 분야별 4방향 밸브: 같은 면적 고정 국부 조임 네 개와 같은 해" begin
    for (domain, valve_type, restriction_type) in DOMAIN_VALVE_CASES
        valve = valve_type(; offset_PA_m=-5e-4, offset_BT_m=2e-4, maximum_opening_m=4e-3, maximum_area_m2=2e-5,
            port_area_m2=1e-3, smoothing_factor=0.01)
        position = 1.5e-3
        valve_outputs = domain_network_outputs(domain_four_way_network(domain, [("valve", valve, ("p", "a", "b", "t"))]),
            [position])
        parts = Tuple{String, Component, Tuple}[]
        path_nodes = (("p", "a"), ("p", "b"), ("a", "t"), ("b", "t"))
        for (k, path) in enumerate(valve.paths)
            area = NuriNetwork.path_area(valve.area, NuriNetwork.path_opening(path, position))
            restriction = restriction_type(; restriction_type=:fixed, restriction_area_m2=area, area_m2=1e-3)
            if domain === :G || domain === :MA
                # 기체·습공기 밸브는 이상 노즐 유량 식을 쓴다 (작업 175).
                restriction = NuriNetwork.valve_nozzle(restriction)
            elseif domain === :TwoPhase
                # 2상 밸브는 압력 회복이 없는 오리피스 식을 쓴다 (작업 175b).
                restriction = NuriNetwork.two_phase_valve(restriction, false)
            end
            push!(parts, ("path_$k", restriction, path_nodes[k]))
        end
        reference = domain_network_outputs(domain_four_way_network(domain, parts), Float64[])
        difference = maximum(abs, valve_outputs .- reference) / maximum(abs, reference)
        println("DOMAIN_VALVE_403 $domain 상대 차이 = $difference")
        @test difference <= 1e-9
        # 체적실 상태가 실제로 바뀌어야 비교가 뜻이 있다.
        @test any(valve_outputs[:, end] .!= valve_outputs[:, 1])
    end
end

@testset "403. 분야별 방향 밸브의 경로와 포트" begin
    @test length(TwoWayDirectionalValveG().paths) == 1
    @test length(ThreeWayDirectionalValveG().paths) == 2
    @test length(port_domains(ThreeWayDirectionalValveTL())) == 6
    @test length(port_domains(TwoWayDirectionalValveMA())) == 2 * length(port_domains(LocalRestrictionMA())) ÷ 2
    two_position = FourWayTwoPositionValveTL(; maximum_opening_m=4e-3)
    @test [path.offset_m for path in two_position.paths] == [0.0, 4e-3, 4e-3, 0.0]
    @test component_internals(FourWayTwoPositionValve2P()) == 4 * component_internals(LocalRestriction2P())
    @test length(ThreeWayDirectionalValveMA().paths) == 2
    @test length(FourWayTwoPositionValveMA().paths) == 4
    @test length(TwoWayDirectionalValveTL().paths) == 1
    @test_throws ArgumentError FourWayThreePositionValveG(; maximum_area_m2=2e-2)
    @test_throws ArgumentError TwoWayDirectionalValveTL(; parameterization=:other)
end
