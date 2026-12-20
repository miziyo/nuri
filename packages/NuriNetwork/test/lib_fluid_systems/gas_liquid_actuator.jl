# 502h 기체 압축과 열 유입을 독립 식으로 검증하고 기체 마디의 자동 확장을 검사한다.
@testset "502h 등온 액체·기체 작동기" begin
    @test_throws ArgumentError DoubleActingActuatorGIL(; piston_area_a_m2=0)
    @test_throws ArgumentError DoubleActingActuatorGIL(; piston_area_b_m2=0)
    @test_throws ArgumentError DoubleActingActuatorGIL(; gas_port_area_m2=0)
    @test_throws ArgumentError DoubleActingActuatorGIL(; stroke_m=0)
    @test_throws ArgumentError DoubleActingActuatorGIL(; orientation=:negative, initial_position_m=0.01)
    @test_throws ArgumentError DoubleActingActuatorGIL(; initial_pressure_b_Pa=-1)
    @test_throws ArgumentError DoubleActingActuatorGIL(; initial_temperature_b_K=0)
    @test_throws ArgumentError DoubleActingActuatorGIL(; environment_spec_a=:undefined)
    @test_throws ArgumentError DoubleActingActuatorGIL(; environment_pressure_b_Pa=-1)
    for orientation in (:positive, :negative), travel in (0.0, 0.04, 0.1)
        direction = orientation === :positive ? 1.0 : -1.0
        actuator = DoubleActingActuatorGIL(; orientation, initial_position_m=direction * travel,
            initial_pressure_a_Pa=3e6, initial_pressure_b_Pa=6e5, initial_temperature_b_K=300,
            piston_area_b_m2=0.007, environment_spec_a=:specified, environment_pressure_a_Pa=150000,
            environment_spec_b=:specified, environment_pressure_b_Pa=120000)
        chamber = actuator.gas
        volume = 1e-5 + 0.007 * (0.1 - travel)
        @test initial_states(actuator.liquid) == [3e6, direction * travel]
        @test initial_states(chamber) ≈ [6e5, 300, direction * (travel - 0.1)]
        @test chamber.dead_volume_m3 + chamber.gain * chamber.initial_displacement ≈ volume
        @test chamber.used_environment_pressure_Pa == 120000
        @test actuator.liquid.interface.environment_pressure_Pa == 150000
        model = chamber.gas.model
        gamma = model.specific_heat_J_kgK / model.specific_heat_volume_J_kgK
        view = LocalView([1, 2, 3, 4, 5], 6:9, 1:3, 1:0, 1:0, 1:0)
        for speed in (-0.02, 0.0, 0.02)
            # 밀폐된 기체의 단열 지수 pV^γ와 TV^(γ−1)은 일정하다.
            values = [6e5, 300.0, direction * speed, 0.0, 300.0, 0.0, 0.0, 300.0, 0.0]
            point = NetworkPoint(values, initial_states(chamber), Float64[], 0.0)
            derivative = zeros(3)
            state_derivatives!(derivative, chamber, view, point, nothing)
            @test derivative[1] ≈ gamma * 6e5 * 0.007 * speed / volume
            @test derivative[2] ≈ (gamma - 1) * 300 * 0.007 * speed / volume
            @test derivative[3] == direction * speed
            # 열 포트로 30 W를 추가하면 기체의 내부 에너지 변화율도 30 W 늘어난다.
            values[9] = 30.0
            heated = similar(derivative)
            state_derivatives!(heated, chamber, view, point, nothing)
            mass = volume * NuriNetwork.gas_density(chamber.gas, 300.0, 6e5)
            @test mass * model.specific_heat_volume_J_kgK * (heated[2] - derivative[2]) ≈ 30.0
        end
    end
    @test_throws ArgumentError DoubleActingActuatorGIL(; environment_model=:unknown)
    @test_throws ArgumentError DoubleActingActuatorGIL(; environment_model=:simscape_r2026a,
        environment_pressure_b_Pa=-1)
    for spec_a in (:atmospheric, :specified), spec_b in (:atmospheric, :specified)
        pair = DoubleActingActuatorGIL(; environment_model=:simscape_r2026a, environment_spec_a=spec_a,
            environment_spec_b=spec_b, environment_pressure_a_Pa=150000, environment_pressure_b_Pa=120000)
        shared = spec_a == spec_b == :specified ? 150000.0 : 101325.0
        @test pair.liquid.interface.environment_pressure_Pa == shared
        @test pair.gas.used_environment_pressure_Pa == shared
    end
    network = PhysicalNetwork()
    pair = DoubleActingActuatorGIL()
    @test_throws ArgumentError add_component!(network, "test", pair, "a", "b", "rod", "ground")
    @test_throws ArgumentError add_component!(network, "test", pair, "a", "a", "rod", "ground", "wall")
    @test isempty(network.components)
    @test isempty(network.nodes)
    add_component!(network, "test", pair, "a", "b", "rod", "ground", "wall")
    @test length(network.components) == 4
    @test network.node_domains[network.nodes["b"]] === NuriNetwork.Gas
    energy = "b" * NuriNetwork.THERMAL_LIQUID_ENERGY_SUFFIX
    @test network.node_domains[network.nodes[energy]] === NuriNetwork.GasEnergy
    @test network.connections[2][2] == network.nodes[energy]
    @test_throws ArgumentError add_component!(network, "test", pair, "a", "b", "rod", "ground", "wall")
    @test length(network.components) == 4
end
