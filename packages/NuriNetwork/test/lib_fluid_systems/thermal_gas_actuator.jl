# 502j 기체 압축과 열 유입을 독립 식으로 검증하고 기체 마디의 자동 확장을 검사한다.
@testset "502j 열액체·기체 작동기" begin
    @test_throws ArgumentError DoubleActingActuatorTLG(; piston_area_a_m2=0)
    @test_throws ArgumentError DoubleActingActuatorTLG(; piston_area_b_m2=0)
    @test_throws ArgumentError DoubleActingActuatorTLG(; gas_port_area_m2=0)
    @test_throws ArgumentError DoubleActingActuatorTLG(; stroke_m=0)
    @test_throws ArgumentError DoubleActingActuatorTLG(; orientation=:negative, initial_position_m=0.01)
    @test_throws ArgumentError DoubleActingActuatorTLG(; initial_pressure_b_Pa=-1)
    @test_throws ArgumentError DoubleActingActuatorTLG(; initial_temperature_b_K=0)
    @test_throws ArgumentError DoubleActingActuatorTLG(; environment_spec_a=:undefined)
    @test_throws ArgumentError DoubleActingActuatorTLG(; environment_pressure_b_Pa=-1)
    for orientation in (:positive, :negative), travel in (0.0, 0.04, 0.1)
        direction = orientation === :positive ? 1.0 : -1.0
        actuator = DoubleActingActuatorTLG(; orientation, initial_position_m=direction * travel,
            initial_pressure_a_Pa=3e6, initial_pressure_b_Pa=6e5, initial_temperature_b_K=300,
            piston_area_b_m2=0.007, environment_spec_a=:specified, environment_pressure_a_Pa=150000,
            environment_spec_b=:specified, environment_pressure_b_Pa=120000)
        chamber = actuator.gas
        volume = 1e-4 + 0.007 * (0.1 - travel)
        @test initial_states(actuator.liquid) == [3e6, 293.15, direction * travel]
        @test initial_states(chamber) ≈ [6e5, 300, direction * (travel - 0.1)]
        @test chamber.dead_volume_m3 + chamber.gain * chamber.initial_displacement ≈ volume
        @test chamber.used_environment_pressure_Pa == 120000
        @test actuator.liquid.used_environment_pressure_Pa == 150000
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
    @test_throws ArgumentError DoubleActingActuatorTLG(; initial_temperature_a_K=0)
    @test_throws ArgumentError DoubleActingActuatorTLG(; dynamic_compressibility=false, nominal_temperature_a_K=1)
    for spec_a in (:atmospheric, :specified), spec_b in (:atmospheric, :specified)
        pair = DoubleActingActuatorTLG(; environment_spec_a=spec_a, dynamic_compressibility=false,
            environment_spec_b=spec_b, environment_pressure_a_Pa=150000, environment_pressure_b_Pa=120000)
        @test pair.liquid.chamber.used_environment_pressure_Pa == (spec_a == :specified ? 150000 : 101325)
        @test pair.gas.used_environment_pressure_Pa == (spec_b == :specified ? 120000 : 101325)
    end
    network = PhysicalNetwork()
    pair = DoubleActingActuatorTLG()
    @test_throws ArgumentError add_component!(network, "test", pair, "a", "b", "rod", "ground")
    @test_throws ArgumentError add_component!(network, "test", pair, "a", "a", "rod", "ground", "ha", "hb")
    @test isempty(network.components)
    @test isempty(network.nodes)
    add_component!(network, "test", pair, "a", "b", "rod", "ground", "ha", "hb")
    @test length(network.components) == 4
    @test network.node_domains[network.nodes["b"]] === NuriNetwork.Gas
    thermal = "a" * NuriNetwork.THERMAL_LIQUID_ENERGY_SUFFIX
    @test network.node_domains[network.nodes[thermal]] === NuriNetwork.ThermalLiquidEnergy
    @test network.connections[1][2] == network.nodes[thermal]
    @test network.connections[1][end] == network.nodes["ha"]
    @test network.connections[2][end] == network.nodes["hb"]
    energy = "b" * NuriNetwork.THERMAL_LIQUID_ENERGY_SUFFIX
    @test network.node_domains[network.nodes[energy]] === NuriNetwork.GasEnergy
    @test network.connections[2][2] == network.nodes[energy]
    @test_throws ArgumentError add_component!(network, "test", pair, "a", "b", "rod", "ground", "ha", "hb")
    @test length(network.components) == 4
end
