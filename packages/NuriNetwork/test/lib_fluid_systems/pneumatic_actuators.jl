# 502k 공압 작동기. 밀폐 챔버의 질량·열·일 및 수증기 수지를 따로 확인한다.
@testset "502k 기체와 습공기의 단동·복동 작동기" begin
    for model in (SingleActingActuatorG, DoubleActingActuatorG, SingleActingActuatorMA, DoubleActingActuatorMA)
        @test_throws ArgumentError model(; initial_position_m=-0.001)
        @test_throws ArgumentError model(; initial_position_m=0.1001)
        @test_throws ArgumentError model(; orientation=:negative, initial_position_m=0.001)
        @test_throws ArgumentError model(; stroke_m=0)
        @test_throws ArgumentError model(; port_area_a_m2=0)
        @test_throws ArgumentError model(; environment_spec=:other)
        @test_throws ArgumentError model(; environment_pressure_Pa=-1)
        @test_throws ArgumentError model(; stiffness_N_m=-1)
    end
    @test_throws ArgumentError SingleActingActuatorG(; initial_temperature_K=0)
    @test_throws ArgumentError SingleActingActuatorMA(; initial_humidity=-0.1)
    @test_throws ArgumentError DoubleActingActuatorMA(; humidity_spec_b=:other)
    @test_throws ArgumentError DoubleActingActuatorMA(; condensation_time_constant_a_s=-1)
    for model in (DoubleActingActuatorG, DoubleActingActuatorMA)
        @test_throws ArgumentError model(; same_fluid=1)
        @test_throws ArgumentError model(; port_area_b_m2=-1)
        @test_throws ArgumentError model(; piston_area_b_m2=0)
        @test_throws ArgumentError model(; dead_volume_a_m3=0)
        @test_throws ArgumentError model(; initial_pressure_b_Pa=0)
        @test length(model(; same_fluid=false).parts) == 4
        @test length(model().parts) == 5
        moist = model === DoubleActingActuatorMA
        for orientation in (:positive, :negative), travel in (0.0, 0.04, 0.1)
            direction = orientation === :positive ? 1.0 : -1.0
            actuator = model(; orientation, initial_position_m=direction * travel,
                piston_area_b_m2=0.007, initial_pressure_a_Pa=4e5, initial_pressure_b_Pa=2.4e5,
                initial_temperature_a_K=305, initial_temperature_b_K=300)
            for i in 1:2
                component = actuator.parts[i][2]
                chamber = moist ? component.chamber : component
                area = i == 1 ? 0.01 : 0.007
                sign = i == 1 ? direction : -direction
                volume = 1e-5 + area * (i == 1 ? travel : 0.1 - travel)
                states = initial_states(component)
                pressure, temperature = states
                @test chamber.gain ≈ area * sign
                @test chamber.dead_volume_m3 + chamber.gain * states[end] ≈ volume
                @test pressure == (i == 1 ? 4e5 : 2.4e5)
                @test temperature == (i == 1 ? 305 : 300)
                @test NuriNetwork.component_outputs(component) == 0
                if moist
                    humidity = states[3]
                    constant = NuriNetwork.moist_air_gas_constant(chamber.air, humidity)
                    specific_heat = NuriNetwork.moist_air_specific_heat(chamber.air, temperature, humidity) - constant
                    view = LocalView(collect(1:6), 7:10, 1:4, 1:0, 1:0, 1:0)
                else
                    constant = NuriNetwork.specific_gas_constant(chamber.gas.model)
                    specific_heat = chamber.gas.model.specific_heat_volume_J_kgK
                    view = LocalView(collect(1:5), 6:9, 1:3, 1:0, 1:0, 1:0)
                end
                mass = pressure * volume / (constant * temperature)
                for velocity in (-0.02, 0.0, 0.02), heat in (0.0, 25.0)
                    if moist
                        values = [pressure, temperature, humidity, velocity, 0.0, temperature, 0.0, 0.0, 0.0, heat]
                    else
                        values = [pressure, temperature, velocity, 0.0, temperature, 0.0, 0.0, temperature, heat]
                    end
                    point = NetworkPoint(values, states, Float64[], 0.0)
                    rates = zeros(length(states))
                    state_derivatives!(rates, component, view, point, nothing)
                    volume_rate = area * sign * velocity
                    @test rates[end] == velocity
                    # pV = mRT에서 dm/dt = 0. 일과 열은 내부 에너지 변화만 일으킨다.
                    @test rates[1] / pressure + volume_rate / volume ≈ rates[2] / temperature atol=1e-10
                    @test mass * specific_heat * rates[2] ≈ heat - pressure * volume_rate atol=1e-10
                    if moist
                        @test rates[3] == 0
                    end
                end
            end
        end
        net = PhysicalNetwork()
        @test_throws ArgumentError add_component!(net, "pair", model(), "a", "b", "rod", "ground", "ha")
        @test isempty(net.nodes)
        add_component!(net, "pair", model(), "a", "b", "rod", "ground", "ha", "hb")
        @test length(net.components) == 5
        @test net.connections[1][end] == net.nodes["ha"]
        @test net.connections[2][end] == net.nodes["hb"]
        @test length(net.connections[3]) == (moist ? 6 : 4)
        if moist
            @test net.connections[1][3] == net.nodes["a" * NuriNetwork.MOIST_AIR_WATER_SUFFIX]
            @test net.connections[2][3] == net.nodes["b" * NuriNetwork.MOIST_AIR_WATER_SUFFIX]
        end
    end
end
