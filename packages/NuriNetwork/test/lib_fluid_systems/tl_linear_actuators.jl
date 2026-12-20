# 502i 열액체 작동기의 질량·에너지 수지, 부호, 열 포트와 뉴턴 보정 크기를 검증한다.
@testset "502i 열액체 직선 작동기" begin
    for model in (SingleActingActuatorTL, DoubleActingActuatorTL)
        @test_throws ArgumentError model(; orientation=:other)
        @test_throws ArgumentError model(; stroke_m=-0.1)
        @test_throws ArgumentError model(; initial_position_m=0.12)
        @test_throws ArgumentError model(; orientation=:negative, initial_position_m=0.01)
        @test_throws ArgumentError model(; transition_m=0)
        @test_throws ArgumentError model(; friction=true, preload_force_N=-1)
        @test_throws ArgumentError model(; leakage=true)
        @test_throws ArgumentError model(; dynamic_compressibility=0)
        @test_throws ArgumentError model(; environment_pressure_Pa=-1)
        @test model().parts[1][2] isa TranslationalMechanicalConverterTL
    end
    @test_throws ArgumentError SingleActingActuatorTL(; dynamic_compressibility=false, nominal_temperature_K=1)
    @test_throws ArgumentError DoubleActingActuatorTL(; dynamic_compressibility=false, nominal_pressure_a_Pa=1e15)
    @test_throws ArgumentError DoubleActingActuatorTL(; initial_temperature_b_K=-1)
    @test_throws ArgumentError DoubleActingActuatorTL(; piston_area_b_m2=-1)
    @test_throws ArgumentError SingleActingActuatorTL(; cushion=true, plunger_area_m2=0)
    for orientation in (:positive, :negative), travel in (0.0, 0.04, 0.1)
        direction = orientation === :positive ? 1.0 : -1.0
        pair = DoubleActingActuatorTL(; orientation, initial_position_m=direction * travel,
            piston_area_b_m2=0.007, dynamic_compressibility=false, initial_pressure_a_Pa=3e6,
            initial_pressure_b_Pa=1.2e6, initial_temperature_a_K=315, initial_temperature_b_K=320,
            nominal_pressure_a_Pa=2e6, nominal_temperature_a_K=315, nominal_temperature_b_K=320)
        for i in 1:2
            chamber = pair.parts[i][2]
            base = chamber.chamber
            area = i == 1 ? 0.01 : 0.007
            gain = i == 1 ? direction * area : -direction * area
            position = i == 1 ? travel : 0.1 - travel
            volume = 1e-5 + area * position
            @test base.gain == gain
            @test base.dead_volume_m3 + base.gain * base.initial_displacement ≈ volume
            pressure, temperature, displacement = initial_states(chamber)
            fluid = base.fluid
            nominal = NuriNetwork.tl_density(fluid, chamber.nominal_temperature_K, chamber.nominal_pressure_Pa).value
            @test nominal == chamber.nominal_density_kg_m3
            energy = NuriNetwork.tl_internal_energy(fluid, temperature, pressure).value
            heat_capacity = NuriNetwork.tl_specific_heat(fluid, temperature, pressure).value
            expansion = NuriNetwork.tl_expansion(fluid, temperature, pressure).value
            density = NuriNetwork.tl_density(fluid, temperature, pressure).value
            modulus = NuriNetwork.tl_bulk_modulus(fluid, temperature, pressure).value
            # 등밀도 과정의 비열은 c_p − T α² β/ρ다.
            specific_heat = heat_capacity - temperature * expansion^2 * modulus / density
            view = LocalView([1, 2, 3, 4, 5], 6:10, 1:3, 1:0, 1:0, 1:0)
            for velocity in (-0.02, 0.0, 0.02)
                rate = gain * velocity
                flow = nominal * rate
                power = (nominal * energy + pressure) * rate
                values = [pressure, temperature, velocity, 0.0, temperature, flow, power, temperature, 0.0, energy]
                point = NetworkPoint(values, initial_states(chamber), Float64[], 0.0)
                residual = zeros(10)
                jacobian = zeros(10, 10)
                evaluate!(residual, jacobian, chamber, view, point, nothing)
                @test residual[1] == flow
                @test residual[2] == power
                @test residual[3] == -residual[4]
                @test residual[3] * velocity ≈ (101325 - pressure) * rate
                @test abs(residual[6]) < 1e-14
                @test jacobian[6, 3] == -nominal * gain
                @test jacobian[6, 4] == nominal * gain
                @test jacobian[3, 1] == -gain
                @test jacobian[4, 1] == gain
                derivative = zeros(3)
                state_derivatives!(derivative, chamber, view, point, nothing)
                @test iszero(derivative[1])
                @test iszero(derivative[2])
                @test derivative[3] == velocity
                values[9] = 25.0
                state_derivatives!(derivative, chamber, view, point, nothing)
                @test derivative[1] ≈ derivative[2] * expansion * modulus
                @test derivative[2] * specific_heat * nominal * volume ≈ 25.0
            end
        end
    end
    network = PhysicalNetwork()
    pair = DoubleActingActuatorTL(; friction=true, cushion_a=true, cushion_b=true)
    add_component!(network, "pair", pair, "a", "b", "rod", "ground", "left", "right")
    @test length(network.components) == 8
    for name in ("a", "b", "pair/fluid_a", "pair/fluid_b")
        @test haskey(network.nodes, name * NuriNetwork.THERMAL_LIQUID_ENERGY_SUFFIX)
    end
    @test network.connections[2][end] == network.nodes["left"]
    @test network.connections[4][end] == network.nodes["right"]
    cushion = CylinderCushionTL()
    view = LocalView([1, 2, 3, 4, 5, 6], 7:24, 1:1, 1:0, 1:0, 1:0)
    for sign in (-1.0, 1.0)
        point = NetworkPoint([3e6, 310.0, 3e6 - sign * 1e4, 310.0, 0.0, 0.0], [0.0], Float64[], 0.0)
        @test NuriNetwork.newton_step_scale(cushion, view, point, [sign * 2e4, 0.0, 0.0]) == 0.5
        @test NuriNetwork.newton_step_scale(cushion, view, point, [sign * 5e3, 0.0, 0.0]) == 1
    end
end
