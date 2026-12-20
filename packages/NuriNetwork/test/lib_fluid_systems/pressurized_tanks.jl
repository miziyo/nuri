# 504d 각 상의 보존식을 독립적으로 대입해 압력과 기체·액체 온도 결합을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

@testset "504d 가압 탱크" begin
    for model in (TankGIL, TankGTL)
        thermal = model === TankGTL
        @test_throws ArgumentError model(; total_volume_m3=5.0)
        @test_throws ArgumentError model(; total_volume_m3=-1.0)
        @test_throws ArgumentError model(; level_check=:none)
        @test_throws ArgumentError model(; initial_level_m=0.1)
        @test_throws ArgumentError model(; initial_level_m=0.05)
        @test_throws ArgumentError model(; gas_areas_m2=[0.1])
        @test_throws ArgumentError model(; gas_areas_m2=[0.1, 0.0])
        @test_throws ArgumentError model(; initial_pressure_Pa=0.0)
        @test_throws ArgumentError model(; initial_gas_temperature_K=Inf)
        @test_throws ArgumentError model(; initial_gas_temperature_K=0)
        @test_throws ArgumentError model(; capacity_check=:error, maximum_volume_m3=12.0)
        @test_throws ArgumentError model(; capacity_check=:error, maximum_volume_m3=4.0)
        for count in 1:6
            heights = 0.02 .* collect(1:count)
            areas = 0.0001 .* collect(1:count)
            component = model(; total_volume_m3=0.01, tank_area_m2=0.004, initial_level_m=0.75,
                initial_pressure_Pa=320000.0, initial_gas_temperature_K=303.0,
                inlet_heights_m=heights, inlet_areas_m2=areas)
            gas = component.gas.gas
            nodes = 5 + (thermal ? 2 * count + 1 : count)
            entries = nodes + 7 + (thermal ? 3 * count + 1 : count)
            states = thermal ? 4 : 3
            view = LocalView(collect(1:nodes), (nodes+1):entries, 1:states, 1:0, 1:2, 1:0)
            x = initial_states(component)
            @test length(x) == states
            @test NuriNetwork.component_states(component) == states
            @test NuriNetwork.component_outputs(component) == 2
            @test NuriNetwork.component_internals(component) == entries - nodes
            @test length(NuriNetwork.port_domains(component)) == nodes
            @test length(NuriNetwork.port_node_suffixes(component)) == nodes
            @test length(NuriNetwork.initial_internals(component)) == entries - nodes
            pressure, gas_temperature, liquid_mass = x
            liquid_volume = 0.003
            gas_volume = 0.007
            gas_density = NuriNetwork.gas_density(gas, gas_temperature, pressure)
            gas_mass = gas_volume * gas_density
            constant_gas = NuriNetwork.specific_gas_constant(gas.model)
            heat_cv = gas.model.specific_heat_J_kgK - constant_gas
            gas_energy = NuriNetwork.gas_enthalpy(gas, gas_temperature) - constant_gas * gas_temperature
            @test component.dead_gas_mass_kg ≈ 4e-6 * gas_density
            density = liquid_mass / liquid_volume
            z = fill(pressure, entries)
            point = NetworkPoint(z, copy(x), Float64[], 0)
            outputs = zeros(2)
            component_outputs!(outputs, component, view, point, nothing)
            @test outputs ≈ [0.003, 0.75]

            for gas_flow in (-0.001, 0.0, 0.001), liquid_sign in (-1, 0, 1)
                gas_power = 18.0 + gas_energy * gas_flow
                z[nodes+1] = gas_flow * 0.3
                z[nodes+2] = gas_power * 0.3
                z[nodes+4] = gas_flow * 0.7
                z[nodes+5] = gas_power * 0.7 - 8
                z[nodes+7] = 8.0
                liquid_flow = 0.0
                liquid_power = 0.0
                for i in 1:count
                    flow = 0.027 * liquid_sign * i
                    liquid_flow += flow
                    if thermal
                        energy = 1.6e5 * flow
                        z[nodes+7+3*i-2] = flow
                        z[nodes+7+3*i-1] = energy
                        liquid_power += energy + 9.81 * (heights[i] - 0.75) * flow
                    else
                        z[nodes+7+i] = flow
                    end
                end
                if thermal
                    z[end] = 900.0
                    liquid_power += z[end]
                end
                dx = zeros(states)
                state_derivatives!(dx, component, view, point, nothing)
                pressure_rate, gas_rate, mass_rate = dx
                @test mass_rate ≈ liquid_flow atol=1e-16
                @test all(isfinite, dx)
                # 기체 질량식으로 구한 액체 체적 변화율을 양쪽 에너지식에 다시 넣는다.
                volume_rate = gas_volume * (pressure_rate / pressure - gas_rate / gas_temperature) -
                    gas_flow / gas_density
                stored = (gas_mass + component.dead_gas_mass_kg) * heat_cv * gas_rate + gas_energy * gas_flow
                @test stored - pressure * volume_rate ≈ gas_power atol=1e-10
                if thermal
                    fluid = component.liquid.chamber.fluid
                    temperature = x[4]
                    expansion = NuriNetwork.tl_expansion(fluid, temperature, pressure).value
                    bulk = NuriNetwork.tl_bulk_modulus(fluid, temperature, pressure).value
                    heat_cp = NuriNetwork.tl_specific_heat(fluid, temperature, pressure).value
                    energy = NuriNetwork.tl_internal_energy(fluid, temperature, pressure).value
                    @test liquid_mass * (pressure_rate / bulk - expansion * dx[4]) +
                        density * volume_rate ≈ mass_rate atol=1e-12
                    # dU = u dm + (m + m₀) du. 마지막 항은 액체가 기체에 한 일이다.
                    slope_p = (pressure / bulk - temperature * expansion) / density
                    slope_T = heat_cp - pressure * expansion / density
                    internal_rate = slope_p * pressure_rate + slope_T * dx[4]
                    storage = energy * mass_rate + (liquid_mass + component.liquid.dead_mass_kg) * internal_rate
                    @test storage + pressure * volume_rate ≈ liquid_power atol=1e-9
                else
                    slope = NuriNetwork.liquid_density_slope(component.liquid.fluid, pressure)
                    @test density * volume_rate + liquid_volume * slope * pressure_rate ≈ mass_rate atol=1e-12
                end
            end

            for (index, value) in ((1, -1.0), (2, NaN), (2, 0.0), (3, -1.0), (3, 5 * liquid_mass))
                point.x[index] = value
                @test_throws DomainError component_outputs!(outputs, component, view, point, nothing)
                @test_throws DomainError state_derivatives!(zeros(states), component, view, point, nothing)
                point.x[index] = x[index]
            end
            if thermal
                point.x[4] = -1.0
                @test_throws DomainError component_outputs!(outputs, component, view, point, nothing)
                point.x[4] = x[4]
            end
            point.z[6] = -1.0
            @test_throws DomainError component_outputs!(outputs, component, view, point, nothing)
        end
    end
end
