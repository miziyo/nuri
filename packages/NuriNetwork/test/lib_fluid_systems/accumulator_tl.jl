# 504b 열액체 축압기의 초기화, 상단 접촉, 질량식과 제1법칙을 따로 검증한다.
using NuriNetwork: LocalView, NetworkPoint

@testset "504b 열액체 축압기" begin
    model = GasChargedAccumulatorTL
    @test_throws ArgumentError model(; total_volume_m3=0.0)
    @test_throws ArgumentError model(; dead_volume_m3=0.0)
    @test_throws ArgumentError model(; dead_volume_m3=0.008)
    @test_throws ArgumentError model(; initial_volume_m3=0)
    @test_throws ArgumentError model(; initial_volume_m3=0.008)
    @test_throws ArgumentError model(; initial_temperature_K=0.0)
    @test_throws ArgumentError model(; precharge_gauge_Pa=-1.0)
    @test_throws ArgumentError model(; area_m2=0.0)
    @test_throws ArgumentError model(; polytropic_index=0.0)
    @test_throws ArgumentError model(; stiffness_Pa_m3=0.0)
    @test_throws ArgumentError model(; damping_Pa_s_m6=-1.0)
    fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    @test_throws ArgumentError NuriNetwork.with_domain_parameters(model(; initial_temperature_K=1.0), (fluid,))
    @test_throws ArgumentError NuriNetwork.with_domain_parameters(model(; precharge_gauge_Pa=1e10), (fluid,))
    view = LocalView([1, 2, 3], 4:7, 1:2, 1:0, 1:0, 1:0)
    for damping in (0.0, 1e13)
        component = model(; total_volume_m3=0.004, dead_volume_m3=0.003, precharge_gauge_Pa=9e5,
            damping_Pa_s_m6=damping, initial_volume_m3=0.00099, initial_temperature_K=310.0)
        preload = fluid.atmospheric_pressure_Pa + 9e5
        full = preload * (4 / 3)^1.4
        @test initial_states(component)[1] ≈ preload * (0.004 / 0.00301)^1.4
        @test initial_states(component)[2] == 310.0
        @test NuriNetwork.component_states(component) == 2
        @test NuriNetwork.component_internals(component) == 4
        @test length(NuriNetwork.initial_internals(component)) == 4
        @test_throws DomainError NuriNetwork.accumulator_volume_tl(component, preload, 0.1, 1000.0)
        for pressure in (preload + 1000.0, full - 100.0, full + 1.0, full + 2e5)
            for flow in (-0.018, 0.0, 0.02), heat in (-500.0, 0.0, 400.0)
                temperature = 317.0
                density = NuriNetwork.tl_density(fluid, temperature, pressure).value
                expansion = NuriNetwork.tl_expansion(fluid, temperature, pressure).value
                bulk = NuriNetwork.tl_bulk_modulus(fluid, temperature, pressure).value
                specific_heat = NuriNetwork.tl_specific_heat(fluid, temperature, pressure).value
                enthalpy = NuriNetwork.tl_internal_energy(fluid, temperature, pressure).value + pressure / density
                volume, slope = NuriNetwork.accumulator_volume_tl(component, pressure, flow, density)
                gas = 0.004 - volume
                gas_pressure = preload * (0.004 / gas)^1.4
                stop = pressure > full ? 1e10 + damping * max(flow, 0.0) / density : 0.0
                @test pressure ≈ gas_pressure + stop * (volume - 0.001) rtol=1e-13
                @test slope ≈ 1.4 * gas_pressure / gas + stop rtol=1e-13
                power = flow * (enthalpy + 3000.0)
                values = [pressure, temperature, temperature, flow, power, temperature, heat]
                point = NetworkPoint(values, [pressure, temperature], Float64[], 0.0)
                rates = zeros(2)
                state_derivatives!(rates, component, view, point, nothing)
                pressure_rate, temperature_rate = rates
                volume_rate = pressure_rate / slope
                mass = density * volume
                mass_rate = mass * (pressure_rate / bulk - expansion * temperature_rate) + density * volume_rate
                @test mass_rate ≈ flow atol=1e-13
                # dU/dt + p dV/dt = Φ + Q. 체적 변화에 따른 경계 일을 포함한다.
                first_law = mass * specific_heat * temperature_rate - volume * temperature * expansion * pressure_rate
                @test first_law + enthalpy * mass_rate ≈ power + heat atol=1e-9
                @test component_outputs!(Float64[], component, view, point, nothing) === nothing
                point.x[2] = 1.0
                @test_throws DomainError component_outputs!(Float64[], component, view, point, nothing)
                point.x[2] = temperature
                point.x[1] = preload
                @test_throws DomainError component_outputs!(Float64[], component, view, point, nothing)
            end
        end
    end
end
