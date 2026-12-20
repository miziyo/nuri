# 504a 축압기의 저장 질량, 기체·스프링 압력, 접촉 기울기와 경계 조건.
using NuriNetwork: NetworkPoint, LocalView, evaluate!

@testset "504a 등온 액체 축압기" begin
    @test_throws ArgumentError GasChargedAccumulatorIL(; total_volume_m3=0)
    @test_throws ArgumentError GasChargedAccumulatorIL(; dead_volume_m3=0)
    @test_throws ArgumentError GasChargedAccumulatorIL(; dead_volume_m3=1e-50)
    @test_throws ArgumentError GasChargedAccumulatorIL(; dead_volume_m3=0.008)
    @test_throws ArgumentError GasChargedAccumulatorIL(; polytropic_index=0)
    @test_throws ArgumentError GasChargedAccumulatorIL(; initial_volume_m3=0.00798)
    @test_throws ArgumentError GasChargedAccumulatorIL(; precharge_pressure_Pa=NaN)
    @test_throws ArgumentError SpringLoadedAccumulatorIL(; capacity_m3=0)
    @test_throws ArgumentError SpringLoadedAccumulatorIL(; preload_pressure_Pa=-1.0)
    @test_throws ArgumentError SpringLoadedAccumulatorIL(; full_pressure_Pa=1e6)
    @test_throws ArgumentError SpringLoadedAccumulatorIL(; full_pressure_Pa=0.9e6)
    for model in (GasChargedAccumulatorIL, SpringLoadedAccumulatorIL)
        @test_throws ArgumentError model(; initial_volume_m3=-1e-10)
        @test_throws ArgumentError model(; dynamic_compressibility=1)
        @test_throws ArgumentError model(; stiffness_Pa_m3=Inf)
        @test_throws ArgumentError model(; stiffness_Pa_m3=0)
        gas = model === GasChargedAccumulatorIL
        fluid = IsothermalLiquidFluid(; density_kg_m3=870, bulk_modulus_Pa=1.5e9, air_fraction=0)
        @test_throws ArgumentError NuriNetwork.with_domain_parameters(model(),
            (IsothermalLiquidFluid(; minimum_pressure_Pa=2e6, atmospheric_pressure_Pa=3e6),))
        for compressible in (true, false)
            component = model(; dynamic_compressibility=compressible, initial_volume_m3=0.002)
            component = NuriNetwork.with_domain_parameters(component, (fluid,))
            @test_throws DomainError NuriNetwork.accumulator_volume_il(component, NaN)
            @test_throws DomainError NuriNetwork.accumulator_volume_il(component, Inf)
            @test NuriNetwork.component_internals(component) == 1
            @test NuriNetwork.component_states(component) == 1
            @test NuriNetwork.port_domains(component) == (IsothermalLiquid,)
            @test NuriNetwork.accumulator_volume_il(component, only(initial_states(component))) ≈ 0.002
            if gas
                @test_throws DomainError NuriNetwork.accumulator_pressure_il(component, 0.008)
            end
            limit = gas ? 0.00796 : 0.008
            view = LocalView([1], 2:2, 1:1, 1:0, 1:0, 1:0)
            for volume in (-1e-5, 0.0, 1e-6, 0.003, limit - 1e-6, limit, limit + 1e-6)
                elastic = gas ? 1e6 * (0.008 / (0.008 - volume))^1.4 : 1e6 + 2.5e8 * volume
                expected = elastic + 1e10 * (volume - clamp(volume, 0.0, limit))
                pressure, slope = NuriNetwork.accumulator_pressure_il(component, volume)
                @test pressure ≈ expected rtol=2e-14
                density = 870 * exp(((compressible ? pressure : 1e6) - 101325) / 1.5e9)
                mass = density * volume
                @test NuriNetwork.accumulator_volume_il(component, mass) ≈ volume rtol=1e-13
                if volume != 0 && volume != limit
                    upper = first(NuriNetwork.accumulator_pressure_il(component, volume + 1e-10))
                    lower = first(NuriNetwork.accumulator_pressure_il(component, volume - 1e-10))
                    @test slope ≈ (upper - lower) / 2e-10 rtol=1e-7
                end
                for flow in (-0.02, 0.0, 0.03)
                    point = NetworkPoint([pressure, flow], [mass], Float64[], 0.0)
                    residual = zeros(2)
                    jacobian = zeros(2, 2)
                    evaluate!(residual, jacobian, component, view, point, nothing)
                    @test residual[1] == flow
                    @test abs(residual[2]) <= 1e-12 * pressure
                    @test jacobian == [0.0 1.0; 1.0 0.0]
                    rates = zeros(1)
                    state_derivatives!(rates, component, view, point, nothing)
                    @test rates == [flow]
                    @test component_outputs!(Float64[], component, view, point, nothing) === nothing
                    point.z[1] = -1.0
                    @test_throws DomainError component_outputs!(Float64[], component, view, point, nothing)
                end
            end
        end
    end
end
