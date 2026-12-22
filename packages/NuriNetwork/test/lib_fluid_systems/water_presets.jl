# 509a 공개 기준점, 표의 경계와 압축 기울기, 포화선, 물성 출처 전달을 점검한다.
module WaterPresetChecks
using NuriNetwork, Test
using NuriNetwork: domain_parameter_source, port_domains, component_outputs!, LocalView, NetworkPoint,
    preset_water_point, preset_water_minimum, if97_saturation_temperature, if97_region1, if97_region2,
    liquid_density, liquid_bulk_modulus, liquid_density_derivative, entrained_air_ratio,
    tl_density, tl_internal_energy, tl_dynamic_viscosity, tl_kinematic_viscosity, tl_specific_heat, tl_prandtl,
    tl_conductivity, tl_expansion, tl_bulk_modulus, two_phase_temperature, two_phase_specific_volume,
    two_phase_normalized_energy, two_phase_initial_energy, two_phase_energy_from_unorm

function valid_port(block, values...)
    view = LocalView(collect(1:length(values)), 1:0, 1:0, 1:0, 1:0, 1:0)
    point = NetworkPoint(Float64[values...], Float64[], Float64[], 0.0)
    return component_outputs!(Float64[], block, view, point, nothing)
end

@testset "509a 공개 물 물성" begin
    # IAPWS-IF97 R7-97(2012) 표 5, 35의 SI 환산값이다.
    point = preset_water_point(300, 3e6)
    @test inv(point.rho) ≈ 0.100215168e-2 rtol=1e-8
    @test point.u ≈ 0.112324818e6 rtol=1e-8
    @test point.cp ≈ 0.417301218e4 rtol=1e-8
    @test preset_water_minimum(300) ≈ 0.353658941e4 rtol=1e-8

    @testset "등온 물과 기포" begin
        for temp in (273.16, 293.15, 368.15, 415.0, 473.15), air in (0.0,0.01), dissolve in (true,false)
            pressure = max(101325.0, preset_water_minimum(temp) * 1.02)
            block = IsothermalLiquidPredefinedPropertiesIL(; temperature_K=temp, atmospheric_pressure_Pa=pressure,
                air_fraction=air, polytropic_index=1.3, air_dissolution=dissolve)
            fluid = domain_parameter_source(block)
            @test length(port_domains(block)) == 1
            @test valid_port(block, pressure) === nothing
            @test fluid.minimum_pressure_Pa == preset_water_minimum(temp)
            @test liquid_density(fluid,pressure) ≈ (1-air)*fluid.density_kg_m3 + air*fluid.air_density_kg_m3
            @test liquid_density(fluid,0) == liquid_density(fluid,fluid.minimum_pressure_Pa)
            @test_throws ArgumentError valid_port(block,fluid.minimum_pressure_Pa/2)
            @test_throws ArgumentError valid_port(block,30e6)
            for p in (pressure*1.1, 2.5e6, 4e6, 1.5e7)
                h = 20.0
                derivative = (liquid_density(fluid,p+h)-liquid_density(fluid,p-h))/(2*h)
                @test liquid_density_derivative(fluid,p) ≈ derivative rtol=2e-7
                @test liquid_bulk_modulus(fluid,p)*derivative ≈ liquid_density(fluid,p) rtol=2e-7
                @test liquid_density(fluid,p) > liquid_density(fluid,pressure)
                ratio = first(entrained_air_ratio(fluid,p))
                if !dissolve
                    @test ratio == 1
                elseif p >= 3e6
                    @test ratio == 0
                else
                    offset = (p-pressure)/(3e6-pressure)
                    @test ratio ≈ (1-offset)^2 * (1+2*offset)
                end
            end
        end
        pure = IsothermalLiquidPredefinedPropertiesIL(; air_fraction=0)
        scaled = IsothermalLiquidPredefinedPropertiesIL(; viscosity_factor=2)
        @test scaled.fluid.kinematic_viscosity_m2_s == 2*pure.fluid.kinematic_viscosity_m2_s
    end

    @testset "열액체 격자점과 보간" begin
        pure = ThermalLiquidPropertiesTL(; air_fraction=0.0)
        fluid = domain_parameter_source(pure)
        bubble = ThermalLiquidPropertiesTL(; air_fraction=0.02, air_dissolution=true).fluid
        @test length(port_domains(pure)) == 2
        @test valid_port(pure, 1e6, 410) === nothing
        @test_throws ArgumentError valid_port(pure, 1e5, 410)
        @test_throws ArgumentError valid_port(pure, 1e7, 480)
        @test_throws ArgumentError valid_port(pure, 1e6, NaN)
        for T in fluid.temperatures_K[1:3:end], p in fluid.pressures_Pa[1:5:end]
            if p >= preset_water_minimum(T)
                state = if97_region1(T,p)
                rho = tl_density(fluid,T,p).value
                mu = tl_dynamic_viscosity(fluid,T,p).value
                cp = tl_specific_heat(fluid,T,p).value
                k = tl_conductivity(fluid,T,p).value
                @test rho ≈ state.density_kg_m3 rtol=1e-13
                @test cp ≈ state.specific_heat_J_kgK rtol=1e-13
                @test tl_expansion(fluid,T,p).value ≈ state.expansion_1_K rtol=1e-12
                @test tl_bulk_modulus(fluid,T,p).value * state.compressibility_1_Pa ≈ 1 rtol=1e-12
                @test tl_internal_energy(fluid,T,p).value ≈ state.internal_energy_J_kg rtol=1e-12
                @test tl_kinematic_viscosity(fluid,T,p).value * rho ≈ mu rtol=1e-12
                @test tl_prandtl(fluid,T,p).value * k ≈ mu*cp rtol=1e-12
                @test tl_dynamic_viscosity(bubble,T,p).value ≈ mu rtol=1e-12
                if p > 3e6
                    @test tl_bulk_modulus(bubble,T,p).value ≈ tl_bulk_modulus(fluid,T,p).value
                end
            end
        end
        for temp in (295.0,317.0,363.0), p in (120000.0, 600000.0, 5e6)
            rho = tl_density(bubble,temp,p)
            @test rho.value > 0
            dt = tl_density(bubble,temp+0.01,p).value - tl_density(bubble,temp-0.01,p).value
            dp = tl_density(bubble,temp,p+100).value - tl_density(bubble,temp,p-100).value
            @test dt/0.02 ≈ rho.slope_T rtol=1e-8
            @test dp/200 ≈ rho.slope_p rtol=1e-7
        end
    end

    @testset "R-718 포화선과 건도" begin
        block = TwoPhaseFluidPredefinedProperties2P(; atmospheric_pressure_Pa=120000, reversal_pressure_Pa=0.5)
        fluid = domain_parameter_source(block)
        @test length(port_domains(block)) == 2
        @test fluid.reversal_pressure_Pa == 0.5
        @test valid_port(block, 3e6, 1e6) === nothing
        @test_throws ArgumentError valid_port(block, 16e6, 1e6)
        @test_throws ArgumentError valid_port(block, 3e6, -1)
        @test_throws ArgumentError valid_port(block, 3e6, 4e6)
        for p in fluid.pressures_Pa[1:10:end]
            temp = if97_saturation_temperature(p)
            liquid = if97_region1(temp,p)
            vapor = if97_region2(temp,p)
            for x in (0.0,0.05,0.25,0.5,0.85,1.0)
                energy = two_phase_initial_energy(fluid,p,:quality,x)
                value = first(two_phase_normalized_energy(fluid,energy,p))
                @test value ≈ x atol=1e-13
                @test energy ≈ (1-x)*liquid.internal_energy_J_kg + x*vapor.internal_energy_J_kg rtol=1e-12
                @test two_phase_temperature(fluid,value,p) ≈ temp atol=1e-8
                volume = (1-x)/liquid.density_kg_m3 + x/vapor.density_kg_m3
                @test two_phase_specific_volume(fluid,value,p) ≈ volume rtol=1e-10
            end
            for value in (-0.9,-0.4,1.1,1.75)
                energy = two_phase_energy_from_unorm(fluid,value,p)
                @test first(two_phase_normalized_energy(fluid,energy,p)) ≈ value atol=1e-12
                temperature = two_phase_temperature(fluid,value,p)
                @test two_phase_initial_energy(fluid,p,:temperature,temperature) ≈ energy rtol=1e-11
            end
        end
    end
    for make in (IsothermalLiquidPredefinedPropertiesIL, ThermalLiquidPropertiesTL, TwoPhaseFluidPredefinedProperties2P)
        @test_throws ArgumentError make(; fluid=:unsupported)
        @test_throws ArgumentError make(; atmospheric_pressure_Pa=NaN)
        @test_throws ArgumentError make(; atmospheric_pressure_Pa=100)
    end
    @test_throws ArgumentError IsothermalLiquidPredefinedPropertiesIL(; temperature_K=400)
    @test_throws ArgumentError IsothermalLiquidPredefinedPropertiesIL(; temperature_K=273.15)
    @test_throws ArgumentError IsothermalLiquidPredefinedPropertiesIL(; viscosity_factor=0)
    @test_throws ArgumentError ThermalLiquidPropertiesTL(; air_fraction=1)
    @test_throws ArgumentError ThermalLiquidPropertiesTL(; atmospheric_temperature_K=400)
    @test_throws ArgumentError TwoPhaseFluidPredefinedProperties2P(; reversal_pressure_Pa=NaN)
    @test_throws ArgumentError TwoPhaseFluidPredefinedProperties2P(; reversal_pressure_Pa=0)
end

end
