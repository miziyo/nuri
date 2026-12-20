# 505c 물성 근사와 보정 계수, 온도 경계와 절대압 검사를 검증한다.
using NuriNetwork: LocalView, NetworkPoint, domain_parameter_source, component_outputs!,
    HYDRAULIC_FLUID_COEFFICIENTS

@testset "505c 유압 유체 24종" begin
    @test_throws ArgumentError PredefinedHydraulicFluidH(; fluid=:unknown)
    @test_throws ArgumentError PredefinedHydraulicFluidH(; system_temperature_K=274.149)
    @test_throws ArgumentError PredefinedHydraulicFluidH(; system_temperature_K=372.151)
    @test_throws ArgumentError PredefinedHydraulicFluidH(; system_temperature_K=NaN)
    @test_throws ArgumentError PredefinedHydraulicFluidH(; viscosity_factor=0.49)
    @test_throws ArgumentError PredefinedHydraulicFluidH(; viscosity_factor=1.51)
    @test_throws ArgumentError PredefinedHydraulicFluidH(; air_fraction=1)
    @test_throws ArgumentError PredefinedHydraulicFluidH(; air_fraction=-0.01)
    @test length(HYDRAULIC_FLUID_COEFFICIENTS) == 24
    component = PredefinedHydraulicFluidH()
    @test domain_parameter_source(component).air_fraction == 0.005
    @test domain_parameter_source(component).density_kg_m3 ≈ 961.8732
    point = NetworkPoint([-101325.0], Float64[], Float64[], 0.0)
    view = LocalView([1], 1:0, 1:0, 1:0, 1:0, 1:0)
    @test_throws DomainError component_outputs!(Float64[], component, view, point, nothing)
    point = NetworkPoint([-101324.0], Float64[], Float64[], 0.0)
    @test isnothing(component_outputs!(Float64[], component, view, point, nothing))
    # 공개 물성 함수에 직접 대입한 값이다. 계수 피팅에 쓴 절점과 다르다.
    for (name, kelvin, nu, density, bulk) in (
            (:water, 293.15, 1.0056478624965173e-6, 997.7998171, 2178041593.37),
            (:iso_vg_46, 313.15, 4.5733335485799965e-5, 867.346, 1481502787.491779),
            (:diesel_fuel, 347.15, 1.129456907971313e-6, 786.1838, 1485568416.1197417))
        f = PredefinedHydraulicFluidH(; fluid=name, system_temperature_K=kelvin).fluid
        @test f.kinematic_viscosity_m2_s ≈ nu rtol=1e-11
        @test f.density_kg_m3 ≈ density rtol=1e-11
        @test f.bulk_modulus_Pa ≈ bulk rtol=1e-11
    end
    for name in keys(HYDRAULIC_FLUID_COEFFICIENTS), kelvin in (274.15, 311.5, 333.15, 372.15)
        options = (; fluid=name, system_temperature_K=kelvin, air_fraction=0.02)
        low = PredefinedHydraulicFluidH(; options..., viscosity_factor=0.5).fluid
        high = PredefinedHydraulicFluidH(; options..., viscosity_factor=1.5).fluid
        @test low.kinematic_viscosity_m2_s > 0
        @test 3 * low.kinematic_viscosity_m2_s ≈ high.kinematic_viscosity_m2_s
        @test high.density_kg_m3 == low.density_kg_m3 > 0
        @test high.bulk_modulus_Pa == low.bulk_modulus_Pa > 0
        @test high.air_fraction == 0.02
    end
end
