# 작업 502h: 실린더 쿠션 (TL)의 매개변수, IL 꼴 열액체 오리피스 식과 기울기, 펼친 부품, 쿠션 효과, 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "cylinder_cushion_tl_fixtures.jl"))
using .CylinderCushionTLFixtures

@testset "502h. 실린더 쿠션 (TL)" begin
    @testset "1. 매개변수와 펼친 부품" begin
        @test_throws ArgumentError CylinderCushionTL(; piston_area_m2=1e-5)
        @test_throws ArgumentError CylinderCushionTL(; smoothing_factor=3)
        cushion = CylinderCushionTL(; piston_area_m2=0.02)
        @test cushion.piston_area_m2 == 0.02
        network = PhysicalNetwork()
        indices = add_component!(network, "cushion", cushion, "a", "b", "ground", "r")
        @test length(indices) == 3
    end
    @testset "2. IL 꼴 오리피스 식" begin
        # 포트 면적이 아주 크면 (r → 0) IL 오리피스 식 `liquid_orifice_mass_flow`와 같다 (같은 ρ, ν).
        il_fluid = NuriNetwork.with_domain_parameters(IsothermalLiquidPropertiesIL(; density_kg_m3=998,
            bulk_modulus_Pa=1e30, kinematic_viscosity_m2_s=1e-6, air_fraction=0), (nothing,)).fluid
        for drop in (-3e4, -10.0, 0.5, 2e3, 1e5)
            for area in (1e-10, 1e-7, 1e-4)
                expected = first(NuriNetwork.liquid_orifice_mass_flow(il_fluid, area, Inf, 0.64, 150, false, 3e5 + drop, 3e5))
                flow = first(NuriNetwork.cushion_tl_orifice_flow(area, 1e30, drop, 998.0, 1e-6))
                @test flow ≈ expected rtol=1e-9
            end
        end
        # 편미분과 중앙 차분.
        arguments = (2e-6, 1e-3, 4e3, 990.0, 1.1e-6)
        flow, slopes... = NuriNetwork.cushion_tl_orifice_flow(arguments...)
        for (k, index) in enumerate((3, 4, 5, 1))
            step = 1e-4 * abs(arguments[index])
            plus = collect(arguments)
            minus = collect(arguments)
            plus[index] += step
            minus[index] -= step
            numeric = (first(NuriNetwork.cushion_tl_orifice_flow(plus...)) - first(NuriNetwork.cushion_tl_orifice_flow(minus...))) /
                (2 * step)
            @test slopes[k] ≈ numeric rtol=1e-6
        end
    end
    @testset "3. 기준해 대조와 쿠션 효과 (K3)" begin
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(build_cylinder_cushion_tl_system("K3"), method; t_end=CYLINDER_CUSHION_TL_END_S,
            n_steps=CYLINDER_CUSHION_TL_STEPS)
        outputs = result.outputs["net"]
        reference = cylinder_cushion_tl_reference("K3")
        @test cylinder_cushion_tl_relative_error(outputs, reference.outputs) < 5e-9
        # 피스톤이 플런저 길이 0.05 m를 지나고, 쿠션을 빼면 변위가 달라진다.
        @test minimum(outputs[2, :]) < 0.05
        @test maximum(outputs[2, :]) > 0.06
        free = simulate(build_cylinder_cushion_tl_system("K3"; cushion=false), method; t_end=CYLINDER_CUSHION_TL_END_S,
            n_steps=CYLINDER_CUSHION_TL_STEPS).outputs["net"]
        @test maximum(abs, free[2, :] .- outputs[2, :]) > 1e-3
    end
end
