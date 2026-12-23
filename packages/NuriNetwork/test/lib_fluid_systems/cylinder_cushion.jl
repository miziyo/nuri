# 작업 502g: 실린더 쿠션 (IL)의 매개변수, 매끈한 열림 비, 유량 기울기, 플런저 위치, 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "cylinder_cushion_fixtures.jl"))
using .CylinderCushionFixtures

@testset "502g. 실린더 쿠션 (IL, IL-PB)" begin
    @testset "1. 매개변수" begin
        @test_throws ArgumentError CylinderCushionIL(; plunger_leakage_area_m2=1e-3)
        @test_throws ArgumentError CylinderCushionIL(; maximum_pressure_Pa=1e3)
        @test_throws ArgumentError CylinderCushionIL(; check_valve_leakage_area_m2=1e-3)
        @test_throws ArgumentError CylinderCushionIL(; smoothing_factor=2)
        @test_throws ArgumentError CylinderCushionIL(; orientation=:up)
        @test CylinderCushionIL(; orientation=:negative).orientation == -1.0
    end
    @testset "2. 매끈한 열림 비" begin
        smoothing = 0.2
        @test NuriNetwork.cushion_smoothed_opening(-0.1, smoothing) == (0.0, 0.0)
        @test NuriNetwork.cushion_smoothed_opening(1.1, smoothing) == (1.0, 0.0)
        @test first(NuriNetwork.cushion_smoothed_opening(0.5, smoothing)) ≈ 0.5
        # 조각 경계 λ = w, 1 − w에서 값과 기울기가 이어진다.
        for edge in (0.1, 0.9)
            below = NuriNetwork.cushion_smoothed_opening(edge - 1e-12, smoothing)
            above = NuriNetwork.cushion_smoothed_opening(edge + 1e-12, smoothing)
            @test below[1] ≈ above[1] atol=1e-10
            @test below[2] ≈ above[2] atol=1e-8
        end
        @test NuriNetwork.cushion_smoothed_opening(0.3, 0.0) == (0.3, 1.0)
    end
    @testset "3. 유량과 기울기" begin
        fluid = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
        cushion = NuriNetwork.with_domain_parameters(CylinderCushionIL(; plunger_length_m=0.05),
            (fluid, fluid, nothing, nothing))
        # 플런저가 들어간 위치 (0.02), 틈이 열리는 중 (0.051), 열린 위치 (0.06). 체크 밸브 닫힘, 여는 중, 열림, 역류.
        for position in (0.02, 0.051, 0.06)
            for drop in (2e3, 1.05e4, 5e4, 2e5, -3e3)
                pressure_b = 3e5
                flow, slope_a, slope_b = NuriNetwork.cylinder_cushion_flow(cushion, position, pressure_b + drop, pressure_b)
                step = 1e-3
                numeric_a = (NuriNetwork.cylinder_cushion_flow(cushion, position, pressure_b + drop + step, pressure_b)[1] -
                    NuriNetwork.cylinder_cushion_flow(cushion, position, pressure_b + drop - step, pressure_b)[1]) / (2 * step)
                numeric_b = (NuriNetwork.cylinder_cushion_flow(cushion, position, pressure_b + drop, pressure_b + step)[1] -
                    NuriNetwork.cylinder_cushion_flow(cushion, position, pressure_b + drop, pressure_b - step)[1]) / (2 * step)
                @test sign(flow) == sign(drop)
                @test slope_a ≈ numeric_a rtol=1e-5
                @test slope_b ≈ numeric_b rtol=1e-5
            end
        end
        # 플런저 틈이 열리면 같은 Δp에서 유량이 는다. 방향이 음이면 −x로 재므로 닫혀 있다.
        closed = first(NuriNetwork.cylinder_cushion_flow(cushion, 0.02, 3e5 - 5e3, 3e5))
        opened = first(NuriNetwork.cylinder_cushion_flow(cushion, 0.06, 3e5 - 5e3, 3e5))
        @test abs(opened) > 10 * abs(closed)
        negative = NuriNetwork.with_domain_parameters(CylinderCushionIL(; plunger_length_m=0.05, orientation=:negative),
            (fluid, fluid, nothing, nothing))
        @test first(NuriNetwork.cylinder_cushion_flow(negative, 0.06, 3e5 - 5e3, 3e5)) ≈ closed
    end
    @testset "4. 위치 기반 (IL-PB)" begin
        pb = CylinderCushionILPB(; plunger_length_m=0.15)
        @test pb.cushion.plunger_length_m == 0.15
        @test pb.cushion.orientation == 1.0
        @test NuriNetwork.initial_states(pb, (0.0, 0.0, 0.25, 0.375)) == [0.125]
        @test_throws ArgumentError CylinderCushionILPB(; smoothing_factor=-1)
        # K2 (IL-PB 회로)는 K1과 같은 식이고 변위 출력만 L = x + L_rod다.
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(build_cylinder_cushion_system("K2"), method; t_end=CYLINDER_CUSHION_END_S,
            n_steps=CYLINDER_CUSHION_STEPS)
        @test cylinder_cushion_relative_error(result.outputs["net"], cylinder_cushion_reference("K2").outputs) < 1e-8
    end
    @testset "5. 기준해 대조 (K1)" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(build_cylinder_cushion_system("K1"), method; t_end=CYLINDER_CUSHION_END_S,
            n_steps=CYLINDER_CUSHION_STEPS)
        reference = cylinder_cushion_reference("K1")
        @test cylinder_cushion_relative_error(result.outputs["net"], reference.outputs) < 1e-8
        # 피스톤이 플런저 길이 0.05 m를 지나간다.
        @test minimum(reference.outputs[2, :]) < 0.05
        @test maximum(reference.outputs[2, :]) > 0.06
    end
end
