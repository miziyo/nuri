# 작업 311t: Tap-Changing Transformer의 탭 값, 탭 논리, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "tap_changing_transformer_fixtures.jl"))

@testset "311t Electrical Tap-Changing Transformer" begin
    @testset "1. 탭에 따른 값" begin
        primary = TapChangingTransformer(; turns_ratio=2, primary_resistance_Ohm=0.5, primary_leakage_inductance_H=1e-3,
            change_per_tap_percent=4, minimum_tap=-5, initial_tap=-5)
        values = NuriNetwork.tap_changing_values(primary, 8)
        # 모드 8 = 탭 +3, f = 1.12.
        @test values[1] ≈ 2 * 1.12
        @test values[2] ≈ 0.5 * 1.12
        @test values[3] ≈ 1e-3 * 1.12^2
        secondary = TapChangingTransformer(; turns_ratio=2, secondary_resistance_Ohm=0.1, tap_location=:secondary,
            change_per_tap_percent=4)
        values = NuriNetwork.tap_changing_values(secondary, 8)
        @test values[1] ≈ 2 / 1.12
        @test values[6] ≈ 0.1 * 1.12
        @test values[2] == 0
    end

    @testset "2. 탭 논리" begin
        transformer = TapChangingTransformer(; minimum_tap=-2, maximum_tap=1, initial_tap=-1)
        mode = NuriNetwork.initial_mode(transformer)
        @test mode == 1
        @test NuriNetwork.next_mode(transformer, mode, 1) == 2
        @test NuriNetwork.next_mode(transformer, 3, 1) == 3
        @test NuriNetwork.next_mode(transformer, 0, 2) == 0
        @test NuriNetwork.guard_directions(transformer) == (1, 1)
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError TapChangingTransformer(; tap_location=:middle)
        @test_throws ArgumentError TapChangingTransformer(; minimum_tap=1)
        @test_throws ArgumentError TapChangingTransformer(; initial_tap=0.5)
        @test_throws ArgumentError TapChangingTransformer(; initial_tap=6)
        @test_throws ArgumentError TapChangingTransformer(; change_per_tap_percent=25)
        @test_throws ArgumentError TapChangingTransformer(; primary_leakage_inductance_H=0)
    end

    @testset "4. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "tap_changing_transformer", "nodes" => ["a", "b", "c", "d"], "tap_location" => "secondary",
            "maximum_tap" => 3))
        @test transformer.tap_location === :secondary
        @test transformer.maximum_tap == 3
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalTapChangingTransformerFixtures.TAP_CHANGING_CASE_NAMES
            case = ElectricalTapChangingTransformerFixtures.TAP_CHANGING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalTapChangingTransformerFixtures.tap_changing_reference_outputs(name, times_s)
            system = ElectricalTapChangingTransformerFixtures.tap_changing_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalTapChangingTransformerFixtures.tap_changing_relative_error(result.outputs["net"],
                reference) <= 1e-8
        end
    end
end
