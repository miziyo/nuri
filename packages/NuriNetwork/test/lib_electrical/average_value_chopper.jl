# 작업 311m: Average-Value Chopper의 비, 효율, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "average_value_chopper_fixtures.jl"))

@testset "311m Electrical Average-Value Chopper" begin
    @testset "1. 전압비" begin
        class_a = AverageValueChopper()
        @test NuriNetwork.chopper_ratio(class_a, 0.3, 0) == 0.3
        @test NuriNetwork.chopper_ratio(class_a, 0.3, 1) == 1.0
        class_b = AverageValueChopper(; chopper_class=:class_b)
        @test NuriNetwork.chopper_ratio(class_b, 0.3, 0) == 0.0
        @test NuriNetwork.chopper_ratio(class_b, 0.3, 1) ≈ 0.7
        @test NuriNetwork.chopper_ratio(AverageValueChopper(; chopper_class=:class_e), 0.3, 0) ≈ -0.4
        @test NuriNetwork.component_guards(AverageValueChopper(; chopper_class=:class_c)) == 0
        @test NuriNetwork.component_guards(AverageValueChopper(; chopper_class=:class_d)) == 1
    end

    @testset "2. 효율 표 (부호 있는 i₂)" begin
        chopper = AverageValueChopper(; efficiency=:tabulated)
        @test NuriNetwork.ee_chopper_efficiency(chopper, -3)[1] ≈ 0.90
        @test NuriNetwork.ee_chopper_efficiency(chopper, 1)[1] ≈ 0.925
        @test NuriNetwork.ee_chopper_efficiency(chopper, 9)[1] ≈ 0.98
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError AverageValueChopper(; chopper_class=:class_f)
        @test_throws ArgumentError AverageValueChopper(; efficiency_percent=120)
        @test_throws ArgumentError AverageValueChopper(; efficiency=:tabulated, output_currents_A=[0, 2],
            efficiencies_percent=[90, 95, 98])
    end

    @testset "4. 케이스 파일 등록" begin
        chopper = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "c",
            "type" => "average_value_chopper", "nodes" => ["a", "b", "c", "d"], "chopper_class" => "class_d"))
        @test chopper.chopper_class === :class_d
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalAverageValueChopperFixtures.AVERAGE_CHOPPER_CASE_NAMES
            case = ElectricalAverageValueChopperFixtures.AVERAGE_CHOPPER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalAverageValueChopperFixtures.average_chopper_reference_outputs(name, times_s)
            system = ElectricalAverageValueChopperFixtures.average_chopper_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalAverageValueChopperFixtures.average_chopper_relative_error(result.outputs["net"],
                reference)
            @test error <= 1e-12
        end
    end
end
