# 작업 311e: One-/Two-/Four-Quadrant Chopper의 배치, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "choppers_fixtures.jl"))

chopper_part(chopper, name) = only(filter(part -> part[1] == name, NuriNetwork.composite_parts(chopper)))

@testset "311e Electrical One-, Two-, Four-Quadrant Chopper" begin
    @testset "1. 회로 배치" begin
        class_a = OneQuadrantChopper()
        @test chopper_part(class_a, "switch")[3] == (1, 3)
        @test chopper_part(class_a, "diode")[3] == (4, 3)
        @test length(NuriNetwork.composite_port_domains(class_a)) == 4
        class_b = OneQuadrantChopper(; chopper_type=:class_b)
        @test chopper_part(class_b, "diode")[3] == (3, 1)
        half = TwoQuadrantChopper(; snubber=:rc)
        @test chopper_part(half, "switch_2_diode")[3] == (2, 3)
        @test chopper_part(half, "switch_1_snubber")[2] isa Capacitor
        asymmetric = TwoQuadrantChopper(; modeling=:first_fourth)
        @test chopper_part(asymmetric, "diode_2")[3] == (4, 1)
        @test all(part -> part[1] != "common", NuriNetwork.composite_parts(asymmetric))
        full = FourQuadrantChopper(; protection_diode=false)
        @test length(NuriNetwork.composite_parts(full)) == 4
        @test chopper_part(full, "switch_4")[3] == (4, 2)
        thyristor = OneQuadrantChopper(; switching_device=:thyristor, holding_current_A=0.5)
        @test chopper_part(thyristor, "switch")[2].holding_current_A == 0.5
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError OneQuadrantChopper(; chopper_type=:class_c)
        @test_throws ArgumentError TwoQuadrantChopper(; modeling=:all)
        @test_throws ArgumentError FourQuadrantChopper(; switching_device=:triac)
        @test_throws ArgumentError FourQuadrantChopper(; on_resistance_Ohm=0)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "c", "type" => "two_quadrant_chopper", "nodes" => ["a", "b", "c", "d"],
            "modeling" => "first_fourth", "switching_device" => "igbt")
        chopper = NuriNetwork.network_component_from_params(params)
        @test chopper.modeling === :first_fourth
        full = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "f",
            "type" => "four_quadrant_chopper", "nodes" => ["a", "b", "c", "d"], "protection_diode" => false))
        @test full.topology === :four_quadrant_chopper
    end

    @testset "4. 기준해 비교 (BDF)" begin
        for name in ElectricalChopperFixtures.CHOPPER_CASE_NAMES
            case = ElectricalChopperFixtures.CHOPPER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalChopperFixtures.chopper_reference_outputs(name, times_s)
            system = ElectricalChopperFixtures.chopper_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalChopperFixtures.chopper_relative_error(result.outputs["net"], reference) <= 4e-9
        end
    end
end
