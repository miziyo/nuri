# 작업 311k: Push-Pull Output의 배치, 원천 전압, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "push_pull_output_fixtures.jl"))

push_pull_part(output, name) = only(filter(part -> part[1] == name, NuriNetwork.composite_parts(output)))

@testset "311k Electrical Push-Pull Output" begin
    @testset "1. 회로 배치" begin
        output = PushPullOutput()
        @test length(NuriNetwork.composite_port_domains(output)) == 1
        @test push_pull_part(output, "output_resistor")[3] == ("s", 1)
        @test push_pull_part(output, "output_capacitor")[2].capacitance_F ≈ 1e-9
        @test push_pull_part(output, "upper_diode")[3] == (1, "p")
        @test push_pull_part(output, "lower_diode")[3] == ("n", 1)
        # 전파 지연 0이면 출력 용량이 없다.
        parts = NuriNetwork.composite_parts(PushPullOutput(; propagation_delay_s=0))
        @test all(part -> part[1] != "output_capacitor", parts)
    end

    @testset "2. 원천 전압" begin
        drive = PushPullDrive(; input_scaling_V=2, input_offset=0.5, negative_rail_V=-1, positive_rail_V=4)
        # V_g = 2 (X + 0.5), 원천 = 4 + (−1) − clamp(V_g, −1, 4).
        @test NuriNetwork.push_pull_source_voltage(drive, 0.5) ≈ 1.0
        @test NuriNetwork.push_pull_source_voltage(drive, 10) ≈ -1.0
        @test NuriNetwork.push_pull_source_voltage(drive, -10) ≈ 4.0
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError PushPullOutput(; negative_rail_V=5)
        @test_throws ArgumentError PushPullOutput(; output_resistance_Ohm=0)
        @test_throws ArgumentError PushPullOutput(; propagation_delay_s=-1)
        @test_throws ArgumentError PushPullOutput(; diode_on_resistance_Ohm=0)
    end

    @testset "4. 케이스 파일 등록" begin
        output = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "o",
            "type" => "push_pull_output", "nodes" => ["j"], "positive_rail_V" => 3.3))
        @test output.drive.positive_rail_V == 3.3
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalPushPullOutputFixtures.PUSH_PULL_CASE_NAMES
            case = ElectricalPushPullOutputFixtures.PUSH_PULL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalPushPullOutputFixtures.push_pull_reference_outputs(name, times_s)
            system = ElectricalPushPullOutputFixtures.push_pull_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalPushPullOutputFixtures.push_pull_relative_error(result.outputs["net"], reference)
            @test error <= 1.6e-9
        end
    end
end
