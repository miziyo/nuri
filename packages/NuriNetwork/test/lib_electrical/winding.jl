# 작업 310h: Winding의 구성, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "winding_fixtures.jl"))

@testset "310h Electrical Winding" begin
    @testset "1. 구성과 검사" begin
        winding = Winding()
        # L_l = N²/ℛ_l = 100/1e5.
        @test winding.leakage_inductance_H ≈ 1e-3
        names = [part[1] for part in composite_parts(winding)]
        @test names == ["resistance", "leakage", "converter"]
        bare = Winding(; resistance_Ohm=0, leakage_reluctance_1_H=Inf, parallel_conductance_S=0.1)
        @test [part[1] for part in composite_parts(bare)] == ["converter", "parallel"]
        @test composite_parts(bare)[1][3] == (1, 2, 3, 4)
        @test composite_port_domains(winding) == (Electrical, Electrical, Magnetic, Magnetic)
        @test_throws ArgumentError Winding(; turns=0)
        @test_throws ArgumentError Winding(; leakage_reluctance_1_H=-1)
        @test_throws ArgumentError Winding(; resistance_Ohm=-1)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "w", "type" => "winding", "nodes" => ["p", "n", "N", "S"], "N" => 20,
            "Rl" => 4e5)
        component = NuriNetwork.network_component_from_params(params)
        @test component.leakage_inductance_H ≈ 1e-3
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalWindingFixtures.WINDING_CASE_NAMES
            case = ElectricalWindingFixtures.WINDING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalWindingFixtures.winding_reference_outputs(name, times_s)
            system = ElectricalWindingFixtures.winding_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10,
                absolute_tolerance=case.absolute_tolerance); t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalWindingFixtures.winding_relative_error(outputs, reference) <= 1e-8
        end
    end
end
