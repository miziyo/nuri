# 작업 309b: Coupled Lines (Pair), Coupled Lines (Three-Phase)의 행렬, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "coupled_lines_fixtures.jl"))

@testset "309b Electrical Coupled Lines (Pair)·(Three-Phase)" begin
    @testset "1. 행렬과 검사" begin
        pair = CoupledLinesPair()
        # 균형: L = [1e-3 3e-4; 3e-4 1e-3]의 역행렬.
        determinant = 1e-6 - 9e-8
        @test pair.inverse_inductance_1_H ≈ [1e-3, -3e-4, -3e-4, 1e-3] ./ determinant
        @test pair.conductance_S == [1e-9, 1e-9]
        @test component_states(pair) == 2
        three = CoupledLinesThreePhase(; parameterization=:general, mutual_resistances_Ohm=(0.1, 0.2, 0.3))
        # 상호 저항 순서 (ab, ac, bc), 열 우선 저장.
        @test three.resistance_Ohm[4] == 0.1
        @test three.resistance_Ohm[7] == 0.2
        @test three.resistance_Ohm[8] == 0.3
        @test NuriNetwork.ee_coupled_line_ports(three, 2) == (2, 5)
        @test NuriNetwork.ee_coupled_line_ports(pair, 2) == (3, 4)
        @test_throws ArgumentError CoupledLinesPair(; mutual_inductance_H=1.2e-3)
        @test_throws ArgumentError CoupledLinesThreePhase(; parameterization=:general, line_inductances_H=(1e-3, 1e-3))
    end

    @testset "2. 케이스 파일 등록" begin
        pair = Dict{String, Any}("name" => "c", "type" => "coupled_lines_pair", "nodes" => ["a", "b", "c", "d"],
            "Lm" => 1e-4)
        @test NuriNetwork.network_component_from_params(pair).lines == 2
        three = Dict{String, Any}("name" => "t", "type" => "coupled_lines_three_phase",
            "nodes" => ["a1", "b1", "c1", "a2", "b2", "c2"], "parameterization" => "general",
            "G_lines" => [1e-6, 2e-6, 3e-6])
        @test NuriNetwork.network_component_from_params(three).conductance_S == [1e-6, 2e-6, 3e-6]
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalCoupledLinesFixtures.COUPLED_LINE_CASE_NAMES
            case = ElectricalCoupledLinesFixtures.COUPLED_LINE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalCoupledLinesFixtures.coupled_line_reference_outputs(name, times_s)
            system = ElectricalCoupledLinesFixtures.coupled_line_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalCoupledLinesFixtures.coupled_line_relative_error(outputs, reference) <= 1e-8
        end
    end
end
