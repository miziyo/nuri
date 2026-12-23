# 작업 310t: Variable Gap Capacitor의 매개변수, 용량·힘 식, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "variable_gap_capacitor_fixtures.jl"))

@testset "310t Electrical Variable Gap Capacitor" begin
    @testset "1. 매개변수와 식" begin
        vacuum = VariableGapCapacitor()
        epsilon0 = NuriNetwork.EE_VACUUM_PERMITTIVITY_F_M
        # C = ε₀ ε A/(d + x).
        @test variable_gap_capacitance_F(vacuum, 0.0) ≈ epsilon0 * 1e-3 / 1e-4
        @test variable_gap_capacitance_F(vacuum, -5e-5) ≈ 2 * epsilon0 * 1e-3 / 1e-4
        # 진공이면 유전체 매개변수를 무시한다.
        @test VariableGapCapacitor(; relative_permittivity=4, youngs_modulus_Pa=1e6).youngs_modulus_Pa == 0
        # 힘 q = Q²/(2 A ε₀ ε) + E A x/d, Q = C V이면 앞 항은 C² V²/(2 A ε₀ ε).
        solid = VariableGapCapacitor(; dielectric=true, relative_permittivity=3, youngs_modulus_Pa=1e3)
        capacitance = variable_gap_capacitance_F(solid, 1e-6)
        charge = capacitance * 50
        @test variable_gap_force_N(solid, charge, 1e-6) ≈ capacitance^2 * 2500 / (2 * 1e-3 * 3 * epsilon0) +
            1e3 * 1e-3 * 1e-6 / 1e-4
        # 처음 전압 → 처음 전하.
        @test initial_states(VariableGapCapacitor(; initial_voltage_V=10)) ≈ [10 * epsilon0 * 10, 0.0]
        @test_throws NuriNetwork.NuriCore.ConvergenceError variable_gap_capacitance_F(vacuum, -1e-4)
        @test_throws ArgumentError VariableGapCapacitor(; plate_area_m2=0)
        @test_throws ArgumentError VariableGapCapacitor(; dielectric=true, youngs_modulus_Pa=-1)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "c", "type" => "variable_gap_capacitor",
            "nodes" => ["p", "n", "r", "c"], "dielectric" => true, "relative_permittivity" => 2)
        capacitor = NuriNetwork.network_component_from_params(params)
        @test capacitor.permittivity_F_m ≈ 2 * NuriNetwork.EE_VACUUM_PERMITTIVITY_F_M
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalVariableGapCapacitorFixtures.GAP_CAPACITOR_CASE_NAMES
            case = ElectricalVariableGapCapacitorFixtures.GAP_CAPACITOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalVariableGapCapacitorFixtures.gap_capacitor_reference_outputs(name, times_s)
            system = ElectricalVariableGapCapacitorFixtures.gap_capacitor_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-20);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalVariableGapCapacitorFixtures.gap_capacitor_relative_error(result.outputs["net"],
                reference)
            @test error <= 8e-9
        end
    end
end
