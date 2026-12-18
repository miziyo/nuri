# 작업 307a: Crystal, Supercapacitor, Diffusion Resistor의 식, 구조, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "special_passives_fixtures.jl"))

@testset "307a Electrical Crystal·Supercapacitor·Diffusion Resistor" begin
    @testset "1. Crystal 매개변수" begin
        # 기본값 (직렬 공진 32.764 kHz, C₁ 0.0035 pF): L₁ = 1/((2π f_s)² C₁) ≈ 6742 H.
        crystal = Crystal()
        @test crystal.inductance_H ≈ 1 / ((2pi * 32.764e3)^2 * 0.0035e-12)
        @test isapprox(crystal.inductance_H, 6742; rtol=1e-3)
        @test crystal.resistance_Ohm == 15e3
        parallel = Crystal(; parameterization=:parallel)
        outer = 1.6e-12 + 12.5e-12
        @test parallel.inductance_H ≈ (0.0035e-12 + outer) / ((2pi * 32.768e3)^2 * 0.0035e-12 * outer)
        quality = Crystal(; resistance_parameterization=:quality_factor)
        @test quality.resistance_Ohm ≈ 2pi * 32.764e3 * crystal.inductance_H / 90000
        circuit = Crystal(; parameterization=:equivalent_circuit, motional_inductance_H=2.0)
        @test circuit.inductance_H == 2.0
        parts = NuriNetwork.composite_parts(crystal)
        @test [part[1] for part in parts] == ["shunt", "resistance", "inductance", "motional"]
        @test_throws ArgumentError Crystal(; parameterization=:unknown)
    end

    @testset "2. Supercapacitor와 Diffusion Resistor" begin
        cap = Supercapacitor(; series_cells=2, initial_voltage_V=3)
        @test component_states(cap) == 3
        @test initial_states(cap) == [1.5, 1.5, 1.5]
        @test cap.discharge_conductance_S == 0
        @test Supercapacitor(; self_discharge_resistance_Ohm=100).discharge_conductance_S == 0.01
        @test_throws ArgumentError Supercapacitor(; resistances_Ohm=[1, 2])
        resistor = DiffusionResistor(; resistance_Ohm=10)
        # 단순 매개변수화: p = v_co/(2 v_crit) = 0.25, θ = 1/(2 v_co) = 0.25.
        # 낮은 전압 R ≈ R₀ (1 + p₂ θ₂² v²/2 + p₃ |θ₃ v|³/3).
        @test diffusion_resistance_Ohm(resistor, 0.0) == 10
        @test isapprox(diffusion_resistance_Ohm(resistor, 0.01),
            10 * (1 + 0.25 * 0.25^2 * 0.01^2 / 2 + 0.25 * (0.25 * 0.01)^3 / 3); rtol=1e-11)
        # 높은 전압 기울기 dR/dv ≈ R₀ (p₂ θ₂ + p₃ θ₃) = R₀/(2 v_crit). 문서 글은 R₀/v_crit라고 하지만 문서의 p, θ 식과
        # 맞지 않는다 (보고서 307a). 식을 따른다.
        slope = (diffusion_resistance_Ohm(resistor, 1001.0) - diffusion_resistance_Ohm(resistor, 1000.0))
        @test isapprox(slope, 10 / (2 * 4); rtol=1e-3)
        @test DiffusionResistor(; tolerance_application=:min).resistance_Ohm ≈ 0.95
        @test_throws ArgumentError DiffusionResistor(; corner_voltage_V=5)
    end

    @testset "3. 케이스 파일 등록" begin
        crystal = Dict{String, Any}("name" => "x", "type" => "crystal", "nodes" => ["a", "b"],
            "parameterization" => "equivalent_circuit", "L1" => 1.5)
        @test NuriNetwork.network_component_from_params(crystal).inductance_H == 1.5
        cap = Dict{String, Any}("name" => "c", "type" => "supercapacitor", "nodes" => ["a", "b"],
            "C" => [1, 2, 3], "Nseries" => 4)
        @test NuriNetwork.network_component_from_params(cap).capacitances_F == (1.0, 2.0, 3.0)
        resistor = Dict{String, Any}("name" => "r", "type" => "diffusion_resistor", "nodes" => ["a", "b"],
            "R" => 5, "tolerance_application" => "max")
        @test NuriNetwork.network_component_from_params(resistor).resistance_Ohm ≈ 5.25
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalSpecialPassivesFixtures.SPECIAL_PASSIVE_CASE_NAMES
            case = ElectricalSpecialPassivesFixtures.SPECIAL_PASSIVE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSpecialPassivesFixtures.special_passive_reference_outputs(name, times_s)
            system = ElectricalSpecialPassivesFixtures.special_passive_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalSpecialPassivesFixtures.special_passive_relative_error(outputs, reference) <= 1e-8
        end
    end
end
