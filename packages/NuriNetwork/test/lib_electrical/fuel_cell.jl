# 작업 320d: Fuel Cell Equivalent Circuit의 보조 식, 야코비안, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "fuel_cell_fixtures.jl"))

@testset "320d Fuel Cell Equivalent Circuit" begin
    @testset "1. 보조 식" begin
        # Springer 상관식: RH 1 → 14.003, 구간 경계에서 값이 이어진다.
        @test fuel_cell_lambda_from_humidity(1.0) ≈ 14.003
        @test fuel_cell_lambda_from_humidity(1.0 + 1e-12) ≈ 14.003
        @test fuel_cell_lambda_from_humidity(0.0) ≈ 0.043
        # 기본값: λ 14, T 303.15 K → σ 6.869 S/m, R_mem (N 3) ≈ 0.01249 Ω.
        sigma, _ = fuel_cell_conductivity_S_m(14.0, 303.15)
        @test sigma ≈ 6.869 rtol = 1e-4
        cell = FuelCellEquivalentCircuit(; moisture_mode=:lambda)
        resistance_Ohm, slopes = fuel_cell_membrane_resistance_Ohm(cell, fill(14.0, 3), 303.15)
        @test resistance_Ohm ≈ 0.01249 rtol = 1e-3
        step = 1e-6
        shifted_Ohm, _ = fuel_cell_membrane_resistance_Ohm(cell, [14.0 + step, 14.0, 14.0], 303.15)
        @test slopes[1] ≈ (shifted_Ohm - resistance_Ohm) / step rtol = 1e-5
        # 과전압: I > I₀는 Tafel, I ≤ I₀는 값과 기울기가 이어지는 직선.
        eta, slope = fuel_cell_overpotential_V(cell, 1.0)
        @test eta ≈ 0.0136 * log(1.0 / 0.04777)
        @test slope ≈ 0.0136
        eta_low, slope_low = fuel_cell_overpotential_V(cell, 0.04777)
        @test eta_low ≈ 0.0 atol = 1e-15
        @test slope_low ≈ 0.0136 / 0.04777
        # 경험식: λ 14에서 끌림 1.268.
        heuristic = FuelCellEquivalentCircuit(; drag_mode=:heuristic, diffusion_mode=:heuristic)
        @test fuel_cell_drag_coefficient(heuristic, 14.0) ≈ 1.2684
        @test fuel_cell_diffusion_m2_s(heuristic, fill(14.0, 3), 303.15) ≈ 1e-10 * 1.276176 rtol = 1e-12
        @test initial_states(cell) == [14.0, 14.0, 14.0, 0.0]
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError FuelCellEquivalentCircuit(; slices=0)
        @test_throws ArgumentError FuelCellEquivalentCircuit(; moisture_mode=:dew_point)
        @test_throws ArgumentError FuelCellEquivalentCircuit(; drag_mode=:auto)
        @test_throws ArgumentError FuelCellEquivalentCircuit(; moisture_mode=:lambda, initial_lambda=0.5)
        @test_throws ArgumentError FuelCellEquivalentCircuit(; drag_lambda_points=[1, 14], drag_values=[1, 2, 3])
        @test_throws ArgumentError FuelCellEquivalentCircuit(; area_cm2=0)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "fc", "type" => "fuel_cell_equivalent_circuit", "nodes" => ["p", "n"],
            "membrane_slices" => 4, "moisture_option" => "lambda", "anode_lambda" => 10, "drag_option" => "heuristic")
        component = NuriNetwork.network_component_from_params(params)
        @test component.slices == 4
        @test component.moisture_mode == :lambda
        @test component.anode_moisture == 10
        @test component.drag_mode == :heuristic
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalFuelCellFixtures.FUEL_CELL_CASE_NAMES
            case = ElectricalFuelCellFixtures.FUEL_CELL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalFuelCellFixtures.fuel_cell_reference_outputs(name, times_s)
            system = ElectricalFuelCellFixtures.fuel_cell_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalFuelCellFixtures.fuel_cell_relative_error(outputs, reference) <= 2e-9
        end
    end
end
