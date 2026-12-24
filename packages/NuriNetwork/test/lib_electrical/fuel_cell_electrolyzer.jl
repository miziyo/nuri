# 작업 312p: Fuel Cell, Electrolyzer (ee_lib/Sources)를 문서 식과 PC Simscape 기록에 비교한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "fuel_cell_electrolyzer_fixtures.jl"))

@testset "312p Electrical Fuel Cell, Electrolyzer" begin
    fixtures = ElectricalFuelCellElectrolyzerFixtures
    solver = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
    relative(values, record, rows) = maximum(abs, values[rows] .- record[rows]) / maximum(abs, record)

    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError FuelCell(; fidelity=:tabulated)
        @test_throws ArgumentError FuelCell(; hydrogen_fraction=1.2)
        @test_throws ArgumentError FuelCell(; cells=0)
        @test_throws ArgumentError Electrolyzer(; ph_model=:table)
        @test_throws ArgumentError Electrolyzer(; ph_vector=[5, 6], resistivity_MOhm_cm=[1, 2, 3])
        @test_throws ArgumentError Electrolyzer(; efficiency_temperature_K=[300, 290], efficiency=[1, 1])
    end

    @testset "2. Simplified 문서 식 (전류 경사)" begin
        # E = Eoc − N A ln(i/i0) − r i, 단자 전압 = stacks · E, 소산 전력 = i (N A ln(i/i0) + r i) (Simscape처럼 스택 하나 값).
        times_s = collect(range(0.0, 10.0; length=101))
        result = simulate(fixtures.fuel_cell_system("fc_simple_ramp"), solver; t_end=10.0, n_steps=100)
        current_A = 1e-3 .+ 15 .* times_s
        loss_V = 65 * 0.024 .* log.(current_A ./ 0.3) .+ 0.078 .* current_A
        @test maximum(abs, result.outputs["net"][2, :] .- 10 .* (65 .- loss_V)) <= 1e-9 * 650
        @test maximum(abs, result.outputs["net"][1, :] .- current_A .* loss_V) <= 1e-9 * maximum(current_A .* loss_V)
    end

    @testset "3. 이상 다이오드와 i < i0 로그 (전압 1000 V − 500 t, Simscape 기록)" begin
        # 단자 전압이 stacks · E(0+)보다 높은 동안 전류 0. i < i0에서는 ln(i/i0) < 0이라 소산 전력이 음이다 (Simscape와 같음).
        record = fixtures.record_312p("fc_simple_small")
        values = simulate(fixtures.fuel_cell_system("fc_simple_small"), solver; t_end=1.0, n_steps=1000).outputs["net"]
        rows = collect(eachindex(record["t_s"]))
        @test relative(values[2, :], record["v_V"], rows) <= 1e-9
        @test relative(values[1, :], record["dissipated_W"], rows) <= 1e-9
        @test minimum(record["dissipated_W"]) < 0
    end

    @testset "4. Simscape 기록 ($name)" for name in ("fc_simple_delay_step", "fc_det_nominal", "fc_det_steam",
            "fc_det_heat")
        record = fixtures.record_312p(name)
        times_s = record["t_s"]
        rows = fixtures.compare_rows(name, times_s)
        values = simulate(fixtures.fuel_cell_system(name), solver; t_end=times_s[end],
            n_steps=length(times_s) - 1).outputs["net"]
        voltage_row = size(values, 1) > 2 ? 4 : 2
        @test relative(values[voltage_row, :], record["v_V"], rows) <= 1e-5
        @test relative(values[1, :], record["dissipated_W"], rows) <= 1e-5
        if size(values, 1) > 2
            @test relative(values[2, :], record["exhaust_m3_per_s"], rows) <= 1e-5
            @test relative(values[3, :], record["water_kg_per_s"], rows) <= 1e-5
        end
    end

    @testset "5. 전해조 문서 식 (상수 pH, 전압 경사)" begin
        # i = F/(q N_A) · η(T) · max(v² (A/(ρ x) + 1/R) − ΔG(T), 0), ρ = 2.5 MΩ·cm (pH 6).
        times_s = collect(range(0.0, 1.0; length=101))
        values = simulate(fixtures.electrolyzer_system("el_ramp_T298"), solver; t_end=1.0, n_steps=100).outputs["net"]
        voltage_V = 2e4 .* times_s
        conductance = 0.04 / (2.5e4 * 0.01) + 1 / 10
        expected = 96485.3 / (1.602e-19 * 6.022e23) .* max.(voltage_V .^ 2 .* conductance .- (285830 - 48700), 0.0)
        @test maximum(abs, values[5, :] .- expected) <= 1e-9 * maximum(expected)
        @test maximum(abs, values[3, :] .- 50 .* expected .* 2.0159e-3 ./ (2 * 96485.3)) <= 1e-9 * maximum(values[3, :])
    end

    @testset "6. Simscape 기록 ($name)" for name in ("el_step", "el_ph_temperature", "el_dyn_ph", "el_dyn_purge")
        record = fixtures.record_312p(name)
        times_s = record["t_s"]
        values = simulate(fixtures.electrolyzer_system(name), solver; t_end=times_s[end],
            n_steps=length(times_s) - 1).outputs["net"]
        rows = fixtures.current_rows(name, record)
        @test relative(values[5, :], record["i_A"], rows) <= 1e-5
        @test relative(values[2, :], record["pH"], fixtures.ph_rows(name, record)) <= 1e-5
        if name == "el_dyn_purge"
            @test relative(values[1, :], record["purge_volume_m3"], fixtures.compare_rows(name, times_s)) <= 1e-5
        end
    end

    @testset "7. 동적 pH 붕괴: ρ ≤ 0.1 Ω·m에서 전류 0" begin
        record = fixtures.record_312p("el_dyn_ph")
        values = simulate(fixtures.electrolyzer_system("el_dyn_ph"), solver; t_end=60.0, n_steps=3000).outputs["net"]
        @test maximum(abs, values[5, end - 10:end]) == 0
        # 붕괴 pH: 표 첫 구간 외삽 ρ(pH) = 2000 + 11000 (pH − 5) Ω·m = 0.1.
        @test abs(values[2, end] - (5 - (2000 - 0.1) / 11000)) <= 1e-6
    end
end
