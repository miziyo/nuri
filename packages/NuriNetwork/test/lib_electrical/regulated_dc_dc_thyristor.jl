# 작업 312q: DC-DC Converter, Thyristor를 PC 측정 식과 Simscape 기록에 비교한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "regulated_dc_dc_fixtures.jl"))
include(joinpath(REPO, "benchmarks", "lib_electrical", "thyristor_fixtures.jl"))

@testset "312q Electrical DC-DC Converter, Thyristor" begin
    dcdc = ElectricalRegulatedDCDCFixtures
    thyristor = ElectricalThyristorFixtures

    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError RegulatedDCDCConverter(; losses=:table)
        @test_throws ArgumentError RegulatedDCDCConverter(; supply_check=:current)
        @test_throws ArgumentError RegulatedDCDCConverter(; losses=:tabulated, table_variables=:current_temperature)
        @test_throws ArgumentError RegulatedDCDCConverter(; table_currents_A=[1, 2])
        @test_throws ArgumentError Thyristor(; model=:spice)
        @test_throws ArgumentError Thyristor(; test_voltage_V=1)
        @test_throws ArgumentError Thyristor(; model=:tabulated, on_voltages_V=[1, 0.5], on_currents_A=[1, 2])
    end

    @testset "2. DC-DC 손실 계수 (PC 측정 기본값)" begin
        # i_정격 (10 − 0.1 i) = 10 W의 작은 근 1.01021 A, k = (10 (1/0.8 − 1) − 1)/i² = 1.46985 Ω.
        converter = RegulatedDCDCConverter()
        rated_A = (10 - sqrt(100 - 4 * 0.1 * 10)) / 0.2
        @test isapprox(rated_A, 1.01021; atol=1e-5)
        loss = NuriNetwork.ee_dcdc_loss(converter, 2.0, 9.8, 24.0, 298.15, 10.0, 0.1)
        @test isapprox(loss, 1 + 1.46985 * 4; rtol=1e-5)
    end

    @testset "3. DC-DC Simscape 기록 ($name)" for name in ("dc_load", "dc_input_low", "dc_bi_step", "dc_external",
            "dc_droop_percent_external", "dc_table2_V24", "dc_table_VT290")
        record = dcdc.record_312q(name)
        times_s = record["t_s"]
        rows = dcdc.dcdc_compare_rows(name, record)
        values = simulate(dcdc.dcdc_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
            t_end=times_s[end], n_steps=length(times_s) - 1).outputs["net"]
        for (column, row) in (("loss_W", 1), ("i1_A", 3), ("v2_V", 4), ("i2_A", 5))
            scale = max(maximum(abs, record[column]), 1e-9)
            @test maximum(abs, values[row, rows] .- record[column][rows]) / scale <= 1e-5
        end
    end

    @testset "4. Thyristor 기본 방식 상수 (PC 측정)" begin
        device = Thyristor()
        @test isapprox(device.npn.core.saturation_current_A, 8.08979e-12; rtol=1e-5)
        @test device.pnp.core.saturation_current_A ≈ device.npn.core.saturation_current_A / 100
        @test isapprox(device.on_resistance_Ohm, 0.41201; atol=1e-5)
        @test isapprox(device.npn.core.forward_transit_s, 0.178132e-6; rtol=1e-4)
        total_F = 0.6 / 150e6 * (1 / 1000 + 1 / 87e3)
        @test device.npn.core.bc_capacitance_F ≈ total_F / 4
        @test device.npn.core.be_capacitance_F ≈ 5 * total_F
        @test device.pnp.core.be_capacitance_F ≈ 1.25 * total_F
        @test Thyristor(; on_resistance_Ohm=0.5).on_resistance_Ohm == 0.5
    end

    @testset "5. Thyristor Simscape 기록 ($name)" for name in ("th_eq_dvdt50", "th_eq_turn_on", "th_tab_turn_off",
            "th_tab_delay05", "th_tab_short_pulse", "th_tab_dvdt100")
        record = thyristor.record_thyristor(name)
        times_s = record["t_s"]
        rows = thyristor.thyristor_compare_rows(name, record)
        values = simulate(thyristor.thyristor_system(name), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12);
            t_end=times_s[end], n_steps=length(times_s) - 1).outputs["net"]
        offset = size(values, 1) == 5 ? 1 : 0
        for (column, row) in thyristor.thyristor_columns(name)
            scale = max(maximum(abs, record[column]), 1e-12)
            error = maximum(abs, values[offset + row, rows] .- record[column][rows]) / scale
            @test error <= 1e-5
        end
    end
end
