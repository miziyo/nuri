# 작업 304e: NMOS·PMOS Capacitor의 전하식, 온도, 등록을 검증한다.

@testset "304e Electrical MOS Capacitor" begin
    @testset "1. 전하와 용량" begin
        capacitor = NMOSCapacitor()
        Cox = 345.31e-9
        gamma = 1.1798
        flat_band_V = 1.1471 - 0.9338 - gamma * sqrt(0.9338)
        @test capacitor.flat_band_voltage_V ≈ flat_band_V
        @test mos_gate_charge_C(capacitor, flat_band_V - 1)[1] ≈ -Cox
        @test mos_gate_charge_C(capacitor, flat_band_V - 1)[2] == Cox
        # 전하는 V_fb와 V_th에서 이어진다.
        for boundary_V in (flat_band_V, 1.1471)
            @test mos_gate_charge_C(capacitor, boundary_V - 1e-9)[1] ≈ mos_gate_charge_C(capacitor, boundary_V + 1e-9)[1] atol = 1e-15
        end
        # 공핍 구간 용량은 전하의 미분이다.
        charge_C, capacitance_F = mos_gate_charge_C(capacitor, 0.3)
        @test capacitance_F ≈ (mos_gate_charge_C(capacitor, 0.3 + 1e-7)[1] - charge_C) / 1e-7 rtol = 1e-5
        high = NMOSCapacitor(; high_frequency=true)
        @test mos_gate_charge_C(high, 3.0)[2] < Cox
        @test mos_gate_charge_C(high, 3.0)[2] ≈ high.threshold_capacitance_F
    end

    @testset "2. PMOS와 온도" begin
        pmos = PMOSCapacitor()
        @test pmos.polarity == -1
        @test pmos.threshold_voltage_V ≈ NMOSCapacitor().threshold_voltage_V
        warm = NMOSCapacitor(; simulation_temperature_K=298.15)
        @test warm.threshold_voltage_V ≈ 1.1471
        hot = NMOSCapacitor(; simulation_temperature_K=350)
        @test hot.threshold_voltage_V < 1.1471
        @test has_state_dependent_coefficients(pmos)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "c", "type" => "pmos_capacitor", "nodes" => ["g", "b"], "Cox" => 1e-9)
        @test NuriNetwork.network_component_from_params(params).oxide_capacitance_F == 1e-9
    end
end
