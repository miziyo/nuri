# 작업 303b: 전기-열 변환기와 Strain Gauge의 포트, 저항·전압 식, 매개변수 검사, 등록을 검증한다.

@testset "303b Electrical 전기-열 변환기" begin
    @testset "1. 포트와 상태" begin
        # 부품, 포트 수, 상태 수, 입력 수.
        components = ((Thermistor(), 3, 1, 0), (PTCThermistor(), 3, 1, 0), (PTCThermistor(; parameterization=:rtd), 3, 1, 0),
            (Thermocouple(), 3, 1, 0), (PeltierDevice(), 4, 0, 0), (StrainGauge(), 2, 0, 1))
        for (component, ports, states, inputs) in components
            @test length(port_domains(component)) == ports
            @test component_states(component) == states
            @test length(initial_states(component)) == states
            @test component_inputs(component) == inputs
        end
        @test Thermistor().heat_capacity_J_K ≈ 5 * 0.75e-3
        @test PTCThermistor(; parameterization=:rtd).nominal_resistance_Ohm == 100
    end

    @testset "2. 저항과 전압 식" begin
        ntc = Thermistor(; nominal_resistance_Ohm=1000, B_K=3500, reference_temperature_K=298.15)
        @test sensor_resistance_Ohm(ntc, 298.15) ≈ 1000
        @test sensor_resistance_Ohm(ntc, 350.0) ≈ 1000 * exp(3500 * (1 / 350 - 1 / 298.15))
        # Switching PTC: T_c에서 두 가지 식이 같다.
        ptc = PTCThermistor()
        curie_K = ptc.curie_temperature_K
        @test 1000 * exp(-0.01 * (curie_K - 298.15)) ≈ 10000 * exp(curie_K - 398.15)
        @test sensor_resistance_Ohm(ptc, curie_K - 1e-9) ≈ sensor_resistance_Ohm(ptc, curie_K + 1e-9) rtol = 1e-8
        @test sensor_resistance_Ohm(ptc, 398.15) ≈ 10000
        # RTD: 100 °C에서 R₀ (1 + 100 A + 10⁴ B), −50 °C에서 C 항이 더해진다.
        rtd = PTCThermistor(; parameterization=:rtd)
        @test sensor_resistance_Ohm(rtd, 373.15) ≈ 100 * (1 + 0.39083 - 5.775e-3)
        celsius = -50.0
        expected = 100 * (1 + 3.9083e-3 * celsius - 5.775e-7 * celsius^2 - 4.183e-12 * (celsius - 100) * celsius^3)
        @test sensor_resistance_Ohm(rtd, 273.15 + celsius) ≈ expected
        # 열전대: E = c₀ + c₁ t + a₀ exp(a₁ (t − a₂)²) [mV].
        couple = Thermocouple(; coefficients_mV=[0.1, 0.04], exponential_mV=(0.2, -1e-4, 100.0),
            reference_temperature_K=273.15)
        @test thermocouple_voltage_V(couple, 373.15) ≈ (0.1 + 4.0 + 0.2) / 1000
    end

    @testset "3. Peltier 에너지 보존" begin
        # 회로망 없이 식만: v i + Q_A + Q_B = 0.
        alpha = 220e-6
        resistance_Ohm = 0.02
        conductance_W_K = 1.5e-3
        current_A = 3.0
        temperature_a_K = 280.0
        temperature_b_K = 310.0
        voltage_V = alpha * (temperature_b_K - temperature_a_K) + current_A * resistance_Ohm
        heat_a_W = alpha * temperature_a_K * current_A - current_A^2 * resistance_Ohm / 2 +
            conductance_W_K * (temperature_a_K - temperature_b_K)
        heat_b_W = -alpha * temperature_b_K * current_A - current_A^2 * resistance_Ohm / 2 +
            conductance_W_K * (temperature_b_K - temperature_a_K)
        @test abs(voltage_V * current_A + heat_a_W + heat_b_W) < 1e-14
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError ThermalResistiveSensor(; law=:ptc)
        @test_throws ArgumentError PTCThermistor(; alpha0_1_K=0.01)
        @test_throws ArgumentError PTCThermistor(; parameterization=:table)
        @test_throws ArgumentError Thermistor(; time_constant_s=0)
        @test_throws ArgumentError Thermocouple(; coefficients_mV=zeros(16))
        @test_throws ArgumentError Thermocouple(; exponential_mV=(1.0, 2.0))
        @test_throws ArgumentError PeltierDevice(; resistance_Ohm=0)
        @test_throws ArgumentError StrainGauge(; resistance_Ohm=-1)
    end

    @testset "5. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "rt", "type" => "ptc_thermistor", "nodes" => ["a", "ground", "h"],
            "parameterization" => "rtd", "R0" => 200)
        rtd = NuriNetwork.network_component_from_params(params)
        @test rtd.law === :rtd
        @test rtd.nominal_resistance_Ohm == 200
        couple = Dict{String, Any}("name" => "tc", "type" => "thermocouple", "nodes" => ["a", "ground", "h"],
            "coefficients" => Any[0.0, 0.04])
        @test NuriNetwork.network_component_from_params(couple).coefficients_mV == [0.0, 0.04]
        peltier = Dict{String, Any}("name" => "pe", "type" => "peltier_device", "nodes" => ["p", "n", "a", "b"],
            "alpha" => 1e-4)
        @test NuriNetwork.network_component_from_params(peltier).seebeck_V_K == 1e-4
    end
end
