# 작업 303c: 광전 소자와 Pressure Transducer의 포트, 매개변수 추출 식, 출력 식, 등록을 검증한다.

@testset "303c Electrical 광전 소자·압력 변환기" begin
    thermal_voltage_V = 1.3806503e-23 * 298.15 / 1.602176e-19

    @testset "1. 포트와 입출력" begin
        led = LightEmittingDiode()
        photodiode = Photodiode()
        @test length(port_domains(led)) == 2
        @test component_outputs(led) == 1
        @test component_inputs(led) == 0
        @test component_inputs(photodiode) == 1
        @test component_outputs(photodiode) == 0
        @test port_domains(PressureTransducer()) == (Gas, Electrical, Electrical)
        @test port_domains(PressureTransducer(; fluid=:isothermal_liquid))[1] === IsothermalLiquid
        @test component_states(PressureTransducer(; dynamics=true)) == 1
        @test component_states(PressureTransducer()) == 0
    end

    @testset "2. 매개변수 추출" begin
        # LED 두 점: 단자 전압에서 R_S 강하를 뺀 접합 전압으로 (I_S, N)을 구한다 (Simscape).
        led = LightEmittingDiode()
        emission = led.emission_voltage_V / thermal_voltage_V
        @test emission ≈ (((0.9 - 0.0017 * 0.1) - (1.05 - 0.003 * 0.1)) / thermal_voltage_V) / (log(0.0017) - log(0.003))
        # 예전 방식: 두 점의 전압을 접합 전압으로 본다.
        old_led = LightEmittingDiode(; iv_points_at_terminals=false)
        @test old_led.emission_voltage_V / thermal_voltage_V ≈
            ((0.9 - 1.05) / thermal_voltage_V) / (log(0.0017) - log(0.003))
        # Photodiode 순방향 점: N = V₁/(U_T ln(I₁/I_S + 1)).
        photodiode = Photodiode()
        @test photodiode.emission_voltage_V ≈ (1.3 - 0.1 * 0.1) / log(0.1 / 5e-9 + 1)
        @test Photodiode(; iv_points_at_terminals=false).emission_voltage_V ≈ 1.3 / log(0.1 / 5e-9 + 1)
        @test photodiode.sensitivity_m2_A_W ≈ 5e-6
        @test Photodiode(; diode_parameterization=:is_n, emission_coefficient=2).emission_voltage_V ≈ 2 * thermal_voltage_V
    end

    @testset "3. 전류와 출력 식" begin
        diode = JunctionDiode(; kind=:photodiode, saturation_current_A=1e-9, emission_coefficient=1)
        current_A, conductance_S = junction_current_A(diode, 0.3, 1e-6)
        @test current_A ≈ 1e-9 * (exp(0.3 / thermal_voltage_V) - 1) - 1e-6
        @test conductance_S ≈ 1e-9 * exp(0.3 / thermal_voltage_V) / thermal_voltage_V
        # x > 80: 접선 (x − 79) e⁸⁰.
        high_V = 90 * thermal_voltage_V
        @test junction_current_A(diode, high_V, 0.0)[1] ≈ 1e-9 * ((90 - 79) * exp(80.0) - 1)
        transducer = PressureTransducer(; pressure_range_Pa=1e6, full_scale_V=5)
        @test transducer_voltage_V(transducer, 4e5)[1] ≈ 2.0
        @test transducer_voltage_V(transducer, -1.0)[1] == 0.0
        @test transducer_voltage_V(transducer, 2e6)[1] == 5.0
        @test PressureTransducer(; operation_mode=:sealed_gauge, reference_pressure_Pa=3e5).offset_Pa == 3e5
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError JunctionDiode(; kind=:laser)
        @test_throws ArgumentError LightEmittingDiode(; currents_A=(0.003, 0.0017))
        @test_throws ArgumentError LightEmittingDiode(; parameterization=:table)
        @test_throws ArgumentError Photodiode(; sensitivity_parameterization=:table)
        @test_throws ArgumentError Photodiode(; dark_current_A=0)
        @test_throws ArgumentError PressureTransducer(; fluid=:hydraulic)
        @test_throws ArgumentError PressureTransducer(; operation_mode=:vacuum)
        @test_throws ArgumentError PressureTransducer(; output_resistance_Ohm=-1)
    end

    @testset "5. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "d", "type" => "light_emitting_diode", "nodes" => ["a", "ground"],
            "parameterization" => "is_n", "IS" => 1e-12, "N" => 2)
        led = NuriNetwork.network_component_from_params(params)
        @test led.saturation_current_A == 1e-12
        transducer = Dict{String, Any}("name" => "pt", "type" => "pressure_transducer", "nodes" => ["p", "v", "ground"],
            "fluid" => "isothermal_liquid", "operation_mode" => "gauge")
        @test NuriNetwork.network_component_from_params(transducer).offset_Pa == 101325
    end
end
