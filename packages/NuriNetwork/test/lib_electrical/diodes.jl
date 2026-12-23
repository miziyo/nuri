# 작업 304c: Electrical Diode와 SPICE Diode의 식, 매개변수 검사, 등록을 검증한다.

@testset "304c Electrical 다이오드" begin
    @testset "1. 구간 선형과 Zener" begin
        diode = EEDiode(; forward_voltage_V=0.6, on_resistance_Ohm=0.5, off_conductance_S=1e-3, zener=true,
            breakdown_voltage_V=5, zener_resistance_Ohm=2)
        @test component_guards(diode) == 2
        @test ee_diode_current_A(diode, 0.3, 0)[1] ≈ 3e-4
        @test ee_diode_current_A(diode, 1.6, 1)[1] ≈ 0.6e-3 + 2
        @test ee_diode_current_A(diode, -7.0, 2)[1] ≈ -5e-3 - 1
        @test next_mode(diode, 0, 1) == 1
        @test next_mode(diode, 0, 2) == 2
        @test next_mode(diode, 2, 2) == 0
        # 직렬 2개, 병렬 3개: i = 3 i₁(v/2).
        stacked = EEDiode(; forward_voltage_V=0.6, on_resistance_Ohm=0.5, off_conductance_S=1e-3, series_count=2,
            parallel_count=3)
        @test ee_diode_current_A(stacked, 0.6, 0)[1] ≈ 3 * 3e-4
    end

    @testset "2. 지수 모델" begin
        diode = EEDiode(; model=:exponential, parameterization=:is_n, saturation_current_A=1e-12,
            emission_coefficient=2, breakdown_voltage_V=10)
        thermal_V = 1.3806503e-23 * 298.15 / 1.602176e-19
        @test ee_diode_current_A(diode, 0.5, 0)[1] ≈ 1e-12 * (exp(0.5 / (2 * thermal_V)) - 1)
        breakdown_A = -1e-12 * (exp(-(-10.5 + 10) / thermal_V) - exp(-10.5 / (2 * thermal_V)))
        @test ee_diode_current_A(diode, -10.5, 0)[1] ≈ breakdown_A
        # 두 점 매개변수: 추출한 곡선이 두 점 근처를 지난다.
        fitted = EEDiode(; model=:exponential)
        @test ee_diode_current_A(fitted, 0.6, 0)[1] ≈ 0.0137 rtol = 1e-3
        current_A, conductance_S = ee_diode_current_A(fitted, 0.65, 0)
        @test conductance_S ≈ (ee_diode_current_A(fitted, 0.65 + 1e-8, 0)[1] - current_A) / 1e-8 rtol = 1e-5
    end

    @testset "3. SPICE 다이오드" begin
        diode = SpiceDiode(; RS=0)
        # 옛 SPICE 상수 (docs/problems/171 10번).
        thermal_V = 1.3806226e-23 * 300.15 / 1.6021918e-19
        @test spice_diode_current_A(diode, 0.6)[1] ≈ 1e-14 * (exp(0.6 / thermal_V) - 1) + 1e-12 * 0.6
        knee = SpiceDiode(; IKF=1e-3, ISR=1e-12, breakdown=true, BV=5, IBV=1e-6)
        current_A, conductance_S = spice_diode_current_A(knee, 0.4)
        @test conductance_S ≈ (spice_diode_current_A(knee, 0.4 + 1e-9)[1] - current_A) / 1e-9 rtol = 1e-5
        @test spice_diode_current_A(knee, -5.2)[1] < -1e-6
        capacitor = SpiceDiode(; junction_capacitance=true, CJO=1e-9)
        @test component_states(capacitor) == 1
        @test spice_diode_capacitance_F(capacitor, 0.0) ≈ 1e-9
        @test spice_diode_capacitance_F(capacitor, -3.0) ≈ 1e-9 * 4^(-0.5)
        # 위 구간 (v ≥ FC VJ)에서도 용량이 이어진다.
        @test spice_diode_capacitance_F(capacitor, 0.5 - 1e-9) ≈ spice_diode_capacitance_F(capacitor, 0.5 + 1e-9) rtol = 1e-6
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError EEDiode(; model=:table)
        @test_throws ArgumentError EEDiode(; zener=true)
        @test_throws ArgumentError EEDiode(; on_resistance_Ohm=0)
        @test_throws ArgumentError SpiceDiode(; M=0.95)
        @test_throws ArgumentError SpiceDiode(; VJ=0.001)
        @test_throws ArgumentError SpiceDiode(; FC=0.97)
        @test_throws ArgumentError SpiceDiode(; temperature=:ambient)
        @test_throws ArgumentError SpiceDiode(; IKF=-1)
    end

    @testset "5. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "d", "type" => "diode_electrical", "nodes" => ["a", "ground"],
            "model" => "exponential", "parameterization" => "is_n", "IS" => 1e-13)
        @test NuriNetwork.network_component_from_params(params).exponential
        spice = Dict{String, Any}("name" => "s", "type" => "spice_diode", "nodes" => ["a", "ground"], "AREA" => 2)
        @test NuriNetwork.network_component_from_params(spice).area == 2
    end
end
