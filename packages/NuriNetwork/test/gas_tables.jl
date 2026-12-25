# 표로 주는 기체 물성 (반완전 기체, 실제 기체)을 완전 기체의 식, 열역학 관계, 보존 법칙으로 검증한다.
# gas_basic.jl의 `gas_component_mismatches`, `gas_outputs`를 쓴다.

import NuriNetwork: gas_specific_heat, gas_dynamic_viscosity, gas_conductivity, gas_prandtl, gas_volume_slopes

# 완전 기체 (R = 287, c_p = 1000, h_ref = 420e3 at 293.15 K)의 식으로 만든 표. 로그 격자라 밀도의 보간이 정확하다.
const TABLE_TEMPERATURES_K = collect(200.0:2.0:900.0)
const TABLE_PRESSURES_Pa = exp.(range(log(1e4), log(2e6), 60))

function semiperfect_air(; keywords...)
    T = TABLE_TEMPERATURES_K
    return GasProperties(; gas_model=:semiperfect, temperatures_K=T, enthalpies_J_kg=420e3 .+ 1000 .* (T .- 293.15),
        specific_heats_J_kgK=fill(1000.0, length(T)), viscosities_Pa_s=fill(18e-6, length(T)),
        conductivities_W_mK=fill(0.026, length(T)), keywords...)
end

function real_air_tables()
    T, p = TABLE_TEMPERATURES_K, TABLE_PRESSURES_Pa
    table(f) = [f(temperature, pressure) for temperature in T, pressure in p]
    return (; temperatures_K=T, pressures_Pa=p, densities_kg_m3=table((T, p) -> p / (287 * T)),
        entropies_J_kgK=table((T, p) -> 1000 * log(T) - 287 * log(p)),
        enthalpies_J_kg=table((T, p) -> 420e3 + 1000 * (T - 293.15)), specific_heats_J_kgK=table((T, p) -> 1000.0),
        viscosities_Pa_s=table((T, p) -> 18e-6 * (T / 293.15)^0.7), conductivities_W_mK=table((T, p) -> 0.026 + 1e-9 * p),
        bulk_moduli_Pa=table((T, p) -> p), expansion_coefficients_1_K=table((T, p) -> 1 / T))
end

@testset "표로 주는 기체 물성 (G)" begin
    perfect = GasProperties()
    semiperfect = semiperfect_air()
    real = GasProperties(; gas_model=:real, real_air_tables()...)

    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError GasProperties(; gas_model=:ideal)
        @test_throws ArgumentError GasProperties(; temperatures_K=[200.0, 300.0])
        @test_throws ArgumentError GasProperties(; gas_model=:semiperfect, temperatures_K=[200.0, 300.0])
        @test_throws ArgumentError semiperfect_air(; specific_heats_J_kgK=fill(280.0, length(TABLE_TEMPERATURES_K)))
        @test_throws ArgumentError semiperfect_air(; viscosities_Pa_s=[18e-6])
        tables = real_air_tables()
        @test_throws ArgumentError GasProperties(; gas_model=:real, tables..., pressures_Pa=reverse(tables.pressures_Pa))
        @test_throws ArgumentError GasProperties(; gas_model=:real, tables..., densities_kg_m3=-tables.densities_kg_m3)
        # c_v = c_p − T α² β/ρ가 음수인 표.
        @test_throws ArgumentError GasProperties(; gas_model=:real, tables...,
            expansion_coefficients_1_K=3 .* tables.expansion_coefficients_1_K)
        # 유효 범위의 기본값은 표의 범위다.
        @test (semiperfect.minimum_temperature_K, semiperfect.maximum_temperature_K) == (200, 900)
        @test (semiperfect.minimum_pressure_Pa, semiperfect.maximum_pressure_Pa) == (1, Inf)
        @test (real.minimum_pressure_Pa, real.maximum_pressure_Pa) == extrema(TABLE_PRESSURES_Pa)
        # 완전 기체의 식으로만 만든 블록은 표를 조용히 무시하지 않고 오류를 낸다.
        @test_throws ArgumentError gas_enthalpy(real, 300.0)
        @test_throws ArgumentError NuriNetwork.gas_specific_heat(semiperfect)
        # 케이스의 키로 읽는다.
        params = Dict{String, Any}("name" => "gas", "type" => "gas_properties_g", "gas_spec" => "semiperfect",
            "T_TLU" => [200.0, 900.0], "h_TLU" => [0.0, 7e5], "cp_TLU" => [1000.0, 1000.0],
            "mu_TLU" => [18e-6, 18e-6], "k_TLU" => [0.026, 0.026])
        @test NuriNetwork.network_component_from_params(params).gas.model isa NuriNetwork.SemiperfectGas
    end

    @testset "2. 완전 기체의 표는 완전 기체와 같다" begin
        for (T, p) in ((251.3, 0.7e5), (640.9, 1.3e6)), gas in (semiperfect, real)
            @test gas_density(gas, T, p) ≈ gas_density(perfect, T, p) rtol = 1e-12
            @test gas_enthalpy(gas, T, p) ≈ gas_enthalpy(perfect, T, p) rtol = 1e-12
            @test gas_sound_speed(gas, T, p) ≈ gas_sound_speed(perfect, T, p) rtol = 1e-5
            @test gas_specific_heat(gas, T, p) ≈ 1000 rtol = 1e-12
            rise(gas) = gas_entropy(gas, T, p) - gas_entropy(gas, 293.15, 101325.0)
            @test rise(gas) ≈ rise(perfect) atol = 1e-2
            for (slope, expected) in zip(gas_volume_slopes(gas.model, T, p), gas_volume_slopes(perfect.model, T, p))
                @test slope ≈ expected rtol = 2e-3
            end
        end
        @test gas_dynamic_viscosity(real, 400.0, 1e5) ≈ 18e-6 * (400 / 293.15)^0.7 rtol = 1e-5
        @test gas_prandtl(semiperfect, 400.0, 1e5) ≈ 1000 * 18e-6 / 0.026 rtol = 1e-12
        # 점성 계수와 열전도도는 표 밖에서 끝값이다.
        @test gas_dynamic_viscosity(real, 2000.0, 1e5) ≈ 18e-6 * (900 / 293.15)^0.7 rtol = 1e-12
        @test gas_conductivity(real, 300.0, 1e8) ≈ 0.026 + 1e-9 * 2e6 rtol = 1e-12
    end

    @testset "3. 부품 야코비안" begin
        for gas in (semiperfect, real)
            with_gas(component) = with_domain_parameters(component, ntuple(_ -> gas, 5))
            h(T) = gas_enthalpy(gas, T, 2e5)
            pipe = with_gas(PipeG(; length_m=0.8, area_m2=1e-3, hydraulic_diameter_m=0.03))
            # z = (p_A, T_A, p_B, T_B, T_H, 포트마다 ṁ, Φ, T_out, p_X, p_X,ch, T_XI, 마지막에 Q_H). 표의 칸 경계를 피한다.
            for sign in (1, -1)
                internals = [sign * 0.03, sign * 9000.0, 311.3, 2.02e5, 1.1e5, 310.7,
                    -sign * 0.028, -sign * 8800.0, 312.9, 1.98e5, 1.05e5, 311.1, 40.0]
                @test isempty(gas_component_mismatches(pipe, [2.03e5, 305.1, 1.97e5, 320.7, 350.0], internals;
                    states=[2e5, 312.3]))
            end
            restriction = with_gas(LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=2e-4, area_m2=1e-3))
            internals = [0.02, 6000.0, -6100.0, h(311.3), 311.0, 311.5, 1.7e5, 305.3, 310.9, 311.7, 60.0]
            @test isempty(gas_component_mismatches(restriction, [2e5, 311.1, 1.9e5, 307.3], internals))
        end
    end

    @testset "4. 완전 기체의 표로 푼 회로" begin
        # 저장조에서 관과 조임을 지나 체적실을 채운다. 표의 간격만큼만 완전 기체의 답과 다르다.
        function filled_chamber(properties)
            network = PhysicalNetwork()
            add_component!(network, "properties", properties, "a")
            add_component!(network, "inlet", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=3e5,
                reservoir_temperature_K=350, area_m2=1e-3), "a")
            add_component!(network, "restriction", LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=1e-5,
                area_m2=1e-3), "a", "b")
            add_component!(network, "chamber", ConstantVolumeChamberG(; volume_m3=1e-3, area_A_m2=1e-3), "b", "wall")
            add_component!(network, "insulator", HeatFlowRateSource(; heat_flow_W=0), "ground", "wall")
            add_component!(network, "sensor", PressureTemperatureSensorG(), "b")
            return gas_outputs(network; t_end=0.2, n_steps=20)[2]
        end
        expected = filled_chamber(GasPropertiesG())
        T = TABLE_TEMPERATURES_K
        semi = GasPropertiesG(; gas_model=:semiperfect, temperatures_K=T, enthalpies_J_kg=420e3 .+ 1000 .* (T .- 293.15),
            specific_heats_J_kgK=fill(1000.0, length(T)), viscosities_Pa_s=fill(18e-6, length(T)),
            conductivities_W_mK=fill(0.026, length(T)))
        @test filled_chamber(semi) ≈ expected rtol = 1e-5
        @test filled_chamber(GasPropertiesG(; gas_model=:real, real_air_tables()...)) ≈ expected rtol = 1e-3
    end
end
