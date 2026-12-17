# 2상 유체 물성 센서 (작업 059g2)를 검증한다: Simscape 정적 기록 P2, IAPWS-IF97 값과의 일치, 포화 압력의 왕복,
# 건도와 기공률의 경계, 매개변수 검사, 독립 기준해 TP3, 사례 파일.
# two_phase_basic.jl이 먼저 실행되어 TwoPhaseBasicFixtures와 도우미 (two_phase_outputs, simulate_two_phase)를 정의한다.

import NuriNetwork: water_viscosity, water_conductivity_from_state, component_outputs

# 저장조 하나 (압력 p [Pa], 내부 에너지 u [J/kg])에 센서 하나를 붙여 출력 열을 읽는다.
function two_phase_sensor_values(sensor, pressure_Pa, energy_J_kg; properties=TwoPhaseFluidProperties2P())
    network = PhysicalNetwork()
    add_component!(network, "properties", properties, "n")
    reservoir = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_Pa,
        energy_spec=:internal_energy, reservoir_internal_energy_J_kg=energy_J_kg)
    add_component!(network, "reservoir", reservoir, "n")
    add_component!(network, "sensor", sensor, "n")
    _, outputs = two_phase_outputs(network)
    return outputs[:, end]
end

@testset "059g2. 2상 유체 물성 센서" begin
    @testset "1. Simscape 정적 기록 P2" begin
        # simscape_two_phase_basic.m의 P2: 저장조 6개 (과냉 액체, 혼합 셋, 과열 증기, 대기 액체) × 센서 출력 23개.
        # 같은 물성 표이므로 반올림 수준에서 같다 (측정 4e-15).
        _, outputs = two_phase_outputs(two_phase_network_p2())
        record = two_phase_basic_record("P2")
        @test size(outputs, 1) == size(record.outputs, 1) == 138
        for i in axes(record.outputs, 1)
            @test outputs[i, end] ≈ record.outputs[i, end] rtol = 1e-12
        end
    end

    @testset "2. IAPWS-IF97 값과 포화 압력" begin
        thermodynamic = ThermodynamicPropertiesSensor2P(; temperature=true, enthalpy=true, density=true,
            specific_volume=true, entropy=true)
        transport = TransportPropertiesSensor2P(; kinematic_viscosity_measure=true, thermal_conductivity_measure=true,
            prandtl_number_measure=true)
        # 순수 상의 점 (T [K], p [Pa], 영역 함수). 표 보간 오차 안에서 IF97 값과 같다.
        for (temperature_K, pressure_Pa, region) in ((400.0, 2e6, if97_region1), (330.0, 5e5, if97_region1),
                (500.0, 3e5, if97_region2), (450.0, 1.5e5, if97_region2))
            state = region(temperature_K, pressure_Pa)
            energy = state.internal_energy_J_kg
            values = two_phase_sensor_values(thermodynamic, pressure_Pa, energy)
            @test values[1] ≈ temperature_K rtol = 1e-3
            @test values[2] ≈ energy + pressure_Pa / state.density_kg_m3 rtol = 1e-3
            @test values[3] ≈ state.density_kg_m3 rtol = 1e-2
            @test values[3] * values[4] ≈ 1 rtol = 1e-14
            @test values[5] ≈ state.entropy_J_kgK rtol = 1e-2
            viscosity = water_viscosity(temperature_K, state.density_kg_m3)
            conductivity = water_conductivity_from_state(temperature_K, state)
            transport_values = two_phase_sensor_values(transport, pressure_Pa, energy)
            @test transport_values[1] ≈ viscosity rtol = 2e-2
            @test transport_values[3] ≈ conductivity rtol = 2e-2
            @test transport_values[2] ≈ transport_values[1] * values[4] rtol = 1e-14
        end
        # 포화 센서: 혼합물에서 T = T_sat(p)이므로 포화 압력을 거꾸로 읽으면 p로 돌아온다.
        saturation = SaturationPropertiesSensor2P(; pressure_measure=true, energy_measure=:enthalpy,
            density_measure=:specific_volume)
        for pressure_Pa in (1.2e5, 7e5, 3e6)
            fluid = DEFAULT_TWO_PHASE_FLUID
            energy = two_phase_energy_from_unorm(fluid, 0.4, pressure_Pa)
            values = two_phase_sensor_values(saturation, pressure_Pa, energy)
            @test values[1] ≈ if97_saturation_temperature(pressure_Pa) rtol = 1e-3
            @test values[1] ≈ values[2] rtol = 1e-12
            @test values[3] ≈ pressure_Pa rtol = 1e-12
            @test values[4] ≈ pressure_Pa rtol = 1e-12
            # h_sat − u_sat = p v_sat
            liquid_energy = two_phase_energy_from_unorm(fluid, 0.0, pressure_Pa)
            @test values[5] ≈ liquid_energy + pressure_Pa * values[7] rtol = 1e-12
            liquid_state = if97_region1(if97_saturation_temperature(pressure_Pa) - 1e-9, pressure_Pa)
            @test values[7] ≈ 1 / liquid_state.density_kg_m3 rtol = 1e-2
        end
    end

    @testset "3. 건도와 기공률의 경계" begin
        fluid = DEFAULT_TWO_PHASE_FLUID
        quality = VaporQualitySensor2P()
        void_fraction = VaporQualitySensor2P(; vapor_fraction_spec=:void_fraction)
        pressure_Pa = 4e5
        for (unorm, expected_quality) in ((-0.3, 0.0), (0.0, 0.0), (0.25, 0.25), (1.0, 1.0), (1.4, 1.0))
            energy = two_phase_energy_from_unorm(fluid, unorm, pressure_Pa)
            @test two_phase_sensor_values(quality, pressure_Pa, energy)[1] ≈ expected_quality atol = 1e-12
        end
        liquid_volume = two_phase_specific_volume(fluid, 0.0, pressure_Pa)
        vapor_volume = two_phase_specific_volume(fluid, 1.0, pressure_Pa)
        energy = two_phase_energy_from_unorm(fluid, 0.25, pressure_Pa)
        expected = vapor_volume * 0.25 / (liquid_volume + (vapor_volume - liquid_volume) * 0.25)
        @test two_phase_sensor_values(void_fraction, pressure_Pa, energy)[1] ≈ expected rtol = 1e-12
        # α = x v_v / v: 혼합물 비체적과의 관계
        @test expected ≈ 0.25 * vapor_volume / two_phase_specific_volume(fluid, 0.25, pressure_Pa) rtol = 1e-12
        for unorm in (-0.5, 1.5)
            energy = two_phase_energy_from_unorm(fluid, unorm, pressure_Pa)
            @test two_phase_sensor_values(void_fraction, pressure_Pa, energy)[1] == clamp(unorm, 0, 1)
        end
        # p ≥ p_crit이면 −1이다. 저장조 압력은 표 끝으로 잘리므로 막은 체적실 (2.3e7 Pa, 표 끝 위, 선형 외삽)을 쓴다.
        for sensor in (quality, void_fraction)
            network = PhysicalNetwork()
            chamber = ConstantVolumeChamber2P(; initial_pressure_Pa=2.3e7, energy_spec=:internal_energy,
                initial_internal_energy_J_kg=2.0e6)
            add_component!(network, "chamber", chamber, "n", "h")
            add_component!(network, "cap", Cap2P(), "n")
            add_component!(network, "pressure_sensor", PressureInternalEnergySensor2P(), "n")
            add_component!(network, "sensor", sensor, "n")
            _, outputs = two_phase_outputs(network)
            @test outputs[1, end] > DEFAULT_TWO_PHASE_FLUID.critical_pressure_Pa
            @test outputs[2, end] == -1
        end
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError SaturationPropertiesSensor2P(; temperature_measure=false)
        @test_throws ArgumentError SaturationPropertiesSensor2P(; energy_measure=:entropy)
        @test_throws ArgumentError SaturationPropertiesSensor2P(; density_measure=:on)
        @test_throws ArgumentError SaturationPropertiesSensor2P(; pressure_measure=1)
        @test_throws ArgumentError ThermodynamicPropertiesSensor2P(; density=false)
        @test_throws ArgumentError TransportPropertiesSensor2P(; dynamic_viscosity_measure=false)
        @test_throws ArgumentError VaporQualitySensor2P(; vapor_fraction_spec=:mass_fraction)
        @test component_outputs(SaturationPropertiesSensor2P(; temperature_measure=false, energy_measure=:enthalpy)) == 2
        @test component_outputs(SaturationPropertiesSensor2P(; pressure_measure=true, density_measure=:density)) == 6
    end

    @testset "5. 독립 기준해 TP3" begin
        system = build_two_phase_basic_system("TP3")
        reference = two_phase_basic_record("TP3"; simscape=false)
        for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
            result = simulate_two_phase(system, method_type, TWO_PHASE_BASIC_END_S.TP3)
            @test two_phase_basic_relative_error(result.outputs["net"], reference.outputs) <=
                TWO_PHASE_SENSORS_REFERENCE_LIMITS[i][3]
        end
    end

    @testset "6. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "two_phase_sensors.toml")
        expected = simulate_two_phase(build_two_phase_basic_system("TP3"), BDF, 4.0)
        @test run_case(load_case(example_path)) == expected
        mktempdir() do directory
            text = read(example_path, String)
            case_path = joinpath(directory, "two_phase_sensors.toml")
            write(case_path, replace(text, "energy_measure = \"enthalpy\"" => "energy_measure = \"entropy\""))
            @test_throws ArgumentError run_case(load_case(case_path))
            write(case_path, replace(text, "vapor_fraction_spec = \"void_fraction\"" => "vapor_fraction_spec = 1"))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
