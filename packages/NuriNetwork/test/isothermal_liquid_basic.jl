# 등온 액체 기본 망의 물성, 매개변수, 정상 유량, 질량 보존, 물성 전파와 사례 설정을 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "isothermal_liquid_basic_fixtures.jl"))
using .IsothermalLiquidBasicFixtures

function simulate_isothermal_liquid(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=ISOTHERMAL_LIQUID_BASIC_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

# 입력 없는 망을 짧게 풀어 마지막 출력을 반환한다.
function isothermal_liquid_final_outputs(network; t_end=0.01)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate_isothermal_liquid(system, DormandPrince, t_end; n_steps=2)
    return result.outputs["net"][:, end]
end

const ISOTHERMAL_LIQUID_I1_COMPONENTS = """
[[block.component]]
name = "reservoir"
type = "reservoir_il"
nodes = ["n0"]

[[block.component]]
name = "pressure_source"
type = "pressure_source_il"
nodes = ["n0", "n1"]

[[block.component]]
name = "flow_sensor"
type = "flow_rate_sensor_il"
nodes = ["n1", "n2"]
sensor_type = "mass_volumetric"

[[block.component]]
name = "restriction"
type = "local_restriction_il"
nodes = ["n2", "n3"]
restriction_type = "fixed"
restriction_area = 1e-5
Cd = 0.64
Re_c = 150.0

[[block.component]]
name = "chamber"
type = "constant_volume_chamber_il"
nodes = ["n3"]
volume = 1e-3
p_I = 101325.0

[[block.component]]
name = "resistance"
type = "flow_resistance_il"
nodes = ["n3", "n0"]
delta_p_nominal = 1e5
mdot_nominal = 0.05
laminar_fraction = 1e-3

[[block.component]]
name = "leakage"
type = "laminar_leakage_il"
nodes = ["n3", "n0"]
diameter = 1e-3
length = 5.0

[[block.component]]
name = "infinite"
type = "infinite_flow_resistance_il"
nodes = ["n3", "n0"]

[[block.component]]
name = "cap"
type = "cap_il"
nodes = ["n3"]

[[block.component]]
name = "pressure_sensor"
type = "pressure_sensor_il"
nodes = ["n3"]
pressure_measure = "absolute"
"""

function isothermal_liquid_case_text(components)
    return """
    [case]
    name = "isothermal_liquid_i1"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 2.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 5e5
    bias = 6e5
    frequency_SI = 1.0
    phase = 0.0

    [[block]]
    name = "net"
    type = "physical_network"

    $components
    [[connection]]
    from = "u1:1"
    to = "net:1"
    """
end

@testset "등온 액체 기본 망 (IL)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError IsothermalLiquidFluid(; density_kg_m3=0)
        @test_throws ArgumentError IsothermalLiquidFluid(; bulk_modulus_Pa=-1)
        @test_throws ArgumentError IsothermalLiquidFluid(; bulk_modulus_model=:quadratic)
        @test_throws ArgumentError IsothermalLiquidFluid(; bulk_modulus_model="linear")
        @test_throws ArgumentError IsothermalLiquidFluid(; kinematic_viscosity_m2_s=NaN)
        @test_throws ArgumentError IsothermalLiquidFluid(; air_fraction=1)
        @test_throws ArgumentError IsothermalLiquidFluid(; air_fraction=-0.1)
        @test_throws ArgumentError IsothermalLiquidFluid(; polytropic_index=0.9)
        @test_throws ArgumentError IsothermalLiquidFluid(; air_dissolution=1)
        @test_throws ArgumentError IsothermalLiquidFluid(; air_dissolution=true, critical_pressure_Pa=1e5)
        @test_throws ArgumentError IsothermalLiquidFluid(; minimum_pressure_Pa=2e5)
        @test_throws ArgumentError IsothermalLiquidFluid(; bulk_modulus_model=:linear, bulk_modulus_gain=0)
        # 선형 모델: p_min > p_atm − β_L/K = 101325 − 1e5/1 = 1325 Pa여야 한다.
        @test_throws ArgumentError IsothermalLiquidFluid(; bulk_modulus_model=:linear, bulk_modulus_Pa=1e5,
            bulk_modulus_gain=1, minimum_pressure_Pa=1000)
        @test_throws ArgumentError ReservoirIL(; pressure_spec=:gauge)
        @test_throws ArgumentError ReservoirIL(; pressure_input=1)
        @test_throws ArgumentError LaminarLeakageIL(; diameter_m=0)
        @test_throws ArgumentError LaminarLeakageIL(; length_m=0)
        @test_throws ArgumentError LaminarLeakageIL(; cross_section_geometry=:annular, inner_diameter_m=1e-3,
            outer_diameter_m=1e-3)
        @test_throws ArgumentError LaminarLeakageIL(; cross_section_geometry=:elliptical, major_axis_m=1e-3,
            minor_axis_m=2e-3)
        @test_throws ArgumentError LaminarLeakageIL(; cross_section_geometry=:custom, resistance_Pa_s_m3=0)
        @test_throws ArgumentError LaminarLeakageIL(; cross_section_geometry=:square)
        @test_throws ArgumentError FlowResistanceIL(; nominal_mass_flow_kg_s=0)
        @test_throws ArgumentError FlowResistanceIL(; laminar_fraction=-1)
        @test_throws ArgumentError LocalRestrictionIL(; restriction_type=:fixed, restriction_area_m2=0)
        @test_throws ArgumentError LocalRestrictionIL(; restriction_type=:fixed, restriction_area_m2=1e-3, port_area_m2=1e-3)
        @test_throws ArgumentError LocalRestrictionIL(; minimum_area_m2=0)
        @test_throws ArgumentError LocalRestrictionIL(; minimum_area_m2=1e-3, maximum_area_m2=1e-4)
        @test_throws ArgumentError LocalRestrictionIL(; maximum_area_m2=1e-2, port_area_m2=1e-2)
        @test_throws ArgumentError LocalRestrictionIL(; discharge_coefficient=0)
        @test_throws ArgumentError LocalRestrictionIL(; pressure_recovery="on")
        @test_throws ArgumentError ConstantVolumeChamberIL(; volume_m3=0)
        @test_throws ArgumentError ConstantVolumeChamberIL(; initial_pressure_Pa=0)
        @test_throws ArgumentError PressureSourceIL(; source_type=:fixed)
        @test_throws ArgumentError FlowRateSourceIL(; flow_type=:energy)
        @test_throws ArgumentError PressureSensorIL(; pressure_measure=:relative)
        @test_throws ArgumentError FlowRateSensorIL(; sensor_type=:energy)
        # 지정 저장조 압력은 망에서 물성을 받은 뒤 p_min과 비교한다.
        network = PhysicalNetwork()
        add_component!(network, "properties", IsothermalLiquidPropertiesIL(; minimum_pressure_Pa=1e3), "n0")
        add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=500), "n0")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "2. 밀도와 압력 미분" begin
        # 공기가 없으면 ρ = ρ_L exp((p − p_atm)/β_L), 선형 모델은 ρ_L (1 + K (p − p_atm)/β_L)^(1/K).
        pure = IsothermalLiquidFluid(; air_fraction=0)
        @test NuriNetwork.liquid_density(pure, 3e6) ≈ 998.21 * exp((3e6 - 101325) / 2.1791e9) rtol = 1e-15
        linear = IsothermalLiquidFluid(; air_fraction=0, bulk_modulus_model=:linear)
        @test NuriNetwork.liquid_density(linear, 3e6) ≈ 998.21 * (1 + 6 * (3e6 - 101325) / 2.1791e9)^(1 / 6) rtol = 1e-15
        # 대기압에서 섞인 공기: ρ = (1 − α) ρ_L + α ρ_g.
        mixture = IsothermalLiquidFluid()
        @test NuriNetwork.liquid_density(mixture, 101325) ≈ 0.995 * 998.21 + 0.005 * 1.225 rtol = 1e-15
        # p < p_min에서는 p_min의 값을 쓴다.
        @test NuriNetwork.liquid_density(mixture, 0.5) == NuriNetwork.liquid_density(mixture, 1.0)
        # 상수 모델의 지수 인수가 100을 넘으면 e¹⁰⁰(1 + 인수 − 100)으로 잇는다.
        huge_Pa = 101325 + 101 * 2.1791e9
        @test NuriNetwork.liquid_density(pure, huge_Pa) ≈ 998.21 * exp(100.0) * 2 rtol = 1e-12
        # dρ/dp는 중심 차분과 맞는다 (공기 용해의 3차 이음 안과 밖).
        dissolving = IsothermalLiquidFluid(; ISOTHERMAL_LIQUID_I2_FLUID...)
        for fluid in (pure, linear, mixture, dissolving)
            for pressure_Pa in (5e4, 2e5, 1e6, 2.5e6, 5e6)
                step_Pa = 1e-3 * pressure_Pa
                difference = (NuriNetwork.liquid_density(fluid, pressure_Pa + step_Pa) -
                    NuriNetwork.liquid_density(fluid, pressure_Pa - step_Pa)) / (2 * step_Pa)
                @test NuriNetwork.liquid_density_derivative(fluid, pressure_Pa) ≈ difference rtol = 1e-5
            end
        end
    end

    @testset "3. 정상 유량의 닫힌 식" begin
        fluid = IsothermalLiquidFluid()
        drop_Pa = 3e5
        # 대기 저장조 → 일정 압력 원천 → 유량 센서 → 부품 → 대기 저장조.
        function steady_flow(component)
            network = PhysicalNetwork()
            add_component!(network, "reservoir", ReservoirIL(), "n0")
            add_component!(network, "source", PressureSourceIL(; source_type=:constant, pressure_differential_Pa=drop_Pa), "n0", "n1")
            add_component!(network, "sensor", FlowRateSensorIL(; sensor_type=:mass_volumetric), "n1", "n2")
            add_component!(network, "element", component, "n2", "n0")
            return isothermal_liquid_final_outputs(network)
        end
        high_Pa = 101325 + drop_Pa
        conductance = π * 1e-3^4 / 128 / (1.0034e-6 * 5)
        outputs = steady_flow(LaminarLeakageIL())
        @test outputs[1] ≈ conductance * drop_Pa rtol = 1e-12
        @test outputs[2] ≈ outputs[1] / NuriNetwork.liquid_density(fluid, high_Pa) rtol = 1e-12

        custom = steady_flow(LaminarLeakageIL(; cross_section_geometry=:custom, resistance_Pa_s_m3=2e9))
        average_density = (NuriNetwork.liquid_density(fluid, high_Pa) + NuriNetwork.liquid_density(fluid, 101325)) / 2
        @test custom[1] ≈ average_density * drop_Pa / 2e9 rtol = 1e-12

        # p_A − p_B = k ṁ √(ṁ² + ṁ_lam²): ṁ² = (−ṁ_lam² + √(ṁ_lam⁴ + 4 Δp²/k²))/2.
        resistance = steady_flow(FlowResistanceIL())
        coefficient = 1000 / 0.1^2
        laminar = 1e-4
        expected = sqrt((-laminar^2 + sqrt(laminar^4 + 4 * drop_Pa^2 / coefficient^2)) / 2)
        @test resistance[1] ≈ expected rtol = 1e-10

        restriction = steady_flow(LocalRestrictionIL(; restriction_type=:fixed, restriction_area_m2=1e-5))
        critical_Pa = π / 4 * average_density / (2 * 1e-5) * (150 * 1.0034e-6 / 0.64)^2
        expected = drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4) * sqrt(2 * average_density) * 0.64 * 1e-5
        @test restriction[1] ≈ expected rtol = 1e-12

        # 부피 유량 원천 V > 0: ṁ = V ρ(p_B). 저장조 B는 지정 압력 5e5 Pa다.
        network = PhysicalNetwork()
        add_component!(network, "reservoir", ReservoirIL(), "n0")
        add_component!(network, "source", FlowRateSourceIL(; source_type=:constant, flow_type=:volumetric,
            volumetric_flow_m3_s=1e-4), "n0", "n1")
        add_component!(network, "sensor", FlowRateSensorIL(), "n1", "n2")
        add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=5e5), "n2")
        add_component!(network, "gauge", PressureSensorIL(; pressure_measure=:gauge), "n2")
        add_component!(network, "difference", PressureSensorIL(), "n2", "n0")
        outputs = isothermal_liquid_final_outputs(network)
        @test outputs[1] ≈ 1e-4 * NuriNetwork.liquid_density(fluid, 5e5) rtol = 1e-14
        @test outputs[2] ≈ 5e5 - 101325 rtol = 1e-14
        @test outputs[3] ≈ 5e5 - 101325 rtol = 1e-14

        # 입력 압력 저장조는 p_min 아래를 p_min으로 자른다.
        network = PhysicalNetwork()
        add_component!(network, "reservoir", ReservoirIL(; pressure_input=true), "n0")
        add_component!(network, "absolute", PressureSensorIL(; pressure_measure=:absolute), "n0")
        system = BlockSystem()
        add_block!(system, "u1", SineWave(; amplitude=0.0, bias=-5.0, frequency_Hz=1.0, phase_rad=0.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("u1", 1), ("net", 1))
        result = simulate_isothermal_liquid(system, DormandPrince, 0.01; n_steps=2)
        @test result.outputs["net"][1, end] == 1.0
    end

    @testset "4. 체적실 질량 보존" begin
        # 일정 질량 유량 ṁ이 체적실로 들어가면 V (ρ(p(t)) − ρ(p₀)) = ṁ t다.
        for fluid_keywords in ((;), ISOTHERMAL_LIQUID_I2_FLUID)
            network = PhysicalNetwork()
            add_component!(network, "properties", IsothermalLiquidPropertiesIL(; fluid_keywords...), "n0")
            add_component!(network, "reservoir", ReservoirIL(), "n0")
            add_component!(network, "source", FlowRateSourceIL(; source_type=:constant, mass_flow_kg_s=0.01), "n0", "n1")
            add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=1e-3), "n1")
            add_component!(network, "absolute", PressureSensorIL(; pressure_measure=:absolute), "n1")
            fluid = IsothermalLiquidFluid(; fluid_keywords...)
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network))
            result = simulate_isothermal_liquid(system, DormandPrince, 1.0)
            pressure_Pa = result.outputs["net"][1, :]
            stored_kg = 1e-3 .* (NuriNetwork.liquid_density.(Ref(fluid), pressure_Pa) .- NuriNetwork.liquid_density(fluid, 101325))
            # 측정 (2026-12-14): 기본 물성 1.0e-13 kg, I2 물성 2.9e-12 kg (들어간 질량 0.01 kg).
            @test maximum(abs, stored_kg .- 0.01 .* result.t) <= 2e-11
            @test pressure_Pa[end] > 1e6
        end
    end

    @testset "5. 물성 전파와 충돌" begin
        # 물성 블록은 부품을 따라 묶음 전체에 퍼진다: 저항 건너편 부피 유량 원천도 새 밀도를 쓴다.
        fluid_keywords = (density_kg_m3=850, air_fraction=0)
        network = PhysicalNetwork()
        add_component!(network, "properties", IsothermalLiquidPropertiesIL(; fluid_keywords...), "n0")
        add_component!(network, "reservoir", ReservoirIL(), "n0")
        add_component!(network, "leakage", LaminarLeakageIL(), "n0", "n1")
        add_component!(network, "outlet", ReservoirIL(), "n1")
        add_component!(network, "source", FlowRateSourceIL(; source_type=:constant, flow_type=:volumetric,
            volumetric_flow_m3_s=1e-4), "n1", "n2")
        add_component!(network, "sensor", FlowRateSensorIL(), "n2", "n3")
        add_component!(network, "target", ReservoirIL(), "n3")
        outputs = isothermal_liquid_final_outputs(network)
        @test outputs[1] ≈ 1e-4 * 850 rtol = 1e-14

        add_component!(network, "second_properties", IsothermalLiquidPropertiesIL(), "n3")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "6. 독립 기준해" begin
        for name in ISOTHERMAL_LIQUID_BASIC_MODELS
            system = build_isothermal_liquid_basic_system(name)
            reference = isothermal_liquid_basic_reference(name)
            limits = getproperty(ISOTHERMAL_LIQUID_BASIC_REFERENCE_LIMITS, Symbol(name))
            t_end = getproperty(ISOTHERMAL_LIQUID_BASIC_END_S, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_isothermal_liquid(system, method_type, t_end)
                @test isothermal_liquid_basic_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "isothermal_liquid_basic.toml")
        expected = simulate_isothermal_liquid(build_isothermal_liquid_basic_system("I2"), BDF, 3.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "liquid.toml")
            write(case_path, isothermal_liquid_case_text(ISOTHERMAL_LIQUID_I1_COMPONENTS))
            expected = simulate_isothermal_liquid(build_isothermal_liquid_basic_system("I1"), BDF, 2.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            invalid_volume = replace(ISOTHERMAL_LIQUID_I1_COMPONENTS, "volume = 1e-3" => "volume = 0.0")
            write(case_path, isothermal_liquid_case_text(invalid_volume))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_type = replace(ISOTHERMAL_LIQUID_I1_COMPONENTS, "restriction_type = \"fixed\"" => "restriction_type = \"open\"")
            write(case_path, isothermal_liquid_case_text(invalid_type))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
