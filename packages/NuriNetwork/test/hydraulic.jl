# 유압 (Hydraulic) 블록의 매개변수, 닫힌 식, 기준해 비교와 사례 설정을 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "hydraulic_fixtures.jl"))
using .HydraulicFixtures

# 기본 유압 유체 (CustomHydraulicFluid가 없는 망)의 밀도 ρ [kg/m³]와 동점성 계수 ν [m²/s].
const DEFAULT_H_DENSITY = NuriNetwork.DEFAULT_HYDRAULIC_FLUID.density_kg_m3
const DEFAULT_H_VISCOSITY = NuriNetwork.DEFAULT_HYDRAULIC_FLUID.kinematic_viscosity_m2_s

function simulate_hydraulic(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=HYDRAULIC_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

# 입력 u1 = bias (상수)를 망 입력 1에 연결하고 결과를 반환한다.
function hydraulic_outputs(network, bias; t_end=0.01, n_steps=2)
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude=0.0, bias, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("u1", 1), ("net", 1))
    return simulate_hydraulic(system, BDF, t_end; n_steps)
end

# 입력 압력 원천 (ground → n1), 유량 센서 (n1 → n2), 시험 요소 (n2 → ground)의 망.
function hydraulic_element_network(element; fluid=nothing)
    network = PhysicalNetwork()
    if fluid !== nothing
        add_component!(network, "fluid", fluid, "n1")
    end
    add_component!(network, "pressure_source", HydraulicPressureSource(), "ground", "n1")
    add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n1", "n2")
    add_component!(network, "element", element, "n2", "ground")
    return network
end

# 명세 식: q = C_d S √(2/ρ) Δp / (Δp² + p_cr²)^(1/4).
function expected_orifice_flow(fluid, area_m2, drop_Pa, critical_Pa)
    return 0.7 * area_m2 * sqrt(2 / fluid.density_kg_m3) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

const HYDRAULIC_H1_CASE = """
    [case]
    name = "hydraulic_h1"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 1.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 3e6
    bias = 5e6
    frequency_SI = 2.0
    phase = 0.0

    [[block]]
    name = "u2"
    type = "sine_wave"
    amplitude = 8e-7
    bias = 1e-6
    frequency_SI = 1.0
    phase = 0.0

    [[block]]
    name = "u3"
    type = "sine_wave"
    amplitude = 0.02
    bias = 0.0
    frequency_SI = 1.5
    phase = 0.0

    [[block]]
    name = "net"
    type = "physical_network"

    [[block.component]]
    name = "fluid"
    type = "custom_hydraulic_fluid"
    nodes = ["n1"]
    density = 870.0
    viscosity_kin = 3e-5
    bulk = 1.2e9
    alpha = 0.01

    [[block.component]]
    name = "pressure_source"
    type = "hydraulic_pressure_source"
    nodes = ["ground", "n0"]

    [[block.component]]
    name = "flow_sensor"
    type = "hydraulic_flow_rate_sensor"
    nodes = ["n0", "n1"]

    [[block.component]]
    name = "orifice"
    type = "constant_area_hydraulic_orifice"
    nodes = ["n1", "n2"]
    area = 2e-6

    [[block.component]]
    name = "chamber"
    type = "constant_volume_hydraulic_chamber"
    nodes = ["n2"]
    ch_volume = 1e-4

    [[block.component]]
    name = "variable_orifice"
    type = "variable_area_hydraulic_orifice"
    nodes = ["n2", "n3"]
    lam_spec = "reynolds"

    [[block.component]]
    name = "piston_chamber"
    type = "hydraulic_piston_chamber"
    nodes = ["n3"]
    area = 5e-4
    init_pos = 0.05
    V_dead = 1e-5

    [[block.component]]
    name = "resistance"
    type = "linear_hydraulic_resistance"
    nodes = ["n3", "ground"]
    resistance = 2e10

    [[block.component]]
    name = "pressure_sensor_2"
    type = "hydraulic_pressure_sensor"
    nodes = ["n2", "ground"]

    [[block.component]]
    name = "pressure_sensor_3"
    type = "hydraulic_pressure_sensor"
    nodes = ["n3", "ground"]

    [[connection]]
    from = "u1:1"
    to = "net:1"

    [[connection]]
    from = "u2:1"
    to = "net:2"

    [[connection]]
    from = "u3:1"
    to = "net:3"
    """

const HYDRAULIC_H3_COMPONENTS = """
    [[block.component]]
    name = "fluid"
    type = "custom_hydraulic_fluid"
    nodes = ["n1"]
    density = 900.0
    viscosity_kin = 2e-5
    bulk = 1.4e9
    alpha = 0.002

    [[block.component]]
    name = "pressure_source"
    type = "hydraulic_pressure_source"
    nodes = ["ground", "n1"]
    source_type = "constant"
    commanded_pressure = 2e6

    [[block.component]]
    name = "resistance"
    type = "linear_hydraulic_resistance"
    nodes = ["n1", "n2"]
    resistance = 1e10

    [[block.component]]
    name = "chamber"
    type = "constant_volume_hydraulic_chamber"
    nodes = ["n2"]
    ch_sp = "cylinder"
    d_in = 0.02
    length = 0.3

    [[block.component]]
    name = "cap"
    type = "hydraulic_cap"
    nodes = ["n2"]

    [[block.component]]
    name = "constant_mass_source"
    type = "hydraulic_mass_flow_rate_source"
    nodes = ["ground", "n2"]
    source_type = "constant"
    commanded_mass_flow = 5e-3

    [[block.component]]
    name = "mass_source"
    type = "hydraulic_mass_flow_rate_source"
    nodes = ["n2", "n3"]

    [[block.component]]
    name = "constant_flow_source"
    type = "hydraulic_flow_rate_source"
    nodes = ["ground", "n3"]
    source_type = "constant"
    commanded_flow_rate = 1e-5

    [[block.component]]
    name = "infinite_resistance"
    type = "infinite_hydraulic_resistance"
    nodes = ["n1", "n3"]

    [[block.component]]
    name = "interface"
    type = "interface_h_il"
    nodes = ["n3", "m1"]

    [[block.component]]
    name = "il_chamber"
    type = "constant_volume_chamber_il"
    nodes = ["m1"]
    volume = 2e-4
    p_I = 3e5

    [[block.component]]
    name = "il_leakage"
    type = "laminar_leakage_il"
    nodes = ["m1", "m0"]
    diameter = 1e-3
    length = 0.5

    [[block.component]]
    name = "il_reservoir"
    type = "reservoir_il"
    nodes = ["m0"]

    [[block.component]]
    name = "pressure_sensor_2"
    type = "hydraulic_pressure_sensor"
    nodes = ["n2", "ground"]

    [[block.component]]
    name = "pressure_sensor_3"
    type = "hydraulic_pressure_sensor"
    nodes = ["n3", "ground"]

    [[block.component]]
    name = "il_pressure_sensor"
    type = "pressure_sensor_il"
    nodes = ["m1"]
    pressure_measure = "absolute"
    """

# 모든 유압 CLI 키를 기본값이 아닌 값으로 지나는 망. 입력은 압력 원천, 가변 조임, 피스톤, 가변 체적 순이다.
const HYDRAULIC_ALL_KEYS_CASE = """
    [case]
    name = "hydraulic_all_keys"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-6
    absolute_tolerance = 1e-9
    t_end = 0.05
    n_steps = 10

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 1e6
    bias = 3e6
    frequency_SI = 10.0
    phase = 0.0

    [[block]]
    name = "u2"
    type = "sine_wave"
    amplitude = 1e-6
    bias = 2e-6
    frequency_SI = 10.0
    phase = 0.0

    [[block]]
    name = "u3"
    type = "sine_wave"
    amplitude = 0.02
    bias = 0.0
    frequency_SI = 10.0
    phase = 0.0

    [[block]]
    name = "u4"
    type = "sine_wave"
    amplitude = 1e-5
    bias = 2e-5
    frequency_SI = 10.0
    phase = 0.0

    [[block]]
    name = "net"
    type = "physical_network"

    [[block.component]]
    name = "fluid"
    type = "custom_hydraulic_fluid"
    nodes = ["n1"]
    density = 880.0
    viscosity_kin = 1.5e-5
    bulk = 1e9
    alpha = 0.008

    [[block.component]]
    name = "pressure_source"
    type = "hydraulic_pressure_source"
    nodes = ["ground", "n0"]
    source_type = "controlled"

    [[block.component]]
    name = "flow_sensor"
    type = "hydraulic_flow_rate_sensor"
    nodes = ["n0", "n1"]

    [[block.component]]
    name = "orifice"
    type = "constant_area_hydraulic_orifice"
    nodes = ["n1", "n2"]
    area = 3e-6
    C_d = 0.65
    lam_spec = "pressure_ratio"
    B_lam = 0.99
    Re_cr = 15.0

    [[block.component]]
    name = "chamber"
    type = "constant_volume_hydraulic_chamber"
    nodes = ["n2"]
    ch_sp = "cylinder"
    d_in = 0.03
    length = 0.2
    wall_type = "compliant"
    pr_r_coef = 3e-12
    time_const = 0.05
    k_sh = 1.3
    pressure = 1e5
    diameter_incr = 1e-7

    [[block.component]]
    name = "variable_orifice"
    type = "variable_area_hydraulic_orifice"
    nodes = ["n2", "n3"]
    C_d = 0.6
    min_area = 1e-10
    lam_spec = "reynolds"
    B_lam = 0.98
    Re_cr = 20.0

    [[block.component]]
    name = "piston_chamber"
    type = "hydraulic_piston_chamber"
    nodes = ["n3"]
    area = 4e-4
    init_pos = 0.1
    or = "negative"
    V_dead = 2e-5
    k_sh = 1.2
    pressure = 2e5

    [[block.component]]
    name = "tube"
    type = "hydraulic_resistive_tube"
    nodes = ["n3", "n4"]
    cs_type = "noncircular"
    d_in = 0.012
    area = 8e-5
    D_h = 9e-3
    s_factor = 70.0
    length = 2.0
    length_ad = 0.3
    roughness = 1e-5
    Re_lam = 1800.0
    Re_turb = 3500.0

    [[block.component]]
    name = "variable_chamber"
    type = "variable_hydraulic_chamber"
    nodes = ["n4"]
    V_dead = 3e-5
    k_sh = 1.5
    pressure = 1.5e5

    [[block.component]]
    name = "inertia"
    type = "fluid_inertia"
    nodes = ["n4", "n5"]
    area = 5e-5
    length = 1.5
    q = 1e-5

    [[block.component]]
    name = "resistance"
    type = "linear_hydraulic_resistance"
    nodes = ["n5", "ground"]
    resistance = 5e9

    [[block.component]]
    name = "flow_source"
    type = "hydraulic_flow_rate_source"
    nodes = ["ground", "n4"]
    source_type = "constant"
    commanded_flow_rate = 2e-6

    [[block.component]]
    name = "mass_source"
    type = "hydraulic_mass_flow_rate_source"
    nodes = ["n5", "ground"]
    source_type = "constant"
    commanded_mass_flow = 1e-3

    [[block.component]]
    name = "pressure_sensor"
    type = "hydraulic_pressure_sensor"
    nodes = ["n2", "n4"]

    [[block.component]]
    name = "cap"
    type = "hydraulic_cap"
    nodes = ["n2"]

    [[connection]]
    from = "u1:1"
    to = "net:1"

    [[connection]]
    from = "u2:1"
    to = "net:2"

    [[connection]]
    from = "u3:1"
    to = "net:3"

    [[connection]]
    from = "u4:1"
    to = "net:4"
    """

# HYDRAULIC_ALL_KEYS_CASE와 같은 망을 API로 만든다.
function hydraulic_all_keys_system()
    network = PhysicalNetwork()
    fluid = CustomHydraulicFluid(; density_kg_m3=880, kinematic_viscosity_m2_s=1.5e-5, bulk_modulus_Pa=1e9,
        air_fraction=0.008)
    add_component!(network, "fluid", fluid, "n1")
    add_component!(network, "pressure_source", HydraulicPressureSource(; source_type=:controlled), "ground", "n0")
    add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n0", "n1")
    orifice = ConstantAreaHydraulicOrifice(; area_m2=3e-6, discharge_coefficient=0.65, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.99, critical_reynolds=15)
    add_component!(network, "orifice", orifice, "n1", "n2")
    chamber = ConstantVolumeHydraulicChamber(; chamber_specification=:cylinder, diameter_m=0.03, length_m=0.2,
        wall_type=:compliant, pressure_diameter_coefficient_m_Pa=3e-12, time_constant_s=0.05, specific_heat_ratio=1.3,
        initial_pressure_Pa=1e5, initial_diameter_increase_m=1e-7)
    add_component!(network, "chamber", chamber, "n2")
    variable_orifice = VariableAreaHydraulicOrifice(; discharge_coefficient=0.6, minimum_area_m2=1e-10,
        laminar_spec=:reynolds, laminar_pressure_ratio=0.98, critical_reynolds=20)
    add_component!(network, "variable_orifice", variable_orifice, "n2", "n3")
    piston_chamber = HydraulicPistonChamber(; piston_area_m2=4e-4, initial_position_m=0.1, orientation=:negative,
        dead_volume_m3=2e-5, specific_heat_ratio=1.2, initial_pressure_Pa=2e5)
    add_component!(network, "piston_chamber", piston_chamber, "n3")
    tube = HydraulicResistiveTube(; cross_section=:noncircular, diameter_m=0.012, area_m2=8e-5,
        hydraulic_diameter_m=9e-3, shape_factor=70, length_m=2, added_length_m=0.3, roughness_m=1e-5,
        laminar_reynolds=1800, turbulent_reynolds=3500)
    add_component!(network, "tube", tube, "n3", "n4")
    variable_chamber = VariableHydraulicChamber(; dead_volume_m3=3e-5, specific_heat_ratio=1.5, initial_pressure_Pa=1.5e5)
    add_component!(network, "variable_chamber", variable_chamber, "n4")
    add_component!(network, "inertia", FluidInertia(; area_m2=5e-5, length_m=1.5, initial_flow_rate_m3_s=1e-5), "n4", "n5")
    add_component!(network, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=5e9), "n5", "ground")
    flow_source = HydraulicFlowRateSource(; source_type=:constant, flow_rate_m3_s=2e-6)
    add_component!(network, "flow_source", flow_source, "ground", "n4")
    mass_source = HydraulicMassFlowRateSource(; source_type=:constant, mass_flow_kg_s=1e-3)
    add_component!(network, "mass_source", mass_source, "n5", "ground")
    add_component!(network, "pressure_sensor", HydraulicPressureSensor(), "n2", "n4")
    add_component!(network, "cap", HydraulicCap(), "n2")
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude=1e6, bias=3e6, frequency_Hz=10.0, phase_rad=0.0))
    add_block!(system, "u2", SineWave(; amplitude=1e-6, bias=2e-6, frequency_Hz=10.0, phase_rad=0.0))
    add_block!(system, "u3", SineWave(; amplitude=0.02, bias=0.0, frequency_Hz=10.0, phase_rad=0.0))
    add_block!(system, "u4", SineWave(; amplitude=1e-5, bias=2e-5, frequency_Hz=10.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    for k in 1:4
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

function hydraulic_h3_case_text(components)
    return """
    [case]
    name = "hydraulic_h3"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 1.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 2e-3
    bias = 0.0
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

@testset "유압 (Hydraulic)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError HydraulicFluid(; density_kg_m3=0)
        @test_throws ArgumentError HydraulicFluid(; air_fraction=1)
        @test_throws ArgumentError CustomHydraulicFluid(; kinematic_viscosity_m2_s=-1)
        @test_throws ArgumentError ConstantAreaHydraulicOrifice(; area_m2=0)
        @test_throws ArgumentError ConstantAreaHydraulicOrifice(; laminar_spec=:ratio)
        @test_throws ArgumentError ConstantAreaHydraulicOrifice(; laminar_pressure_ratio=1)
        @test_throws ArgumentError ConstantAreaHydraulicOrifice(; laminar_spec=:reynolds, critical_reynolds=0)
        @test_throws ArgumentError VariableAreaHydraulicOrifice(; minimum_area_m2=-1)
        @test_throws ArgumentError LinearHydraulicResistance(; resistance_Pa_s_m3=-1)
        @test_throws ArgumentError FluidInertia(; area_m2=0)
        @test_throws ArgumentError FluidInertia(; length_m=0)
        @test_throws ArgumentError HydraulicResistiveTube(; cross_section=:square)
        @test_throws ArgumentError HydraulicResistiveTube(; added_length_m=-1)
        @test_throws ArgumentError HydraulicResistiveTube(; roughness_m=-1)
        @test_throws ArgumentError HydraulicResistiveTube(; turbulent_reynolds=1000)
        @test_throws ArgumentError ConstantVolumeHydraulicChamber(; chamber_specification=:sphere)
        @test_throws ArgumentError ConstantVolumeHydraulicChamber(; wall_type=:soft)
        @test_throws ArgumentError ConstantVolumeHydraulicChamber(; volume_m3=0)
        @test_throws ArgumentError ConstantVolumeHydraulicChamber(; specific_heat_ratio=0.9)
        @test_throws ArgumentError ConstantVolumeHydraulicChamber(; chamber_specification=:cylinder, wall_type=:compliant,
            time_constant_s=0)
        @test_throws ArgumentError VariableHydraulicChamber(; specific_heat_ratio=2)
        @test_throws ArgumentError HydraulicPistonChamber(; initial_position_m=-0.1)
        @test_throws ArgumentError HydraulicPistonChamber(; orientation=:up)
        @test_throws ArgumentError HydraulicPressureSource(; source_type=:fixed)
        @test_throws ArgumentError HydraulicFlowRateSource(; flow_rate_m3_s=NaN)
        @test_throws ArgumentError HydraulicMassFlowRateSource(; source_type="constant")
        # 쓰지 않는 방식의 매개변수는 검사하지 않는다 (Simscape와 같다).
        @test ConstantAreaHydraulicOrifice(; critical_reynolds=0) isa Component
        @test ConstantVolumeHydraulicChamber(; wall_type=:compliant, time_constant_s=0) isa Component
        # 고정 체적실은 k < 2 제한이 없다 (Simscape Constant Volume Hydraulic Chamber와 같다).
        @test ConstantVolumeHydraulicChamber(; specific_heat_ratio=3) isa Component
    end

    @testset "2. 체적 탄성 계수와 조임 유량의 식" begin
        fluid = HydraulicFluid(; air_fraction=0.01)
        pressure_Pa = 1e6
        absolute_Pa = pressure_Pa + 101325
        air_ratio = (101325 / absolute_Pa)^(1 / 1.4)
        expected = 0.8e9 * (1 + 0.01 * air_ratio) / (1 + 0.01 * air_ratio * 0.8e9 / (1.4 * absolute_Pa))
        @test NuriNetwork.hydraulic_bulk_modulus(fluid, pressure_Pa, 1.4) ≈ expected rtol = 1e-14
        # 갇힌 공기가 없으면 β_inst = β다.
        @test NuriNetwork.hydraulic_bulk_modulus(HydraulicFluid(; air_fraction=0), 1e5, 1.4) == 0.8e9

        # 압력 비 방식: p_cr = (p_A + p_B + 2 p_atm)/2 (1 − B_lam).
        drop_Pa = 2e5
        network = hydraulic_element_network(ConstantAreaHydraulicOrifice(; area_m2=1e-5))
        outputs = hydraulic_outputs(network, drop_Pa).outputs["net"][:, end]
        critical_Pa = (drop_Pa + 2 * 101325) / 2 * (1 - 0.999)
        expected_flow = expected_orifice_flow(HydraulicFluid(), 1e-5, drop_Pa, critical_Pa)
        @test outputs[1] ≈ expected_flow rtol = 1e-12
        @test outputs[2] ≈ DEFAULT_H_DENSITY * expected_flow rtol = 1e-12

        # Reynolds 방식과 사용자 유체: p_cr = π/4 (Re_cr ν / C_d)² ρ / (2 S). 작은 Δp에서 층류에 가깝다.
        custom = CustomHydraulicFluid(; density_kg_m3=900, kinematic_viscosity_m2_s=4e-5)
        network = hydraulic_element_network(ConstantAreaHydraulicOrifice(; area_m2=1e-6, laminar_spec=:reynolds); fluid=custom)
        drop_Pa = 50.0
        outputs = hydraulic_outputs(network, drop_Pa).outputs["net"][:, end]
        custom_fluid = HydraulicFluid(; density_kg_m3=900, kinematic_viscosity_m2_s=4e-5)
        critical_Pa = π / 4 * (12 * 4e-5 / 0.7)^2 * 900 / (2 * 1e-6)
        @test outputs[1] ≈ expected_orifice_flow(custom_fluid, 1e-6, drop_Pa, critical_Pa) rtol = 1e-12
        @test outputs[2] ≈ 900 * outputs[1] rtol = 1e-14
    end

    @testset "3. 저항, 관, 질량 유량 원천, 연결의 닫힌 식" begin
        # 선형 저항: q = Δp / R.
        network = hydraulic_element_network(LinearHydraulicResistance(; resistance_Pa_s_m3=4e9))
        outputs = hydraulic_outputs(network, 3e5).outputs["net"][:, end]
        @test outputs[1] ≈ 3e5 / 4e9 rtol = 1e-13

        # 층류 관 (Re < 2000): Δp = 64 ν (L + L_add) ρ q / (2 d² A).
        network = hydraulic_element_network(HydraulicResistiveTube())
        drop_Pa = 1e3
        outputs = hydraulic_outputs(network, drop_Pa).outputs["net"][:, end]
        area_m2 = π * 0.01^2 / 4
        laminar_flow = drop_Pa * 2 * 0.01^2 * area_m2 / (64 * DEFAULT_H_VISCOSITY * 6 * DEFAULT_H_DENSITY)
        @test outputs[1] ≈ laminar_flow rtol = 1e-12
        # 같은 관에 반대 압력을 주면 유량의 부호만 바뀐다.
        reverse = hydraulic_outputs(network, -drop_Pa).outputs["net"][:, end]
        @test reverse[1] ≈ -laminar_flow rtol = 1e-12

        # 질량 유량 원천: q = ṁ/ρ. 선형 저항에 걸린 압력은 R ṁ / ρ다.
        network = PhysicalNetwork()
        add_component!(network, "mass_source", HydraulicMassFlowRateSource(), "ground", "n1")
        add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n1", "n2")
        add_component!(network, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=1e9), "n2", "ground")
        add_component!(network, "pressure_sensor", HydraulicPressureSensor(), "n1", "ground")
        outputs = hydraulic_outputs(network, 0.02).outputs["net"][:, end]
        @test outputs[1] ≈ 0.02 / DEFAULT_H_DENSITY rtol = 1e-13
        @test outputs[2] ≈ 0.02 rtol = 1e-13
        @test outputs[3] ≈ 1e9 * 0.02 / DEFAULT_H_DENSITY rtol = 1e-13

        # H-IL 연결: p_IL = p_H + p_atm. IL 층류 누설 ṁ = π d⁴ Δp / (128 ν_IL L)이 ρ_H q_H와 같다.
        network = PhysicalNetwork()
        add_component!(network, "pressure_source", HydraulicPressureSource(), "ground", "n1")
        add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n1", "n2")
        add_component!(network, "interface", InterfaceHIL(), "n2", "m1")
        add_component!(network, "leakage", LaminarLeakageIL(; diameter_m=1e-3, length_m=0.5), "m1", "m0")
        add_component!(network, "reservoir", ReservoirIL(), "m0")
        add_component!(network, "il_pressure_sensor", PressureSensorIL(; pressure_measure=:absolute), "m1")
        outputs = hydraulic_outputs(network, 4e5).outputs["net"][:, end]
        liquid = IsothermalLiquidFluid()
        leakage_kg_s = π * 1e-3^4 * 4e5 / (128 * liquid.kinematic_viscosity_m2_s * 0.5)
        @test outputs[2] ≈ leakage_kg_s rtol = 1e-12
        @test outputs[1] ≈ leakage_kg_s / DEFAULT_H_DENSITY rtol = 1e-12
        @test outputs[3] ≈ 4e5 + 101325 rtol = 1e-14
    end

    @testset "4. 체적실과 관성의 시간 해" begin
        # 공기 없는 고정 체적실에 일정 유량: p(t) = β q t / V.
        network = PhysicalNetwork()
        add_component!(network, "fluid", CustomHydraulicFluid(; air_fraction=0), "n1")
        add_component!(network, "flow_source", HydraulicFlowRateSource(), "ground", "n1")
        add_component!(network, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=2e-4), "n1")
        add_component!(network, "pressure_sensor", HydraulicPressureSensor(), "n1", "ground")
        result = hydraulic_outputs(network, 1e-6; t_end=0.1, n_steps=10)
        @test result.outputs["net"][1, :] ≈ 0.8e9 * 1e-6 .* result.t ./ 2e-4 rtol = 1e-10

        # 막힌 피스톤 체적실: 이 블록 식에는 dV/dt 항이 없으므로 피스톤이 움직여도 압력이 그대로다.
        network = PhysicalNetwork()
        chamber = HydraulicPistonChamber(; initial_position_m=0.1, initial_pressure_Pa=1e6)
        add_component!(network, "chamber", chamber, "n1")
        add_component!(network, "cap", HydraulicCap(), "n1")
        add_component!(network, "pressure_sensor", HydraulicPressureSensor(), "n1", "ground")
        result = hydraulic_outputs(network, 0.05; t_end=0.1, n_steps=10)
        @test all(result.outputs["net"][1, :] .== 1e6)

        # 유체 관성에 일정 압력차: q(t) = q₀ + Δp S t / (ρ L).
        network = hydraulic_element_network(FluidInertia(; area_m2=1e-4, length_m=2, initial_flow_rate_m3_s=1e-4))
        result = hydraulic_outputs(network, 1e5; t_end=0.1, n_steps=10)
        @test result.outputs["net"][1, :] ≈ 1e-4 .+ 1e5 * 1e-4 .* result.t ./ (DEFAULT_H_DENSITY * 2) rtol = 1e-10

        # 무한 저항: 압력차가 있어도 유량이 0이다.
        network = hydraulic_element_network(InfiniteHydraulicResistance())
        outputs = hydraulic_outputs(network, 1e6).outputs["net"][:, end]
        @test outputs[1] == 0
    end

    @testset "5. 한계 지점과 선택 사양의 닫힌 식" begin
        # 가변 조임: 입력 넓이가 S_min 이하이면 S = S_min이다. 압력 비 방식 p_cr를 쓴다.
        critical_Pa = (2e5 + 2 * 101325) / 2 * (1 - 0.999)
        for (commanded_area_m2, area_m2) in ((-1e-6, 1e-8), (1e-8, 1e-8), (5e-6, 5e-6))
            network = PhysicalNetwork()
            add_component!(network, "pressure_source", HydraulicPressureSource(; source_type=:constant, pressure_Pa=2e5),
                "ground", "n1")
            add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n1", "n2")
            add_component!(network, "orifice", VariableAreaHydraulicOrifice(; minimum_area_m2=1e-8), "n2", "ground")
            outputs = hydraulic_outputs(network, commanded_area_m2).outputs["net"][:, end]
            @test outputs[1] ≈ expected_orifice_flow(HydraulicFluid(), area_m2, 2e5, critical_Pa) rtol = 1e-12
        end

        # 비원형 관의 층류: Δp = s ν (L + L_add) ρ q / (2 D_h² A).
        tube = HydraulicResistiveTube(; cross_section=:noncircular, area_m2=4e-5, hydraulic_diameter_m=7e-3, shape_factor=70)
        network = hydraulic_element_network(tube)
        outputs = hydraulic_outputs(network, 1e3).outputs["net"][:, end]
        @test outputs[1] ≈ 1e3 * 2 * 7e-3^2 * 4e-5 / (70 * DEFAULT_H_VISCOSITY * 6 * DEFAULT_H_DENSITY) rtol = 1e-12

        # 공기 없는 유체에 일정 유량 q를 넣으면 p(t) = β q t / V다. 체적은 입력으로 정한다.
        # 입력이 없는 체적실이면 commanded = nothing이고, 유량 원천이 입력 u = 1e-6을 받는다.
        function charged_pressure(chamber, commanded)
            network = PhysicalNetwork()
            add_component!(network, "fluid", CustomHydraulicFluid(; air_fraction=0), "n1")
            flow_source = HydraulicFlowRateSource(; source_type=:constant, flow_rate_m3_s=1e-6)
            if commanded === nothing
                flow_source = HydraulicFlowRateSource()
                commanded = 1e-6
            end
            add_component!(network, "flow_source", flow_source, "ground", "n1")
            add_component!(network, "chamber", chamber, "n1")
            add_component!(network, "pressure_sensor", HydraulicPressureSensor(), "n1", "ground")
            result = hydraulic_outputs(network, commanded; t_end=0.1, n_steps=10)
            return result.t, result.outputs["net"][1, :]
        end
        # 가변 체적실: V = V_dead + u (u > 0), u ≤ 0이면 V_dead.
        for (commanded_m3, volume_m3) in ((-1e-4, 1e-4), (0.0, 1e-4), (3e-4, 4e-4))
            times_s, pressure_Pa = charged_pressure(VariableHydraulicChamber(), commanded_m3)
            @test pressure_Pa ≈ 0.8e9 * 1e-6 .* times_s ./ volume_m3 rtol = 1e-10
        end
        # 음 방향 피스톤: x = x₀ − u, V = max(V_dead + S x, V_dead).
        piston = HydraulicPistonChamber(; piston_area_m2=5e-4, initial_position_m=0.1, orientation=:negative,
            dead_volume_m3=1e-4)
        for (commanded_m, volume_m3) in ((0.04, 1e-4 + 5e-4 * 0.06), (0.3, 1e-4))
            times_s, pressure_Pa = charged_pressure(piston, commanded_m)
            @test pressure_Pa ≈ 0.8e9 * 1e-6 .* times_s ./ volume_m3 rtol = 1e-10
        end
        # 양 방향 피스톤: x = x₀ + u. 강체 벽 원통 체적실: V = π d² L / 4.
        times_s, pressure_Pa = charged_pressure(HydraulicPistonChamber(; initial_position_m=0.1), 0.05)
        @test pressure_Pa ≈ 0.8e9 * 1e-6 .* times_s ./ (1e-4 + 5e-4 * 0.15) rtol = 1e-10
        cylinder = ConstantVolumeHydraulicChamber(; chamber_specification=:cylinder, diameter_m=0.02, length_m=0.3)
        times_s, pressure_Pa = charged_pressure(cylinder, nothing)
        @test pressure_Pa ≈ 0.8e9 * 1e-6 .* times_s ./ (π * 0.02^2 / 4 * 0.3) rtol = 1e-10
    end

    @testset "6. 독립 기준해" begin
        for name in HYDRAULIC_MODELS
            system = build_hydraulic_system(name)
            reference = hydraulic_reference(name)
            limits = getproperty(HYDRAULIC_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_hydraulic(system, method_type, HYDRAULIC_END_S)
                @test hydraulic_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "hydraulic.toml")
        expected = simulate_hydraulic(build_hydraulic_system("H2"), DormandPrince, 1.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "hydraulic.toml")
            write(case_path, HYDRAULIC_H1_CASE)
            expected = simulate_hydraulic(build_hydraulic_system("H1"), BDF, 1.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            write(case_path, HYDRAULIC_ALL_KEYS_CASE)
            expected = simulate_hydraulic(hydraulic_all_keys_system(), BDF, 0.05; rtol=1e-6, atol=1e-9, n_steps=10)
            @test run_case(load_case(case_path)) == expected

            write(case_path, hydraulic_h3_case_text(HYDRAULIC_H3_COMPONENTS))
            expected = simulate_hydraulic(build_hydraulic_system("H3"), BDF, 1.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            invalid_volume = replace(HYDRAULIC_H3_COMPONENTS, "d_in = 0.02" => "d_in = 0.0")
            write(case_path, hydraulic_h3_case_text(invalid_volume))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_type = replace(HYDRAULIC_H3_COMPONENTS, "source_type = \"constant\"\ncommanded_pressure" =>
                "source_type = \"fixed\"\ncommanded_pressure")
            write(case_path, hydraulic_h3_case_text(invalid_type))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
