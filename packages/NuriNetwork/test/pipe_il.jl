# Pipe (IL)의 마찰 손실, 정상 유량, 물성 센서, 기준해 비교와 사례 설정을 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "pipe_il_fixtures.jl"))
using .PipeILFixtures

function simulate_pipe_il(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=PIPE_IL_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

# 지정 압력 저장조 두 개 사이에 관 하나를 두고 마지막 시각의 출력을 반환한다.
function pipe_il_final_outputs(pipe; inlet_Pa=4e5, outlet_Pa=1e5, t_end=0.01)
    network = PhysicalNetwork()
    add_component!(network, "inlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_Pa), "n0")
    add_component!(network, "sensor", FlowRateSensorIL(), "n0", "n1")
    add_component!(network, "pipe", pipe, "n1", "n2")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_Pa), "n2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate_pipe_il(system, BDF, t_end; n_steps=2)
    return result.outputs["net"][:, end]
end

const PIPE_IL_CASE_COMPONENTS = """
[[block.component]]
name = "reservoir"
type = "reservoir_il"
nodes = ["n0"]
pressure_spec = "specified"
reservoir_pressure = 5e5

[[block.component]]
name = "pressure_source"
type = "pressure_source_il"
nodes = ["n0", "n1"]

[[block.component]]
name = "flow_sensor"
type = "flow_rate_sensor_il"
nodes = ["n1", "n2"]

[[block.component]]
name = "compressible_pipe"
type = "pipe_il"
nodes = ["n2", "n3"]
length = 10.0
area = 1e-4
Dh = 0.0113
length_add = 1.0
roughness = 15e-6
p0 = 5e5

[[block.component]]
name = "rigid_pipe"
type = "pipe_il"
nodes = ["n3", "n4"]
length = 5.0
area = 2e-4
Dh = 0.016
length_add = 0.5
roughness = 5e-5
dynamic_compressibility = false

[[block.component]]
name = "outlet"
type = "reservoir_il"
nodes = ["n4"]
pressure_spec = "specified"
reservoir_pressure = 5e5

[[block.component]]
name = "properties_sensor"
type = "liquid_properties_sensor_il"
nodes = ["n3"]
bulk_modulus_measure = true
entrained_air_measure = true
dynamic_viscosity_measure = true
kinematic_viscosity_measure = true
"""

function pipe_il_case_text(components)
    return """
    [case]
    name = "pipe_il_p1"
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
    amplitude = 3e5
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

@testset "Pipe (IL)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError PipeIL(; length_m=0)
        @test_throws ArgumentError PipeIL(; area_m2=-1)
        @test_throws ArgumentError PipeIL(; hydraulic_diameter_m=0)
        @test_throws ArgumentError PipeIL(; added_length_m=-1)
        @test_throws ArgumentError PipeIL(; roughness_m=0)
        @test_throws ArgumentError PipeIL(; laminar_reynolds=0)
        @test_throws ArgumentError PipeIL(; turbulent_reynolds=2000)
        @test_throws ArgumentError PipeIL(; shape_factor=0)
        @test_throws ArgumentError PipeIL(; dynamic_compressibility=1)
        @test_throws ArgumentError PipeIL(; dynamic_compressibility=false, fluid_inertia=true)
        @test_throws ArgumentError PipeIL(; initial_pressure_Pa=0)
        @test_throws ArgumentError PipeIL(; initial_mass_flow_kg_s=NaN)
        @test_throws ArgumentError LiquidPropertiesSensorIL(; density=false)
        @test_throws ArgumentError LiquidPropertiesSensorIL(; bulk_modulus="true")
        # 압축성 관의 시작 압력은 망에서 물성을 받은 뒤 p_min과 비교한다.
        network = PhysicalNetwork()
        add_component!(network, "properties", IsothermalLiquidPropertiesIL(; minimum_pressure_Pa=1e3), "n0")
        add_component!(network, "reservoir", ReservoirIL(), "n0")
        add_component!(network, "pipe", PipeIL(; initial_pressure_Pa=500), "n0", "n1")
        add_component!(network, "outlet", ReservoirIL(), "n1")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "2. 마찰 손실" begin
        pipe = PipeIL(; area_m2=1e-4, hydraulic_diameter_m=0.0113)
        viscosity_m2_s = 1.0034e-6
        density_kg_m3 = 998.0
        length_m = 3.0
        # Re ≤ 2000: Δp = ṁ ν f_s L/(2 D_h² S).
        laminar_flow = 0.01
        laminar_Pa = laminar_flow * viscosity_m2_s * 64 * length_m / (2 * 0.0113^2 * 1e-4)
        @test NuriNetwork.pipe_friction_loss(pipe, laminar_flow, density_kg_m3, length_m)[1] ≈ laminar_Pa rtol = 1e-15
        # Re ≥ 4000: Δp = ṁ |ṁ| f L/(2 ρ D_h S²), Haaland f.
        turbulent_flow = -0.5
        reynolds = 0.5 * 0.0113 / (1e-4 * viscosity_m2_s * density_kg_m3)
        friction_factor = 1 / (-1.8 * log10(6.9 / reynolds + (15e-6 / 0.0113 / 3.7)^1.11))^2
        turbulent_Pa = -0.25 * friction_factor * length_m / (2 * density_kg_m3 * 0.0113 * 1e-8)
        @test NuriNetwork.pipe_friction_loss(pipe, turbulent_flow, density_kg_m3, length_m)[1] ≈ turbulent_Pa rtol = 1e-14
        # 해석 미분은 중심 차분과 맞고, 이음 경계에서 손실이 연속이다 (측정 2026-12-14: 최대 2.6e-10).
        for mass_flow_kg_s in (-2.0, -0.3, -0.02, -0.002, 1e-5, 0.012, 0.02, 0.03, 0.05, 3.0)
            loss_Pa, flow_slope, density_slope = NuriNetwork.pipe_friction_loss(pipe, mass_flow_kg_s, density_kg_m3, length_m)
            step = 1e-6 * abs(mass_flow_kg_s)
            plus = NuriNetwork.pipe_friction_loss(pipe, mass_flow_kg_s + step, density_kg_m3, length_m)[1]
            minus = NuriNetwork.pipe_friction_loss(pipe, mass_flow_kg_s - step, density_kg_m3, length_m)[1]
            @test flow_slope ≈ (plus - minus) / (2 * step) rtol = 1e-8
            plus = NuriNetwork.pipe_friction_loss(pipe, mass_flow_kg_s, density_kg_m3 + 1e-3, length_m)[1]
            minus = NuriNetwork.pipe_friction_loss(pipe, mass_flow_kg_s, density_kg_m3 - 1e-3, length_m)[1]
            @test density_slope ≈ (plus - minus) / 2e-3 rtol = 1e-8 atol = 1e-12 * abs(loss_Pa)
        end
        for reynolds_edge in (2000.0, 4000.0)
            edge_flow = reynolds_edge * 1e-4 * viscosity_m2_s * density_kg_m3 / 0.0113
            below = NuriNetwork.pipe_friction_loss(pipe, edge_flow * (1 - 1e-12), density_kg_m3, length_m)[1]
            above = NuriNetwork.pipe_friction_loss(pipe, edge_flow * (1 + 1e-12), density_kg_m3, length_m)[1]
            @test above ≈ below rtol = 1e-10
        end
    end

    @testset "3. 체적 탄성 계수와 물성 센서" begin
        # 공기가 없으면 상수 모델 β = β_L, 선형 모델 β = β_L + K (p − p_atm).
        pure = IsothermalLiquidFluid(; air_fraction=0)
        @test NuriNetwork.liquid_bulk_modulus(pure, 3e6) ≈ 2.1791e9 rtol = 1e-14
        linear = IsothermalLiquidFluid(; air_fraction=0, bulk_modulus_model=:linear)
        @test NuriNetwork.liquid_bulk_modulus(linear, 3e6) ≈ 2.1791e9 + 6 * (3e6 - 101325) rtol = 1e-14
        # 공기가 있으면 β = ρ/(dρ/dp)다.
        for fluid in (IsothermalLiquidFluid(), IsothermalLiquidFluid(; PIPE_IL_P2_FLUID...))
            for pressure_Pa in (5e4, 2e5, 1e6, 2.5e6)
                expected = NuriNetwork.liquid_density(fluid, pressure_Pa) / NuriNetwork.liquid_density_derivative(fluid, pressure_Pa)
                @test NuriNetwork.liquid_bulk_modulus(fluid, pressure_Pa) ≈ expected rtol = 1e-13
            end
        end
        # 물성 센서: 켠 출력만 (ρ, β, θ, μ, ν) 순서로 낸다. 관 대신 저항 없는 유량 센서를 둔다.
        fluid = IsothermalLiquidFluid(; PIPE_IL_P2_FLUID...)
        network = PhysicalNetwork()
        add_component!(network, "properties", IsothermalLiquidPropertiesIL(; PIPE_IL_P2_FLUID...), "n0")
        add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=6e5), "n0")
        sensor = LiquidPropertiesSensorIL(; density=false, entrained_air=true, dynamic_viscosity=true)
        add_component!(network, "sensor", sensor, "n0")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        outputs = simulate_pipe_il(system, BDF, 0.01; n_steps=2).outputs["net"][:, end]
        u = (6e5 - 101325) / (2e6 - 101325)
        @test length(outputs) == 2
        @test outputs[1] ≈ 1 - (3 * u^2 - 2 * u^3) rtol = 1e-14
        @test outputs[2] ≈ 4e-5 * NuriNetwork.liquid_density(fluid, 6e5) rtol = 1e-14
    end

    @testset "4. 정상 유량" begin
        fluid = IsothermalLiquidFluid()
        geometry = (length_m=10, area_m2=1e-4, hydraulic_diameter_m=0.0113, added_length_m=1)
        for (inlet_Pa, outlet_Pa) in ((4e5, 1e5), (1.0002e5, 1e5), (1e5, 2.5e5))
            # 압축성 없는 관: p_A − p_B = Δp(ṁ, ρ(p̄), L + L_add).
            rigid = PipeIL(; geometry..., dynamic_compressibility=false)
            mass_flow_kg_s = pipe_il_final_outputs(rigid; inlet_Pa, outlet_Pa)[1]
            mean_density = NuriNetwork.liquid_density(fluid, (inlet_Pa + outlet_Pa) / 2)
            loss_Pa = NuriNetwork.pipe_friction_loss(rigid, mass_flow_kg_s, mean_density, 11.0)[1]
            @test loss_Pa ≈ inlet_Pa - outlet_Pa rtol = 1e-10
            # 압축성 관의 정상 상태는 p_I = p̄이므로 같은 유량이다.
            compressible = PipeIL(; geometry..., initial_pressure_Pa=(inlet_Pa + outlet_Pa) / 2)
            @test pipe_il_final_outputs(compressible; inlet_Pa, outlet_Pa, t_end=0.5)[1] ≈ mass_flow_kg_s rtol = 1e-8
            inertia = PipeIL(; geometry..., fluid_inertia=true, initial_pressure_Pa=(inlet_Pa + outlet_Pa) / 2,
                initial_mass_flow_kg_s=mass_flow_kg_s)
            @test pipe_il_final_outputs(inertia; inlet_Pa, outlet_Pa, t_end=0.5)[1] ≈ mass_flow_kg_s rtol = 1e-8
        end
    end

    @testset "5. 독립 기준해" begin
        for name in PIPE_IL_MODELS
            system = build_pipe_il_system(name)
            reference = pipe_il_reference(name)
            limits = getproperty(PIPE_IL_REFERENCE_LIMITS, Symbol(name))
            t_end = getproperty(PIPE_IL_END_S, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_pipe_il(system, method_type, t_end)
                @test pipe_il_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "6. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "pipe_il.toml")
        expected = simulate_pipe_il(build_pipe_il_system("P2"), BDF, 2.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "pipe.toml")
            write(case_path, pipe_il_case_text(PIPE_IL_CASE_COMPONENTS))
            expected = simulate_pipe_il(build_pipe_il_system("P1"), BDF, 2.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            invalid_length = replace(PIPE_IL_CASE_COMPONENTS, "length = 5.0" => "length = 0.0")
            write(case_path, pipe_il_case_text(invalid_length))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_flag = replace(PIPE_IL_CASE_COMPONENTS, "dynamic_compressibility = false" => "dynamic_compressibility = 0")
            write(case_path, pipe_il_case_text(invalid_flag))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
