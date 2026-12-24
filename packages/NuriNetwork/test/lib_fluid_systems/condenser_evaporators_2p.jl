# 작업 508e Condenser Evaporator (2P-G, TL-2P)의 시험:
# 매개변수 검사, 열 계산 (부호, 영역, 배치), 야코비안 (차분 비교), 회로망 정상 상태, 케이스 파일.
# Simscape 기록 비교는 benchmarks/lib_fluid_systems/bench_condenser_evaporators_2p.jl.
using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Test

const CE_R134A = two_phase_predefined_fluid(:r134a)

function ce_2pg_component(; keywords...)
    component = CondenserEvaporator2PG(; keywords...)
    gas = NuriNetwork.DEFAULT_GAS
    return NuriNetwork.with_domain_parameters(component, (CE_R134A, CE_R134A, CE_R134A, CE_R134A, gas, gas, gas,
        gas))
end

# 부품 하나의 잔차와 야코비안. z = (절점 8개, 내부 14개), x = 상태 5개.
function ce_2pg_residual(component, z, x)
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:8), 9:N, 1:5, 1:0, 1:5, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), 0)
    return residual, jacobian
end

function ce_2pg_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = ce_2pg_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(abs(z[k]), 1e-3)
        residual_plus, _ = ce_2pg_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = ce_2pg_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-4 .* abs.(difference_jacobian) .+ 1e-5 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 시험점: 2상 ṁ_1, 기체 ṁ_2 (A → B), 2상 압력·내부 에너지, 기체 온도.
function ce_2pg_point(flow_1, flow_2, pressure_Pa, energy_J_kg, gas_K)
    gas_pressure = 101325.0
    nodes = [pressure_Pa + 50, energy_J_kg + 2e3, pressure_Pa - 50, energy_J_kg - 2e3,
        gas_pressure + 2, gas_K - 1, gas_pressure - 2, gas_K + 1]
    side_internals = [flow_1, 4e5 * flow_1, -flow_1, -4e5 * flow_1, -300.0]
    gas_internals = [flow_2, 3e5 * flow_2, gas_K - 0.5, -flow_2, -3e5 * flow_2, gas_K + 0.5, 300.0]
    z = [nodes; side_internals; gas_K + 10; gas_internals; gas_K]
    unorm = first(NuriNetwork.two_phase_normalized_energy(CE_R134A, energy_J_kg, pressure_Pa))
    density = 1 / NuriNetwork.two_phase_specific_volume(CE_R134A, unorm, pressure_Pa)
    x = [pressure_Pa, energy_J_kg, density, gas_pressure, gas_K + 0.5]
    return z, x
end

# 쪽 회로: 저장조 → 유량원 → 블록 → 저장조 (면적 100 m²).
function ce_2pg_network_outputs(component; flow_1, flow_2, pressure_Pa, enthalpy_J_kg, gas_K)
    network = PhysicalNetwork()
    add_component!(network, "fluid", TwoPhaseFluidProperties2P(CE_R134A), "s1")
    reservoir_2p(pressure) = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure, area_m2=100,
        energy_spec=:enthalpy, reservoir_enthalpy_J_kg=enthalpy_J_kg)
    add_component!(network, "ra1", reservoir_2p(pressure_Pa), "s1")
    add_component!(network, "src1", FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=flow_1,
        power_spec=:none, area_A_m2=100, area_B_m2=100), "s1", "a1")
    add_component!(network, "rb1", reservoir_2p(pressure_Pa - 1000), "b1")
    reservoir_g(pressure) = ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
        reservoir_temperature_K=gas_K, area_m2=100)
    add_component!(network, "ra2", reservoir_g(101325.0), "s2")
    add_component!(network, "src2", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=flow_2,
        area_A_m2=100, area_B_m2=100), "s2", "a2")
    add_component!(network, "rb2", reservoir_g(100325.0), "b2")
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-7, absolute_tolerance=1e-8); t_end=1000.0, n_steps=4)
    return result.outputs["net"][:, end]
end

@testset "508e. Condenser Evaporator (2P-G)" begin
    @testset "1. 매개변수와 포트" begin
        component = CondenserEvaporator2PG()
        @test NuriNetwork.component_internals(component) == 14
        @test NuriNetwork.component_states(component) == 5
        @test NuriNetwork.component_outputs(component) == 5
        @test component.two_phase.flow.area_m2 ≈ 25 * π * 0.05^2 / 4
        @test component.two_phase.volume_m3 ≈ 25 * π * 0.05^2 / 4
        @test_throws ArgumentError CondenserEvaporator2PG(; two_phase=(; flow_geometry=:bank))
        @test_throws ArgumentError CondenserEvaporator2PG(; flow_arrangement=:shell)
        @test_throws ArgumentError CondenserEvaporator2PG(; wall_resistance_K_W=-1)
        @test_throws ArgumentError CondenserEvaporator2PG(; mixture_coefficients=(0.0, 0.8, 0.33))
    end

    @testset "2. 열 계산: 부호, 영역, 배치" begin
        component = ce_2pg_component()
        # 1 MPa 과열 증기 (u = 417 kJ/kg)를 293 K 기체가 식힌다.
        vapor = NuriNetwork.ce_2p_heat(component, 0.1, 417e3, 1e6, 417e3, 0.5, 293.15, 293.15, 101325.0)
        @test vapor.heat_W > 0
        @test vapor.fractions == (0.0, 0.0, 1.0)
        # 포화 온도 근처 증기는 2상 영역으로 넘어간다 (영역 길이 비의 합은 1).
        mixed = NuriNetwork.ce_2p_heat(component, 0.05, 400e3, 1e6, 390e3, 0.5, 293.15, 293.15, 101325.0)
        @test mixed.fractions[2] > 0
        @test sum(mixed.fractions) ≈ 1
        # 0.3 MPa 2상을 293 K 기체가 데운다 (증발).
        evaporating = NuriNetwork.ce_2p_heat(component, 0.1, 250e3, 0.3e6, 250e3, 0.5, 293.15, 293.15, 101325.0)
        @test evaporating.heat_W < 0
        @test evaporating.fractions[2] > 0
        # 같은 온도면 열이 없다.
        temperature = NuriNetwork.ce_2p_temperature(CE_R134A, 417e3, 1e6)
        equal = NuriNetwork.ce_2p_heat(component, 0.1, 417e3, 1e6, 417e3, 0.5, temperature, temperature, 101325.0)
        @test abs(equal.heat_W) < 1e-9
        # 흐름이 없으면 두 체적 사이 전도만 남는다.
        still = NuriNetwork.ce_2p_heat(component, 0.0, 417e3, 1e6, 417e3, 0.0, 293.15, 293.15, 101325.0)
        @test 0 < still.heat_W < vapor.heat_W
        counter = NuriNetwork.ce_2p_heat(ce_2pg_component(; flow_arrangement=:counter), 0.1, 417e3, 1e6, 417e3,
            0.5, 293.15, 293.15, 101325.0)
        parallel = NuriNetwork.ce_2p_heat(ce_2pg_component(; flow_arrangement=:parallel), 0.1, 417e3, 1e6, 417e3,
            0.5, 293.15, 293.15, 101325.0)
        # 대향류가 가장 크다 (교차류 근사식은 작은 NTU에서 병행류보다 조금 작을 수 있다).
        @test counter.heat_W >= vapor.heat_W
        @test counter.heat_W >= parallel.heat_W
    end

    @testset "3. 야코비안 (차분 비교)" begin
        component = ce_2pg_component()
        for (flow_1, flow_2, pressure, energy) in ((0.1, 0.5, 1e6, 417e3), (-0.1, 0.5, 1e6, 417e3),
                (0.1, -0.4, 0.3e6, 250e3))
            z, x = ce_2pg_point(flow_1, flow_2, pressure, energy, 293.15)
            @test isempty(ce_2pg_jacobian_mismatches(component, z, x))
        end
    end

    @testset "4. 회로망 정상 상태: 에너지 보존, 열 방향" begin
        condensing = ce_2pg_network_outputs(ce_2pg_component(; energy_spec=:enthalpy, initial_pressure_Pa=1e6,
            initial_enthalpy_J_kg=440e3); flow_1=0.1, flow_2=0.5, pressure_Pa=1e6, enthalpy_J_kg=440e3,
            gas_K=293.15)
        @test condensing[1] + condensing[2] ≈ 0 atol = 1e-9
        @test condensing[2] > 0
        @test condensing[5] == 1
        evaporating = ce_2pg_network_outputs(ce_2pg_component(; energy_spec=:enthalpy, initial_pressure_Pa=0.3e6,
            initial_enthalpy_J_kg=250e3); flow_1=0.1, flow_2=0.5, pressure_Pa=0.3e6, enthalpy_J_kg=250e3,
            gas_K=293.15)
        @test evaporating[2] < 0
        @test evaporating[4] == 1
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "condenser_evaporator_2p_g", "flow_arrangement" => "counter", "tp_tube_count" => 10,
            "g_flow_geometry" => "bank", "tp_heat_spec" => "colburn", "wall_resistance_K_W" => 1e-3))
        @test component isa CondenserEvaporator2PG
        @test component.flow_arrangement === :counter
        @test component.other.flow.kind === :bank
        @test component.two_phase.flow.heat_spec === :colburn
        @test component.two_phase.flow.area_m2 ≈ 10 * π * 0.05^2 / 4
        @test component.wall_resistance_K_W == 1e-3
    end
end

const CE_WATER = water_thermal_liquid_predefined()

function ce_tl2p_component(; keywords...)
    component = CondenserEvaporatorTL2P(; keywords...)
    return NuriNetwork.with_domain_parameters(component, (CE_WATER, CE_WATER, CE_WATER, CE_WATER, CE_R134A,
        CE_R134A, CE_R134A, CE_R134A))
end

# 시험점 (TL-2P): 열액체 ṁ_1, 2상 ṁ_2 (A → B), 2상 압력·내부 에너지, 물 온도. 절점 순서는 쪽 1 (열액체) 먼저.
function ce_tl2p_point(flow_1, flow_2, pressure_Pa, energy_J_kg, water_K)
    water_pressure = 2.0e5
    nodes = [water_pressure + 50, water_K - 1, water_pressure - 50, water_K + 1,
        pressure_Pa + 50, energy_J_kg + 2e3, pressure_Pa - 50, energy_J_kg - 2e3]
    liquid_internals = [flow_1, 1e5 * flow_1, water_K - 0.5, -flow_1, -1e5 * flow_1, water_K + 0.5, 300.0]
    side_internals = [flow_2, 4e5 * flow_2, -flow_2, -4e5 * flow_2, -300.0]
    z = [nodes; liquid_internals; water_K; side_internals; water_K + 10]
    unorm = first(NuriNetwork.two_phase_normalized_energy(CE_R134A, energy_J_kg, pressure_Pa))
    density = 1 / NuriNetwork.two_phase_specific_volume(CE_R134A, unorm, pressure_Pa)
    x = [water_pressure, water_K + 0.5, pressure_Pa, energy_J_kg, density]
    return z, x
end

# 쪽 회로 (TL-2P): 열액체가 쪽 1이다.
function ce_tl2p_network_outputs(component; flow_1, flow_2, pressure_Pa, enthalpy_J_kg, water_K)
    network = PhysicalNetwork()
    add_component!(network, "water", ThermalLiquidSettingsTL(CE_WATER), "s1")
    reservoir_tl(pressure) = ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
        reservoir_temperature_K=water_K, area_m2=100)
    add_component!(network, "ra1", reservoir_tl(2.0e5), "s1")
    add_component!(network, "src1", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=flow_1, area_m2=100),
        "s1", "a1")
    add_component!(network, "rb1", reservoir_tl(2.0e5 - 100), "b1")
    add_component!(network, "fluid", TwoPhaseFluidProperties2P(CE_R134A), "s2")
    reservoir_2p(pressure) = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure, area_m2=100,
        energy_spec=:enthalpy, reservoir_enthalpy_J_kg=enthalpy_J_kg)
    add_component!(network, "ra2", reservoir_2p(pressure_Pa), "s2")
    add_component!(network, "src2", FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=flow_2,
        power_spec=:none, area_A_m2=100, area_B_m2=100), "s2", "a2")
    add_component!(network, "rb2", reservoir_2p(pressure_Pa - 1000), "b2")
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    block = NetworkBlock(network)
    initial_energy = NuriNetwork.initial_states(component)[4]
    for node in ("s2#U", "a2#U", "b2#U")
        block.initial_algebraic[network.nodes[node]] = initial_energy
    end
    system = BlockSystem()
    add_block!(system, "net", block)
    result = simulate(system, BDF(; relative_tolerance=1e-7, absolute_tolerance=1e-8); t_end=1000.0, n_steps=4)
    return result.outputs["net"][:, end]
end

@testset "508e. Condenser Evaporator (TL-2P)" begin
    @testset "1. 매개변수와 포트" begin
        component = CondenserEvaporatorTL2P()
        @test component isa CondenserEvaporator2P
        @test NuriNetwork.component_internals(component) == 14
        @test NuriNetwork.component_states(component) == 5
        domains = NuriNetwork.port_domains(component)
        @test domains[1] === domains[3]
        @test domains[5] === domains[7]
        @test domains[1] !== domains[5]
        @test length(NuriNetwork.initial_states(component)) == 5
        @test length(NuriNetwork.initial_internals(component)) == 14
        @test_throws ArgumentError CondenserEvaporatorTL2P(; two_phase=(; flow_geometry=:bank))
    end

    @testset "2. 열 계산: 2P-G와 같은 영역 걷기" begin
        component = ce_tl2p_component()
        vapor = NuriNetwork.ce_2p_heat(component, 0.1, 417e3, 1e6, 417e3, 0.5, 293.15, 293.15, 2e5)
        @test vapor.heat_W > 0
        @test vapor.fractions == (0.0, 0.0, 1.0)
        evaporating = NuriNetwork.ce_2p_heat(component, 0.1, 250e3, 0.3e6, 250e3, 0.5, 293.15, 293.15, 2e5)
        @test evaporating.heat_W < 0
        # 물 쪽 열전달이 기체보다 커서 같은 조건의 열이 더 크다.
        gas_side = NuriNetwork.ce_2p_heat(ce_2pg_component(), 0.1, 417e3, 1e6, 417e3, 0.5, 293.15, 293.15,
            101325.0)
        @test vapor.heat_W > gas_side.heat_W
    end

    @testset "3. 야코비안 (차분 비교)" begin
        component = ce_tl2p_component()
        for (flow_1, flow_2, pressure, energy) in ((0.5, 0.1, 1e6, 417e3), (-0.5, 0.1, 1e6, 417e3),
                (0.5, -0.1, 0.3e6, 250e3))
            z, x = ce_tl2p_point(flow_1, flow_2, pressure, energy, 293.15)
            @test isempty(ce_2pg_jacobian_mismatches(component, z, x))
        end
    end

    @testset "4. 회로망 정상 상태: 에너지 보존, 열 방향" begin
        condensing = ce_tl2p_network_outputs(ce_tl2p_component(; energy_spec=:enthalpy, initial_pressure_Pa=1e6,
            initial_enthalpy_J_kg=440e3); flow_1=0.5, flow_2=0.1, pressure_Pa=1e6, enthalpy_J_kg=440e3,
            water_K=293.15)
        @test condensing[1] + condensing[2] ≈ 0 atol = 1e-9
        @test condensing[1] > 0
        evaporating = ce_tl2p_network_outputs(ce_tl2p_component(; energy_spec=:enthalpy,
            initial_pressure_Pa=0.3e6, initial_enthalpy_J_kg=250e3); flow_1=0.5, flow_2=0.1, pressure_Pa=0.3e6,
            enthalpy_J_kg=250e3, water_K=293.15)
        @test evaporating[1] < 0
        @test evaporating[4] == 1
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "condenser_evaporator_tl_2p", "flow_arrangement" => "parallel", "tp_tube_count" => 10,
            "tl_flow_geometry" => "bank", "liquid_initial_temperature_K" => 300.0))
        @test component isa CondenserEvaporatorTL2P
        @test component.flow_arrangement === :parallel
        @test component.other.flow.kind === :bank
        @test component.other.initial_temperature_K == 300.0
        @test component.two_phase.flow.area_m2 ≈ 10 * π * 0.05^2 / 4
    end
end
