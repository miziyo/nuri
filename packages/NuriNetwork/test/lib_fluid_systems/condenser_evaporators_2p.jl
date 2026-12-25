# 작업 508e Condenser Evaporator (2P-G, TL-2P, 2P-MA), Plate Condenser Evaporator (TL-2P)의 시험:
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
        # Simscape 기록 (508e_ce_tl2p의 evap_nominal, TL_across_tube_bank 행)의 상태에서 열.
        record = NuriNetwork.ce_2p_heat(component, 0.1, 244781.698051, 299000.016738, 259706.111985, 0.5, 293.149985576,
            292.354874622, 100325.072821)
        @test record.heat_W ≈ -1665.52940401 rtol = 1e-4
        bank = ce_tl2p_component(; liquid=(; flow_geometry=:bank))
        record = NuriNetwork.ce_2p_heat(bank, 0.1, 417015.359955, 999000.017057, 408486.428528, 0.5, 293.149985461,
            293.592991736, 100325.0008)
        @test record.heat_W ≈ 978.844886965 rtol = 1e-3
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

function ce_2pma_component(; keywords...)
    component = CondenserEvaporator2PMA(; keywords...)
    air = NuriNetwork.DEFAULT_MOIST_AIR
    return NuriNetwork.with_domain_parameters(component, (CE_R134A, CE_R134A, CE_R134A, CE_R134A, air, air, air, air,
        air, air))
end

# 시험점 (2P-MA): 2상 ṁ_1, 공기 ṁ_2 (A → B), 2상 압력·내부 에너지, 공기 온도·습도.
# z = (절점 10개, 2상 인터페이스 내부 5개, T_H, 공기 포트 내부 6개, Q), x = (2상 3개, 공기 3개).
function ce_2pma_point(flow_1, flow_2, pressure_Pa, energy_J_kg, air_K, humidity)
    air_pressure = 101325.0
    nodes = [pressure_Pa + 50, energy_J_kg + 2e3, pressure_Pa - 50, energy_J_kg - 2e3,
        air_pressure + 2, air_K - 1, humidity, air_pressure - 2, air_K + 1, humidity * 0.99]
    side_internals = [flow_1, 4e5 * flow_1, -flow_1, -4e5 * flow_1, -300.0]
    air_internals = [flow_2, 3e4 * flow_2, humidity * flow_2, -flow_2, -3e4 * flow_2, -humidity * flow_2]
    z = [nodes; side_internals; air_K + 10; air_internals; 300.0]
    unorm = first(NuriNetwork.two_phase_normalized_energy(CE_R134A, energy_J_kg, pressure_Pa))
    density = 1 / NuriNetwork.two_phase_specific_volume(CE_R134A, unorm, pressure_Pa)
    x = [pressure_Pa, energy_J_kg, density, air_pressure, air_K + 0.5, humidity * 0.995]
    return z, x
end

function ce_2pma_residual(component, z, x)
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:10), 11:N, 1:6, 1:0, 1:6, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), 0)
    return residual, jacobian
end

function ce_2pma_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = ce_2pma_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(abs(z[k]), 1e-3)
        residual_plus, _ = ce_2pma_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = ce_2pma_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-4 .* abs.(difference_jacobian) .+ 1e-5 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 쪽 회로 (2P-MA): 공기는 B2로 들어간다 (Simscape 기록 회로와 같다).
function ce_2pma_network_outputs(component; flow_1, flow_2, pressure_Pa, enthalpy_J_kg, air_K, relative_humidity)
    network = PhysicalNetwork()
    add_component!(network, "fluid", TwoPhaseFluidProperties2P(CE_R134A), "s1")
    reservoir_2p(pressure) = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure, area_m2=100,
        energy_spec=:enthalpy, reservoir_enthalpy_J_kg=enthalpy_J_kg)
    add_component!(network, "ra1", reservoir_2p(pressure_Pa), "s1")
    add_component!(network, "src1", FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=flow_1,
        power_spec=:none, area_A_m2=100, area_B_m2=100), "s1", "a1")
    add_component!(network, "rb1", reservoir_2p(pressure_Pa - 1000), "b1")
    reservoir_ma(pressure) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
        temperature_spec=:specified, reservoir_temperature_K=air_K, humidity_spec=:relative_humidity,
        humidity_value=relative_humidity, area_m2=100)
    add_component!(network, "air", MoistAirPropertiesMA(), "s2")
    add_component!(network, "rb2", reservoir_ma(101325.0), "b2")
    add_component!(network, "src2", FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=flow_2,
        area_A_m2=100, area_B_m2=100), "a2", "s2")
    add_component!(network, "ra2", reservoir_ma(100325.0), "s2")
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    block = NetworkBlock(network)
    initial_energy = NuriNetwork.initial_states(component)[2]
    for node in ("s1#U", "a1#U", "b1#U")
        block.initial_algebraic[network.nodes[node]] = initial_energy
    end
    system = BlockSystem()
    add_block!(system, "net", block)
    result = simulate(system, BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-8); t_end=1000.0, n_steps=4)
    return result.outputs["net"][:, end]
end

@testset "508e. Condenser Evaporator (2P-MA)" begin
    @testset "1. 매개변수와 포트" begin
        component = CondenserEvaporator2PMA()
        @test NuriNetwork.component_internals(component) == 13
        @test NuriNetwork.component_states(component) == 6
        @test NuriNetwork.component_outputs(component) == 6
        @test component.air_geometry.kind === :bank
        @test component.cross_flow_arrangement === :unmixed_mixed
        @test length(NuriNetwork.initial_internals(component)) == 13
        @test length(NuriNetwork.initial_states(ce_2pma_component())) == 6
        @test_throws ArgumentError CondenserEvaporator2PMA(; two_phase=(; flow_geometry=:bank))
        @test_throws ArgumentError CondenserEvaporator2PMA(; condensation_time_constant_s=0)
    end

    @testset "2. 열 계산: 건조 응축, 습윤 증발" begin
        component = ce_2pma_component()
        x_w = 0.0072
        condensing = NuriNetwork.ce_2pma_heat(component, 0.1, 417e3, 1e6, 410e3, -0.5, 292.3, x_w, 293.8, x_w,
            101325.0)
        @test condensing.heat_W > 0
        @test !condensing.wet
        @test condensing.condensation_kg_s == 0
        # 0.3 MPa 2상 (273.7 K)이 습한 공기를 식히면 습윤이고 벽에 물이 맺힌다.
        evaporating = NuriNetwork.ce_2pma_heat(component, 0.1, 245e3, 0.3e6, 254e3, -0.5, 292.3, 0.012, 290.6,
            0.0118, 101325.0)
        @test evaporating.heat_W < 0
        @test evaporating.wet
        @test evaporating.condensation_kg_s > 0
        # 마른 공기는 젖지 않는다.
        dry = NuriNetwork.ce_2pma_heat(component, 0.1, 245e3, 0.3e6, 254e3, -0.5, 292.3, 0.0, 290.6, 0.0, 101325.0)
        @test dry.condensation_kg_s == 0
        @test abs(dry.heat_W) < abs(evaporating.heat_W)
    end

    @testset "3. 야코비안 (차분 비교)" begin
        component = ce_2pma_component()
        for (flow_1, flow_2, pressure, energy, air_K, humidity) in ((0.1, 0.5, 1e6, 417e3, 293.15, 0.007),
                (-0.1, -0.5, 1e6, 417e3, 293.15, 0.007), (0.1, -0.5, 0.3e6, 250e3, 293.15, 0.012))
            z, x = ce_2pma_point(flow_1, flow_2, pressure, energy, air_K, humidity)
            @test isempty(ce_2pma_jacobian_mismatches(component, z, x))
        end
    end

    @testset "4. 회로망 정상 상태: 에너지 보존, 응결" begin
        condensing = ce_2pma_network_outputs(ce_2pma_component(; energy_spec=:enthalpy, initial_pressure_Pa=1e6,
            initial_enthalpy_J_kg=440e3); flow_1=0.1, flow_2=0.5, pressure_Pa=1e6, enthalpy_J_kg=440e3,
            air_K=293.15, relative_humidity=0.5)
        @test condensing[1] + condensing[2] ≈ 0 atol = 1e-9
        @test condensing[2] > 0
        @test condensing[6] == 0
        evaporating = ce_2pma_network_outputs(ce_2pma_component(; energy_spec=:enthalpy, initial_pressure_Pa=0.3e6,
            initial_enthalpy_J_kg=250e3); flow_1=0.1, flow_2=0.5, pressure_Pa=0.3e6, enthalpy_J_kg=250e3,
            air_K=293.15, relative_humidity=0.9)
        @test evaporating[2] < 0
        @test evaporating[6] > 0
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "condenser_evaporator_2p_ma", "flow_arrangement" => "counter", "tp_tube_count" => 10,
            "ma_flow_geometry" => "tubes", "initial_humidity" => 0.3))
        @test component isa CondenserEvaporator2PMA
        @test component.flow_arrangement === :counter
        @test component.air_geometry.kind === :tubes
        @test component.initial_humidity == 0.3
        @test component.two_phase.flow.area_m2 ≈ 10 * π * 0.05^2 / 4
    end
end

function plate_ce_component(; keywords...)
    component = PlateCondenserEvaporatorTL2P(; keywords...)
    return NuriNetwork.with_domain_parameters(component, (CE_WATER, CE_WATER, CE_WATER, CE_WATER, CE_R134A,
        CE_R134A, CE_R134A, CE_R134A))
end

@testset "508e. Plate Condenser Evaporator (TL-2P)" begin
    @testset "1. 매개변수와 기하" begin
        component = PlateCondenserEvaporatorTL2P()
        @test component isa CondenserEvaporator2P
        @test component.flow_arrangement === :counter
        # 판 25장, 길이 1 m, 폭 0.5 m, φ = 1.17: A = φ N L W, D = 2b/φ, V = (N + 1)/2 b L W.
        @test NuriNetwork.heat_exchanger_geometry_area(component.two_phase.flow) ≈ 1.17 * 25 * 0.5
        @test component.two_phase.flow.hydraulic_diameter_m ≈ 2 * 5e-3 / 1.17
        @test component.two_phase.volume_m3 ≈ 13 * 5e-3 * 0.5
        @test NuriNetwork.two_phase_mixture_multiplier(component.two_phase.flow) ≈ 1.17
        @test_throws ArgumentError PlateCondenserEvaporatorTL2P(; flow_arrangement=:cross)
    end

    @testset "2. 영역 열: 대향류와 병행류, Simscape 기록" begin
        counter = plate_ce_component()
        parallel = plate_ce_component(; flow_arrangement=:parallel)
        arguments = (0.1, 417e3, 1e6, 230e3, 0.5, 293.15, 303.0, 101325.0)
        counter_heat = NuriNetwork.ce_2p_heat(counter, arguments...)
        parallel_heat = NuriNetwork.ce_2p_heat(parallel, arguments...)
        @test counter_heat.heat_W > parallel_heat.heat_W > 0
        @test sum(counter_heat.fractions) ≈ 1
        convection = NuriNetwork.ce_2p_convection(counter, 0.1, 417e3, 1e6, 230e3, 2090.0, 1.0, 1e-4, 293.15)
        @test sum(convection.zone_heats) ≈ convection.heat_W
        # 액, 2상, 증기 영역 열의 비는 입구에서 체적까지 엔탈피 변화의 비다 (바닥값 1 W/K만큼 다르다).
        enthalpy(u) = NuriNetwork.ce_2p_enthalpy(CE_R134A, u, 1e6)
        liquid_u, vapor_u = NuriNetwork.two_phase_saturation_energies(CE_R134A, 1e6)
        changes = [enthalpy(417e3) - enthalpy(vapor_u), enthalpy(vapor_u) - enthalpy(liquid_u),
            enthalpy(liquid_u) - enthalpy(230e3)]
        @test convection.zone_heats ./ convection.heat_W ≈ changes ./ sum(changes) rtol = 1e-2
        # 2상과 물의 온도 차 부호가 영역마다 다르면 대류 열은 0이다.
        blocked = NuriNetwork.ce_2p_convection(counter, 0.1, 417e3, 1e6, 230e3, 2090.0, 1.0, 1e-4, 320.0)
        @test blocked.heat_W == 0
        # Simscape 기록 (508e_plate_tl2p의 nominal, m2Px0.3 행)의 상태에서 열과 영역 길이.
        for (flow, inlet_u, pressure, volume_u, outlet_K, water_Pa, heat_W, fractions) in (
                (0.1, 417011.733355, 999001.235186, 227281.601666, 303.378504124, 100346.974147, 21387.8444547,
                    (0.58947598402, 0.292929879993, 0.117594135987)),
                (0.03, 417003.458172, 999000.170115, 228942.574518, 296.465840333, 100346.347241, 6933.57281413,
                    (0.832851630187, 0.108934634804, 0.0582137350089)))
            record = NuriNetwork.ce_2p_heat(counter, flow, inlet_u, pressure, volume_u, 0.5, 293.15, outlet_K, water_Pa)
            @test record.heat_W ≈ heat_W rtol = 6e-3
            @test maximum(abs.(record.fractions .- fractions)) <= 6e-3
        end
    end

    @testset "3. 야코비안 (차분 비교)" begin
        component = plate_ce_component()
        for (flow_1, flow_2, pressure, energy) in ((0.5, 0.1, 1e6, 417e3), (0.5, -0.1, 0.3e6, 250e3))
            z, x = ce_tl2p_point(flow_1, flow_2, pressure, energy, 293.15)
            @test isempty(ce_2pg_jacobian_mismatches(component, z, x))
        end
    end

    @testset "4. 회로망 정상 상태" begin
        condensing = ce_tl2p_network_outputs(plate_ce_component(; energy_spec=:enthalpy, initial_pressure_Pa=1e6,
            initial_enthalpy_J_kg=440e3); flow_1=0.5, flow_2=0.1, pressure_Pa=1e6, enthalpy_J_kg=440e3,
            water_K=293.15)
        @test condensing[1] + condensing[2] ≈ 0 atol = 1e-8
        @test condensing[1] > 1e4
        @test sum(condensing[3:5]) ≈ 1
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "plate_condenser_evaporator_tl_2p", "flow_arrangement" => "parallel", "plate_count" => 11,
            "tp_heat_spec" => "colburn", "tl_fouling_m2K_W" => 0.0))
        @test component isa PlateCondenserEvaporatorTL2P
        @test component.flow_arrangement === :parallel
        @test component.two_phase.flow.heat_spec === :colburn
        @test component.other.flow.fouling_m2K_W == 0
        @test component.two_phase.volume_m3 ≈ 6 * 5e-3 * 0.5
    end
end
