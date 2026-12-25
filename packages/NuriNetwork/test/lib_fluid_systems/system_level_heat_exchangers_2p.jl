# 작업 508e System-Level 2상 열교환기 (2P-2P, Condenser Evaporator 2P-TL, 2P-G, 2P-MA)의 시험:
# 포트·매개변수, 야코비안 (차분 비교), 명목점 맞춤 (정상 3구간 모델), 회로망 정상 상태, 케이스 파일.
using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Test

const TWO_PHASE_SYSTEM_LEVEL_FLUID = two_phase_predefined_fluid(:r134a)
const TWO_PHASE_SYSTEM_LEVEL_WATER = water_thermal_liquid_predefined()

# 부품 하나의 잔차와 야코비안. z = (절점 값, 내부 미지수), x = 상태.
function two_phase_system_level_residual(component, z, x)
    count = length(z)
    nodes = NuriNetwork.system_level_node_count(component)
    view = NuriNetwork.LocalView(collect(1:nodes), (nodes + 1):count, 1:length(x), 1:0,
        1:NuriNetwork.component_outputs(component), 1:0)
    residual = zeros(count)
    jacobian = zeros(count, count)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), 0)
    return residual, jacobian
end

function two_phase_system_level_mismatches(component, z, x)
    count = length(z)
    _, jacobian = two_phase_system_level_residual(component, z, x)
    difference_jacobian = zeros(count, count)
    for k in 1:count
        h = 1e-6 * max(abs(z[k]), 1e-3)
        residual_plus, _ = two_phase_system_level_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = two_phase_system_level_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-4 .* abs.(difference_jacobian) .+ 1e-5 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 2상 쪽 하나의 (절점 4개, 내부 6개, 상태 4개) 시험값: 압력 [Pa], 구간 내부 에너지 [J/kg] (혼합·과열 섞임).
function two_phase_side_values(flow, pressure, energies)
    drop = 300.0
    nodes = [pressure + drop, energies[1] + 5e3, pressure - drop, energies[3] - 5e3]
    internals = [flow, 4e5 * flow, energies[1] + 2e3, -flow, -3.5e5 * flow, energies[3] - 2e3]
    return nodes, internals, [pressure; collect(energies)]
end

function liquid_side_values(flow)
    pressure = 3.0e5
    nodes = [pressure + 300, 290.0, pressure - 300, 300.0]
    internals = [flow, 2.4e5 * flow, 291.0, -flow, -2.4e5 * flow, 299.0, 290.5, 299.5]
    return nodes, internals, [pressure, 292.0, 295.0, 298.0]
end

# 쪽 회로: 입구 저장조 → 유량원 → 블록 → 출구 저장조. 2상 저장조·유량원 면적은 블록 면적과 같다.
function add_two_phase_system_level_side!(network, side, area; mass_flow, pressure_Pa, enthalpy_J_kg)
    inlet_node = mass_flow > 0 ? "a$side" : "b$side"
    outlet_node = mass_flow > 0 ? "b$side" : "a$side"
    add_component!(network, "fluid$side", TwoPhaseFluidProperties2P(TWO_PHASE_SYSTEM_LEVEL_FLUID), "s$side")
    add_component!(network, "ra$side", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_Pa,
        energy_spec=:enthalpy, reservoir_enthalpy_J_kg=enthalpy_J_kg, area_m2=area), "s$side")
    add_component!(network, "src$side", FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=abs(mass_flow),
        power_spec=:none, area_A_m2=area, area_B_m2=area), "s$side", inlet_node)
    add_component!(network, "rb$side", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_Pa - 1000,
        energy_spec=:enthalpy, reservoir_enthalpy_J_kg=enthalpy_J_kg, area_m2=area), outlet_node)
    return nothing
end

@testset "508e. System-Level 2상 열교환기 (2P-2P, 2P-TL, 2P-G, 2P-MA)" begin
    @testset "1. 포트와 매개변수" begin
        exchanger = SystemLevelHeatExchanger2P2P()
        @test NuriNetwork.port_domains(exchanger) ==
              (NuriNetwork.TWO_PHASE_TWO_PORTS..., NuriNetwork.TWO_PHASE_TWO_PORTS...)
        @test NuriNetwork.component_states(exchanger) == 8
        @test NuriNetwork.component_internals(exchanger) == 15
        @test NuriNetwork.component_outputs(exchanger) == 2
        @test exchanger.side_1.volume_m3 == 0.001
        @test exchanger.side_1.fluid.nusselt_a_mixture == 0.05
        # 시작 상태는 명목 정상 해: 쪽 1 (응축)은 구간마다 u가 줄고, 쪽 2 (증발, 대향류 B → A)는 구간 3에서 1로 는다.
        energies_1 = exchanger.side_1.fluid.initial_energies_J_kg
        energies_2 = exchanger.side_2.fluid.initial_energies_J_kg
        @test energies_1[1] > energies_1[2] > energies_1[3]
        @test energies_2[3] < energies_2[2] < energies_2[1]
        condenser = SystemLevelCondenserEvaporator2PTL(; liquid=TWO_PHASE_SYSTEM_LEVEL_WATER)
        @test NuriNetwork.port_domains(condenser) == (NuriNetwork.TWO_PHASE_TWO_PORTS..., NuriNetwork.TL_TWO_PORTS...)
        @test NuriNetwork.port_parameter_group(condenser, 4) == 1
        @test NuriNetwork.port_parameter_group(condenser, 5) == 2
        @test_throws ArgumentError SystemLevelHeatExchanger2P2P(; a_2=0.03)
        @test_throws ArgumentError SystemLevelHeatExchanger2P2P(; inlet_spec_1=:density)
        @test_throws ArgumentError SystemLevelCondenserEvaporator2PTL(; a_liq_2=0.03)
    end

    @testset "2. 야코비안 (차분 비교)" begin
        exchanger = SystemLevelHeatExchanger2P2P()
        condenser = SystemLevelCondenserEvaporator2PTL(; liquid=TWO_PHASE_SYSTEM_LEVEL_WATER)
        walls = [290.0, 288.0, 285.0]
        for flows in ((1e-3, -8e-4), (-5e-4, 1.2e-3))
            nodes_1, internals_1, states_1 = two_phase_side_values(flows[1], 1e6, (405e3, 360e3, 330e3))
            nodes_2, internals_2, states_2 = two_phase_side_values(flows[2], 1e5, (320e3, 290e3, 250e3))
            z = [nodes_1; nodes_2; internals_1; internals_2; walls]
            @test isempty(two_phase_system_level_mismatches(exchanger, z, [states_1; states_2]))
            nodes_2, internals_2, states_2 = liquid_side_values(flows[2])
            z = [nodes_1; nodes_2; internals_1; internals_2; walls]
            @test isempty(two_phase_system_level_mismatches(condenser, z, [states_1; states_2]))
        end
    end

    @testset "3. 정상 3구간 모델: 맞춘 G로 명목 열" begin
        fluid = TWO_PHASE_SYSTEM_LEVEL_FLUID
        exchanger = SystemLevelHeatExchanger2P2P()
        pressures = (1e6 - 500, 1e5 - 500)
        energies = (NuriNetwork.system_level_2p_energy(fluid, 1e6, :enthalpy, 440e3),
            NuriNetwork.system_level_2p_energy(fluid, 1e5, :enthalpy, 230e3))
        inlets = ntuple(index -> (energies[index],
            NuriNetwork.system_level_2p_temperature(fluid, energies[index], pressures[index])), 2)
        heat, unknowns = NuriNetwork.system_level_moist_steady_solution((exchanger.side_1, exchanger.side_2),
            (1e-3, 1e-3), inlets, pressures, ([1, 2, 3], [3, 2, 1]))
        @test heat ≈ -100 rtol = 1e-3
        # 에너지 보존: 쪽 1 출구 엔탈피 = 입구 − Q/ṁ.
        outlet_h = NuriNetwork.system_level_2p_enthalpy(fluid, unknowns[3], pressures[1])
        @test 1e-3 * (outlet_h - 440e3) ≈ heat rtol = 1e-3
        # 명목 출구 상태로 주면 Q = ṁ (h_in − h_out) = 0.19 kW에 맞춘다.
        by_outlet = SystemLevelHeatExchanger2P2P(; outlet_spec_1=:enthalpy, h_out_nominal_1_J_kg=250e3)
        @test by_outlet.side_1.geometry_factor > exchanger.side_1.geometry_factor
    end

    @testset "4. 회로망 정상 상태 = 명목 열 (작은 포트, 역류 섞임 없음)" begin
        area = 1e-5
        exchanger = SystemLevelHeatExchanger2P2P(; area_A1_m2=area, area_B1_m2=area, area_A2_m2=area, area_B2_m2=area)
        network = PhysicalNetwork()
        add_two_phase_system_level_side!(network, 1, area; mass_flow=1e-3, pressure_Pa=1e6, enthalpy_J_kg=440e3)
        add_two_phase_system_level_side!(network, 2, area; mass_flow=-1e-3, pressure_Pa=1e5, enthalpy_J_kg=230e3)
        add_component!(network, "hx", exchanger, "a1", "b1", "a2", "b2")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, BDF(; relative_tolerance=1e-7, absolute_tolerance=1e-8); t_end=600.0, n_steps=4)
        heats = result.outputs["net"][:, end]
        # Simscape 같은 회로: −99.963 W (benchmarks/data/simscape_lib_fluid_systems_508e_sl_2p2p_smallport.csv).
        @test heats[1] ≈ -100 rtol = 1e-3
        @test heats[1] + heats[2] ≈ 0 atol = 1e-6
    end

    @testset "4b. 기본 포트 (0.01 m²): 역류 섞임이 줄인 열량이 Simscape와 같다" begin
        # 기록: benchmarks/data/simscape_lib_fluid_systems_508e_sl_{2p2p,2ptl}.csv의 명목 행과 쪽 1 유량 0.1배 행.
        for (flow, reference) in ((1e-3, -56.624), (1e-4, -41.344))
            network = PhysicalNetwork()
            add_two_phase_system_level_side!(network, 1, 100.0; mass_flow=flow, pressure_Pa=1e6, enthalpy_J_kg=440e3)
            add_two_phase_system_level_side!(network, 2, 100.0; mass_flow=-1e-3, pressure_Pa=1e5, enthalpy_J_kg=230e3)
            add_component!(network, "hx", SystemLevelHeatExchanger2P2P(), "a1", "b1", "a2", "b2")
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network))
            result = simulate(system, BDF(; relative_tolerance=1e-7, absolute_tolerance=1e-8); t_end=1500.0, n_steps=4)
            @test result.outputs["net"][1, end] ≈ reference rtol = 5e-3
        end
    end

    @testset "4c. 큰 명목 열: 처음 만나는 해로 맞춘다" begin
        # 구간 상태가 한 방향으로 변해야 한다 (가짜 해에서는 마지막 구간이 다시 데워진다).
        condenser = SystemLevelCondenserEvaporator2PTL(; liquid=TWO_PHASE_SYSTEM_LEVEL_WATER, heat_nominal_W=200)
        energies = condenser.side_1.fluid.initial_energies_J_kg
        @test energies[1] > energies[2] > energies[3]
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "system_level_heat_exchanger_2p_2p", "inlet_spec_2" => "quality", "x_in_nominal_2" => 0.2))
        @test component isa SystemLevelHeatExchanger
        @test component.side_2 isa NuriNetwork.SystemLevelSide2P
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "system_level_condenser_evaporator_2p_tl", "mdot_nominal_2_kg_s" => 0.2))
        @test component.side_2.nominal_mass_flow_kg_s == 0.2
    end

    @testset "6. Condenser Evaporator 2P-G, 2P-MA: 포트, 명목 맞춤, 케이스 파일" begin
        gas = SystemLevelCondenserEvaporator2PG()
        @test NuriNetwork.port_domains(gas) == (NuriNetwork.TWO_PHASE_TWO_PORTS..., NuriNetwork.GAS_TWO_PORTS...)
        @test gas.side_2.volume_m3 == 0.1
        moist = SystemLevelCondenserEvaporator2PMA()
        @test NuriNetwork.port_domains(moist) ==
              (NuriNetwork.TWO_PHASE_TWO_PORTS..., NuriNetwork.MOIST_AIR_TWO_PORTS...)
        # 출력: Q₁, Q₂, 습공기 쪽 응결 W₂.
        @test NuriNetwork.component_outputs(moist) == 3
        @test_throws ArgumentError SystemLevelCondenserEvaporator2PG(; RH_in_nominal_2=0.5)
        # 맞춘 G로 정상 3구간 모델이 명목 열 100 W를 낸다 (공기 쪽은 B2 → A2 대향류).
        fluid = TWO_PHASE_SYSTEM_LEVEL_FLUID
        energy = NuriNetwork.system_level_2p_energy(fluid, 1e6, :enthalpy, 440e3)
        inlet_1 = (energy, NuriNetwork.system_level_2p_temperature(fluid, energy, 1e6 - 500))
        for (exchanger, inlet_2) in ((gas, (293.15, 0.0)), (moist, (293.15, NuriNetwork.moist_air_specific_humidity(
                moist.side_2.fluid.air, 101325.0, 293.15, :relative_humidity, 0.5))))
            heat, _ = NuriNetwork.system_level_moist_steady_solution((exchanger.side_1, exchanger.side_2),
                (1e-3, 0.1), (inlet_1, inlet_2), (1e6 - 500, 101325.0 - 500), ([1, 2, 3], [3, 2, 1]))
            @test heat ≈ -100 rtol = 1e-3
        end
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "system_level_condenser_evaporator_2p_ma", "RH_in_nominal_2" => 0.7))
        @test component.side_2 isa NuriNetwork.SystemLevelSideMA
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "system_level_condenser_evaporator_2p_g", "T_in_nominal_2_K" => 300.0))
        @test component.side_2 isa NuriNetwork.SystemLevelSideG
    end
end
