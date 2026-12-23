# 작업 508a 열교환기 (G-G, TL-TL, G-TL, G, TL)와 비소산 열교환기 (같은 5종)의 시험:
# 포트·매개변수, 야코비안, 507 부품 조립과의 일치, 따로 흐르는 두 열액체, 케이스 파일.
using NuriNetwork
using NuriSystem
using Test

# 조립 블록 하나의 잔차와 야코비안. z = (절점 값 n개, 내부 미지수), x = 상태, u = 입력.
function assembly_residual(component, z, x, u, nodes)
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:nodes), (nodes + 1):N, 1:length(x), 1:length(u), 1:2, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, u, 0.0), 0)
    return residual, jacobian
end

function assembly_jacobian_mismatches(component, z, x, u, nodes)
    N = length(z)
    _, jacobian = assembly_residual(component, z, x, u, nodes)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus, _ = assembly_residual(component, setindex!(copy(z), z[k] + h, k), x, u, nodes)
        residual_minus, _ = assembly_residual(component, setindex!(copy(z), z[k] - h, k), x, u, nodes)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    # 507 인터페이스 시험과 같은 허용: 나가는 온도 행의 차분 잡음 때문에 행 크기의 1e-6을 바닥으로 더한다.
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-6 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 쪽 하나의 (절점 4개, 내부 7개) 시험값. 흐름은 A로 들어와 B로 나간다.
function side_values(gas, flow, temperature_K)
    if gas
        nodes = [2.0e5 + 30, temperature_K, 2.0e5 - 25, 300.0]
        internals = [flow, 1e3 * flow, temperature_K - 1, -flow, -1e3 * flow, 301.0, -50.0]
        return nodes, internals, [2.0e5, 310.0]
    end
    nodes = [3.0e5 + 300, temperature_K, 3.0e5 - 250, 300.0]
    internals = [flow, 4e5 * flow, temperature_K - 1, -flow, -4e5 * flow, 301.0, -500.0]
    return nodes, internals, [3.0e5, 310.0]
end

# 저장조 A → 쪽 (A, B) → 유량원 (ṁ, B에서 밀어냄) → 저장조 B. 열액체는 쪽마다 물성 블록을 둔다.
function add_side_circuit!(network, tag, gas, fluid; pressure_A_Pa, temperature_A_K, pressure_B_Pa, mass_flow)
    if gas
        add_component!(network, "a$tag", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A_Pa,
            reservoir_temperature_K=temperature_A_K, area_m2=100), "a$tag")
        add_component!(network, "src$tag", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_A_m2=100, area_B_m2=100), "b$tag", "s$tag")
        add_component!(network, "b$tag", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B_Pa,
            reservoir_temperature_K=300, area_m2=100), "s$tag")
        return nothing
    end
    add_component!(network, "fluid$tag", ThermalLiquidSettingsTL(fluid), "a$tag")
    add_component!(network, "a$tag", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A_Pa,
        reservoir_temperature_K=temperature_A_K, area_m2=100), "a$tag")
    add_component!(network, "src$tag", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
        area_m2=100), "b$tag", "s$tag")
    add_component!(network, "b$tag", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B_Pa,
        reservoir_temperature_K=300, area_m2=100), "s$tag")
    return nothing
end

function solve_outputs(network, inputs)
    block = NetworkBlock(network)
    outputs = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(outputs, block, NuriSystem.initial_state(block), inputs, 0.0)
    return outputs
end

const SIDE_1 = (; pressure_A_Pa=2.0e5, temperature_A_K=360.0, pressure_B_Pa=1.9e5, mass_flow=0.2)
const SIDE_2 = (; pressure_A_Pa=2.0e5, temperature_A_K=290.0, pressure_B_Pa=1.9e5, mass_flow=0.3)

# 두 유체 조립 블록의 (Q1, Q2).
function two_fluid_outputs(component, gases, fluids)
    network = PhysicalNetwork()
    add_side_circuit!(network, "1", gases[1], fluids[1]; SIDE_1...)
    add_side_circuit!(network, "2", gases[2], fluids[2]; SIDE_2...)
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    return solve_outputs(network, Float64[])
end

# 같은 회로를 507 부품 (인터페이스 두 개 + 열전달)으로 짓고 열전달 입력을 인터페이스 출력으로 되풀이해 맞춘다.
# 출력: (인터페이스 1 출력 2개, 인터페이스 2 출력 2개, −Q1).
function two_fluid_parts_outputs(sides, transfer, gases, fluids)
    signals = [1.0, 1.0, 1.0, 1.0]
    outputs = zeros(5)
    for iteration in 1:60
        network = PhysicalNetwork()
        add_side_circuit!(network, "1", gases[1], fluids[1]; SIDE_1...)
        add_side_circuit!(network, "2", gases[2], fluids[2]; SIDE_2...)
        add_component!(network, "i1", sides[1], "a1", "b1", "h1")
        add_component!(network, "i2", sides[2], "a2", "b2", "h2")
        # 감지기는 h1 → hs로 흐르는 열 (= 유체 1에서 빠지는 열 −Q1)을 잰다.
        add_component!(network, "x", transfer, "hs", "h2")
        add_component!(network, "q", HeatFlowRateSensor(), "h1", "hs")
        interface_outputs = solve_outputs(network, signals)
        change = maximum(abs.(interface_outputs[1:4] - signals) ./ max.(abs.(signals), 1e-12))
        signals = interface_outputs[1:4]
        outputs = interface_outputs
        if change < 1e-13
            break
        end
    end
    return outputs
end

const TWO_FLUID_CASES = (
    (HeatExchangerGG, (true, true), HeatExchangerInterfaceG, HeatExchangerInterfaceG),
    (HeatExchangerTLTL, (false, false), HeatExchangerInterfaceTL, HeatExchangerInterfaceTL),
    (HeatExchangerGTL, (true, false), HeatExchangerInterfaceG, HeatExchangerInterfaceTL),
    (SpecificDissipationHeatExchangerGG, (true, true), SpecificDissipationHeatExchangerInterfaceG,
        SpecificDissipationHeatExchangerInterfaceG),
    (SpecificDissipationHeatExchangerTLTL, (false, false), SpecificDissipationHeatExchangerInterfaceTL,
        SpecificDissipationHeatExchangerInterfaceTL),
    (SpecificDissipationHeatExchangerGTL, (true, false), SpecificDissipationHeatExchangerInterfaceG,
        SpecificDissipationHeatExchangerInterfaceTL),
)

@testset "508a. 열교환기 (G-G, TL-TL, G-TL, G, TL)" begin
    gas = NuriNetwork.DEFAULT_GAS
    water = NuriNetwork.DEFAULT_THERMAL_LIQUID
    @testset "1. 포트와 매개변수" begin
        component = HeatExchangerGTL(; side_1=(; area_m2=0.02), side_2_volume_m3=0.03, flow_arrangement=:cross)
        @test component isa TwoFluidHeatExchanger
        @test component.side_1.flow.area_m2 == 0.02
        @test component.side_2.volume_m3 == 0.03
        @test component.transfer.flow_arrangement === :cross
        # 열교환기의 전열 면적 기본값은 0.4 m²다 (507 E-NTU 블록은 0.01 m²).
        @test component.transfer.area_m2 == (0.4, 0.4)
        @test NuriNetwork.port_domains(component) ==
              (Gas, GasEnergy, Gas, GasEnergy, ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid, ThermalLiquidEnergy)
        @test NuriNetwork.component_internals(component) == 16
        @test NuriNetwork.component_states(component) == 4
        @test NuriNetwork.component_outputs(component) == 2
        single = SpecificDissipationHeatExchangerTL(; side_1_threshold_kg_s=1e-2)
        @test single.side.threshold_kg_s == 1e-2
        # 비소산 열전달 문턱은 쪽 1 인터페이스 문턱을 따른다 (G-TL 1e-6, TL-TL 1e-3 kg/s).
        @test single.transfer.threshold_mass_flow_kg_s == 1e-2
        @test SpecificDissipationHeatExchangerGTL().transfer.threshold_mass_flow_kg_s == 1e-6
        @test SpecificDissipationHeatExchangerTLTL().transfer.threshold_mass_flow_kg_s == 1e-3
        @test NuriNetwork.port_domains(single) == (ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid,
            ThermalLiquidEnergy, Thermal)
        @test NuriNetwork.component_inputs(single) == 2
        @test NuriNetwork.component_outputs(single) == 1
        @test_throws ArgumentError HeatExchangerGG(; flow_arrangement=:spiral)
        @test_throws ArgumentError HeatExchangerTL(; side_1_volume_m3=0)
    end

    @testset "2. 야코비안 (차분 비교)" begin
        for (constructor, gases) in ((HeatExchangerGG, (true, true)), (HeatExchangerGTL, (true, false)),
            (SpecificDissipationHeatExchangerTLTL, (false, false)),
            (SpecificDissipationHeatExchangerGTL, (true, false)))
            parameters_1 = gases[1] ? gas : water
            parameters_2 = gases[2] ? gas : water
            component = NuriNetwork.with_domain_parameters(constructor(),
                (parameters_1, parameters_1, parameters_1, parameters_1, parameters_2, parameters_2, parameters_2,
                    parameters_2))
            for (flow_1, flow_2) in ((0.02, -0.03), (0.4, 0.25))
                nodes_1, internals_1, states_1 = side_values(gases[1], flow_1, 330.0)
                nodes_2, internals_2, states_2 = side_values(gases[2], flow_2, 295.0)
                z = [nodes_1; nodes_2; internals_1; internals_2; 328.0; 297.0]
                mismatches = assembly_jacobian_mismatches(component, z, [states_1; states_2], Float64[], 8)
                isempty(mismatches) || println(constructor, " ", flow_1, " ", mismatches)
                @test isempty(mismatches)
            end
        end
        for (constructor, gas_side, inputs) in ((HeatExchangerG, true, [150.0, 80.0]),
            (HeatExchangerTL, false, [900.0, 500.0]), (SpecificDissipationHeatExchangerG, true, [1.0, 0.7]),
            (SpecificDissipationHeatExchangerTL, false, [4.18, 0.9]))
            parameters = gas_side ? gas : water
            component = NuriNetwork.with_domain_parameters(constructor(),
                (parameters, parameters, parameters, parameters, nothing))
            for flow in (0.03, -0.2)
                nodes, internals, states = side_values(gas_side, flow, 330.0)
                z = [nodes; 290.0; internals; 327.0]
                mismatches = assembly_jacobian_mismatches(component, z, states, inputs, 5)
                isempty(mismatches) || println(constructor, " ", flow, " ", mismatches)
                @test isempty(mismatches)
            end
        end
    end

    @testset "3. 507 부품 조립과 같은 해" begin
        fluids = (water, water)
        for (constructor, gases, side_1, side_2) in TWO_FLUID_CASES
            parts = two_fluid_parts_outputs((side_1(), side_2()), constructor().transfer, gases, fluids)
            heat = two_fluid_outputs(constructor(), gases, fluids)
            @test heat[1] ≈ -heat[2] rtol = 1e-12
            @test heat[1] ≈ -parts[5] rtol = 1e-9
        end
    end

    @testset "4. 한 유체: 507 부품 조립과 같은 해" begin
        for (constructor, gas_side, side, inputs) in ((HeatExchangerG, true, HeatExchangerInterfaceG, [150.0, 80.0]),
            (HeatExchangerTL, false, HeatExchangerInterfaceTL, [900.0, 500.0]),
            (SpecificDissipationHeatExchangerG, true, SpecificDissipationHeatExchangerInterfaceG, [1.0, 0.1]),
            (SpecificDissipationHeatExchangerTL, false, SpecificDissipationHeatExchangerInterfaceTL, [4.18, 0.9]))
            network = PhysicalNetwork()
            add_side_circuit!(network, "1", gas_side, water; SIDE_1...)
            add_component!(network, "hx", constructor(), "a1", "b1", "h2")
            add_component!(network, "t2", TemperatureSource(; temperature_K=300), "h2")
            heat = solve_outputs(network, inputs)
            signals = [1.0, 1.0]
            parts = zeros(3)
            for iteration in 1:60
                parts_network = PhysicalNetwork()
                add_side_circuit!(parts_network, "1", gas_side, water; SIDE_1...)
                add_component!(parts_network, "i1", side(), "a1", "b1", "h1")
                add_component!(parts_network, "x", constructor().transfer, "h1", "hs")
                add_component!(parts_network, "q", HeatFlowRateSensor(), "hs", "h2")
                add_component!(parts_network, "t2", TemperatureSource(; temperature_K=300), "h2")
                parts = solve_outputs(parts_network, [signals; inputs])
                change = maximum(abs.(parts[1:2] - signals) ./ max.(abs.(signals), 1e-12))
                signals = parts[1:2]
                if change < 1e-13
                    break
                end
            end
            # 감지기는 열전달이 H2로 보낸 열 = −Q1을 잰다.
            @test abs(heat[1] + parts[3]) <= 1e-9 * abs(heat[1])
        end
    end

    @testset "5. 두 열액체는 물성 묶음이 따로다" begin
        light = NuriNetwork.water_thermal_liquid()
        network = PhysicalNetwork()
        add_side_circuit!(network, "1", false, light; SIDE_1...)
        add_side_circuit!(network, "2", false, water; SIDE_2...)
        add_component!(network, "hx", HeatExchangerTLTL(), "a1", "b1", "a2", "b2")
        @test length(solve_outputs(network, Float64[])) == 2
    end

    @testset "6. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}("type" => "heat_exchanger_tl_tl",
            "flow_arrangement" => "shell_tube", "shell_passes" => 2, "side_1_heat_spec" => "gnielinski",
            "side_2_volume_m3" => 0.02))
        @test component isa TwoFluidHeatExchanger
        @test component.transfer.shell_passes == 2
        @test component.side_1.flow.heat_spec === :gnielinski
        @test component.side_2.volume_m3 == 0.02
        single = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "specific_dissipation_heat_exchanger_g", "threshold_mass_flow_kg_s" => 1e-4))
        @test single isa SingleFluidHeatExchanger
        @test single.transfer.threshold_mass_flow_kg_s == 1e-4
    end
end
