# 작업 508c System-Level 열교환기 (MA-MA, TL-MA)의 시험:
# 포트·매개변수, 야코비안 (차분 비교, 마른 벽과 응결하는 벽), 명목점 맞춤, 회로망 정상 상태, 케이스 파일.
using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Test

# 부품 하나의 잔차와 야코비안. z = (절점 값, 내부 미지수), x = 상태.
function moist_system_level_residual(component, z, x)
    N = length(z)
    nodes = NuriNetwork.system_level_node_count(component)
    view = NuriNetwork.LocalView(collect(1:nodes), (nodes + 1):N, 1:length(x), 1:0,
        1:NuriNetwork.component_outputs(component), 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), 0)
    return residual, jacobian
end

function moist_system_level_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = moist_system_level_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(abs(z[k]), 1e-3)
        residual_plus, _ = moist_system_level_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = moist_system_level_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-4 .* abs.(difference_jacobian) .+ 1e-5 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 습공기 쪽 하나의 (절점 6개, 내부 10개, 상태 7개) 시험값. humidity는 비습도 x_w (질량 분율).
function moist_side_values(flow, humidity)
    pressure = 1.0e5
    drop = 30.0
    energy = 1.2e5
    nodes = [pressure + drop, 330.0, humidity, pressure - drop, 320.0, humidity * 0.98]
    internals = [flow, energy * flow, humidity * flow, -flow, -energy * flow, -humidity * flow,
        329.0, humidity, 321.0, humidity * 0.99]
    states = [pressure, 327.0, 324.0, 321.0, humidity, humidity * 0.995, humidity * 0.99]
    return nodes, internals, states
end

# 열액체 쪽 하나의 (절점 4개, 내부 8개, 상태 4개) 시험값 (508b 시험과 같은 꼴).
function liquid_side_values(flow)
    pressure = 3.0e5
    nodes = [pressure + 300, 290.0, pressure - 300, 300.0]
    internals = [flow, 2.4e5 * flow, 291.0, -flow, -2.4e5 * flow, 299.0, 290.5, 299.5]
    states = [pressure, 292.0, 295.0, 298.0]
    return nodes, internals, states
end

# walls_K는 벽 온도 셋. 응결 시험은 벽을 이슬점 아래로 둔다.
function moist_system_level_point(kind, flows, humidity, walls_K)
    if kind === :mama
        nodes_1, internals_1, states_1 = moist_side_values(flows[1], humidity)
        nodes_2, internals_2, states_2 = moist_side_values(flows[2], 0.006)
    else
        nodes_1, internals_1, states_1 = liquid_side_values(flows[1])
        nodes_2, internals_2, states_2 = moist_side_values(flows[2], humidity)
    end
    z = [nodes_1; nodes_2; internals_1; internals_2; walls_K...]
    return z, [states_1; states_2]
end

const MOIST_SYSTEM_LEVEL_WATER = water_thermal_liquid_predefined()

# 쪽 회로: 입구 저장조 → 유량원 → 블록 A … B → 출구 저장조 (면적 100 m²), 쪽 1 열액체이면 moist = false.
function add_moist_system_level_side!(network, side, moist; mass_flow, temperature_K, humidity, drop_Pa)
    inlet_pressure_Pa = 101325.0
    if moist
        reservoir(pressure) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
            temperature_spec=:specified, reservoir_temperature_K=temperature_K, humidity_spec=:relative_humidity,
            humidity_value=humidity, area_m2=100)
        add_component!(network, "air$side", MoistAirPropertiesMA(), "s$side")
        add_component!(network, "ra$side", reservoir(inlet_pressure_Pa), "s$side")
        add_component!(network, "src$side", FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_A_m2=100, area_B_m2=100), "s$side", "a$side")
        add_component!(network, "rb$side", reservoir(inlet_pressure_Pa - drop_Pa), "b$side")
        return nothing
    end
    add_component!(network, "fluid$side", ThermalLiquidSettingsTL(MOIST_SYSTEM_LEVEL_WATER), "s$side")
    add_component!(network, "ra$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_pressure_Pa,
        reservoir_temperature_K=temperature_K, area_m2=100), "s$side")
    add_component!(network, "src$side", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
        area_m2=100), "s$side", "a$side")
    add_component!(network, "rb$side", ReservoirTL(; pressure_spec=:specified,
        reservoir_pressure_Pa=inlet_pressure_Pa - drop_Pa, reservoir_temperature_K=temperature_K, area_m2=100),
        "b$side")
    return nothing
end

# 명목 조건 (ṁ 0.1, 입구 333.15 K·293.15 K, 상대 습도 0.5, 평행 방향 회로)에서 정상 출력.
function moist_system_level_nominal(component, moist_1, drops)
    network = PhysicalNetwork()
    add_moist_system_level_side!(network, 1, moist_1; mass_flow=0.1, temperature_K=333.15, humidity=0.5,
        drop_Pa=drops[1])
    add_moist_system_level_side!(network, 2, true; mass_flow=0.1, temperature_K=293.15, humidity=0.5,
        drop_Pa=drops[2])
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10); t_end=1200.0, n_steps=4)
    return result.outputs["net"][:, end]
end

@testset "508c. System-Level 열교환기 (MA-MA, TL-MA)" begin
    @testset "1. 포트와 매개변수" begin
        mama = SystemLevelHeatExchangerMAMA()
        @test NuriNetwork.port_domains(mama) ==
              (NuriNetwork.MOIST_AIR_TWO_PORTS..., NuriNetwork.MOIST_AIR_TWO_PORTS...)
        @test NuriNetwork.component_states(mama) == 14
        @test NuriNetwork.component_internals(mama) == 23
        @test NuriNetwork.component_outputs(mama) == 4
        tlma = SystemLevelHeatExchangerTLMA(; fluid=MOIST_SYSTEM_LEVEL_WATER)
        @test NuriNetwork.port_domains(tlma) == (NuriNetwork.TL_TWO_PORTS..., NuriNetwork.MOIST_AIR_TWO_PORTS...)
        @test NuriNetwork.port_parameter_group(tlma, 4) == 1
        @test NuriNetwork.port_parameter_group(tlma, 5) == 2
        @test NuriNetwork.component_outputs(tlma) == 3
        @test tlma.side_1.volume_m3 == 0.001
        @test tlma.side_2.volume_m3 == 0.1
        @test tlma.side_2.fluid.saturation_humidity == 1.0
        @test_throws ArgumentError SystemLevelHeatExchangerMAMA(; RH_ws_1=1.5)
        @test_throws ArgumentError SystemLevelHeatExchangerMAMA(; T_out_nominal_1_K=323.15)
        @test_throws ArgumentError SystemLevelHeatExchangerMAMA(; humidity_1=0.5)
        # 열액체 쪽 1은 명목 출구 온도로 줄 수 있다.
        by_outlet = SystemLevelHeatExchangerTLMA(; fluid=MOIST_SYSTEM_LEVEL_WATER, T_out_nominal_1_K=330.15)
        @test by_outlet.side_1.geometry_factor > tlma.side_1.geometry_factor
    end

    @testset "2. 야코비안 (차분 비교)" begin
        mama = SystemLevelHeatExchangerMAMA()
        tlma = SystemLevelHeatExchangerTLMA(; fluid=MOIST_SYSTEM_LEVEL_WATER)
        # 마른 벽 (x_w = 0.01, 이슬점 약 287 K)과 응결하는 벽 (x_w = 0.06, 이슬점 약 318 K, 벽 300 K).
        for (humidity, walls) in ((0.01, (318.0, 311.0, 306.0)), (0.06, (300.0, 302.0, 304.0)))
            for flows in ((0.1, -0.08), (-0.05, 0.12))
                z, x = moist_system_level_point(:mama, flows, humidity, walls)
                @test isempty(moist_system_level_jacobian_mismatches(mama, z, x))
                z, x = moist_system_level_point(:tlma, flows, humidity, walls)
                @test isempty(moist_system_level_jacobian_mismatches(tlma, z, x))
            end
        end
    end

    @testset "3. 정상 3구간 모델: 맞춘 G로 명목 열" begin
        mama = SystemLevelHeatExchangerMAMA()
        sides = (mama.side_1, mama.side_2)
        air = NuriNetwork.DEFAULT_MOIST_AIR
        inlets = ntuple(index -> ((333.15, 293.15)[index],
            NuriNetwork.moist_air_specific_humidity(air, 101325.0, (333.15, 293.15)[index], :relative_humidity, 0.5)),
            2)
        heat, unknowns = NuriNetwork.system_level_moist_steady_solution(sides, (0.1, 0.1), inlets,
            (100825.0, 100825.0), ([1, 2, 3], [3, 2, 1]))
        @test heat ≈ -1000 rtol = 1e-8
        # 뜨겁고 습한 쪽 1은 응결해 비습도가 줄어든다.
        @test unknowns[6] < inlets[1][2]
        parallel = SystemLevelHeatExchangerMAMA(; flow_arrangement=:parallel)
        @test parallel.side_1.geometry_factor > mama.side_1.geometry_factor
    end

    @testset "4. 회로망 정상 상태 = 명목 열 (평행류로 맞춘 블록)" begin
        mama = SystemLevelHeatExchangerMAMA(; flow_arrangement=:parallel)
        outputs = moist_system_level_nominal(mama, true, (1000.0, 1000.0))
        # 회로망은 유량원 가열과 응결로 줄어드는 유량 때문에 정상 모델과 약 1e-3 다르다 (Simscape도 1001.06 W).
        @test outputs[1] ≈ -1000 rtol = 2e-3
        @test outputs[1] + outputs[2] ≈ 0 atol = 1e-6
        # 쪽 1에서 응결 (약 1.6e-4 kg/s), 쪽 2는 마름.
        @test 1e-4 < outputs[3] < 2e-4
        @test outputs[4] == 0
        tlma = SystemLevelHeatExchangerTLMA(; fluid=MOIST_SYSTEM_LEVEL_WATER, flow_arrangement=:parallel)
        outputs = moist_system_level_nominal(tlma, false, (1e4, 1000.0))
        @test outputs[1] ≈ -1000 rtol = 1e-3
        @test outputs[1] + outputs[2] ≈ 0 atol = 1e-6
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "system_level_heat_exchanger_tl_ma", "flow_arrangement" => "parallel", "a_2" => 0.03,
            "RH_ws_2" => 0.9))
        @test component isa SystemLevelHeatExchanger
        @test component.side_2.nusselt_a == 0.03
        @test component.side_2.fluid.saturation_humidity == 0.9
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "system_level_heat_exchanger_ma_ma", "volume_1_m3" => 0.2))
        @test component.side_1.volume_m3 == 0.2
    end
end
