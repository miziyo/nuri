# 작업 508b System-Level 열교환기 (G-G, TL-TL, TL-G)의 시험:
# 포트·매개변수, 야코비안 (차분 비교), 명목점 맞춤 (정상 3구간 모델과 회로망 정상 상태), 케이스 파일.
using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Test

# 부품 하나의 잔차와 야코비안. z = (절점 값 8개, 내부 미지수), x = 상태.
function system_level_residual(component, z, x)
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:8), 9:N, 1:length(x), 1:0, 1:2, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), 0)
    return residual, jacobian
end

function system_level_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = system_level_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-5 * max(abs(z[k]), 1e-3)
        residual_plus, _ = system_level_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = system_level_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    # 차분 잘림 오차: 작은 유량 행은 행 크기의 1e-5를 바닥으로 둔다.
    allowed = 1e-4 .* abs.(difference_jacobian) .+ 1e-5 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 쪽 하나의 (절점 4개, 내부 8개, 상태 4개) 시험값. flow > 0이면 A로 들어와 B로 나간다.
function system_level_side_values(gas, flow)
    pressure = gas ? 2.0e5 : 3.0e5
    drop = gas ? 30.0 : 300.0
    energy = gas ? 3.3e5 : 2.4e5
    nodes = [pressure + drop, 330.0, pressure - drop, 300.0]
    internals = [flow, energy * flow, 329.0, -flow, -energy * flow, 301.0, 329.5, 301.5]
    states = [pressure, 320.0, 310.0, 305.0]
    return nodes, internals, states
end

function system_level_point(gases, flows)
    nodes_1, internals_1, states_1 = system_level_side_values(gases[1], flows[1])
    nodes_2, internals_2, states_2 = system_level_side_values(gases[2], flows[2])
    z = [nodes_1; nodes_2; internals_1; internals_2; 318.0; 311.0; 306.0]
    return z, [states_1; states_2]
end

# 쪽 회로: 입구 저장조 → 유량원 → 블록 A … B → 출구 저장조 (면적 100 m²).
function add_system_level_side!(network, side, gas, fluid; mass_flow, inlet_pressure_Pa, drop_Pa, temperature_K)
    if gas
        add_component!(network, "ra$side", ReservoirG(; pressure_spec=:specified,
            reservoir_pressure_Pa=inlet_pressure_Pa, reservoir_temperature_K=temperature_K, area_m2=100), "s$side")
        add_component!(network, "src$side", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_A_m2=100, area_B_m2=100), "s$side", "a$side")
        add_component!(network, "rb$side", ReservoirG(; pressure_spec=:specified,
            reservoir_pressure_Pa=inlet_pressure_Pa - drop_Pa, reservoir_temperature_K=temperature_K, area_m2=100),
            "b$side")
        return nothing
    end
    add_component!(network, "fluid$side", ThermalLiquidSettingsTL(fluid), "s$side")
    add_component!(network, "ra$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_pressure_Pa,
        reservoir_temperature_K=temperature_K, area_m2=100), "s$side")
    add_component!(network, "src$side", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
        area_m2=100), "s$side", "a$side")
    add_component!(network, "rb$side", ReservoirTL(; pressure_spec=:specified,
        reservoir_pressure_Pa=inlet_pressure_Pa - drop_Pa, reservoir_temperature_K=temperature_K, area_m2=100), "b$side")
    return nothing
end

# 명목 조건 (ṁ 0.1, 입구 333.15 K·293.15 K, 둘 다 A → B 평행 방향 회로)에서 정상 (Q₁, Q₂).
function system_level_nominal_heat(component, gases, fluid, drops; t_end=1500.0)
    network = PhysicalNetwork()
    add_system_level_side!(network, 1, gases[1], fluid; mass_flow=0.1, inlet_pressure_Pa=101325.0,
        drop_Pa=drops[1], temperature_K=333.15)
    add_system_level_side!(network, 2, gases[2], fluid; mass_flow=0.1, inlet_pressure_Pa=101325.0,
        drop_Pa=drops[2], temperature_K=293.15)
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10); t_end=t_end, n_steps=4)
    return result.outputs["net"][:, end]
end

const SYSTEM_LEVEL_WATER = water_thermal_liquid_predefined()

@testset "508b. System-Level 열교환기 (G-G, TL-TL, TL-G)" begin
    @testset "1. 포트와 매개변수" begin
        gg = SystemLevelHeatExchangerGG()
        @test NuriNetwork.port_domains(gg) == (NuriNetwork.GAS_TWO_PORTS..., NuriNetwork.GAS_TWO_PORTS...)
        tlg = SystemLevelHeatExchangerTLG(; fluid=SYSTEM_LEVEL_WATER)
        @test NuriNetwork.port_domains(tlg) == (NuriNetwork.TL_TWO_PORTS..., NuriNetwork.GAS_TWO_PORTS...)
        @test NuriNetwork.port_parameter_group(tlg, 4) == 1
        @test NuriNetwork.port_parameter_group(tlg, 5) == 2
        @test NuriNetwork.component_states(gg) == 8
        @test NuriNetwork.component_internals(gg) == 19
        @test tlg.side_1.volume_m3 == 0.001
        @test tlg.side_2.volume_m3 == 0.1
        @test_throws ArgumentError SystemLevelHeatExchangerGG(; flow_arrangement=:cross)
        @test_throws ArgumentError SystemLevelHeatExchangerGG(; volume_3_m3=1.0)
        @test_throws ArgumentError SystemLevelHeatExchangerGG(; heat_nominal_W=1e7)
        # 명목 출구 온도로 주면 Q_nominal = ṁ₁ |h(T_in, p_in) − h(T_out, p_in − Δp)|.
        by_outlet = SystemLevelHeatExchangerGG(; T_out_nominal_1_K=323.15)
        @test by_outlet.side_1.geometry_factor ≈ gg.side_1.geometry_factor rtol = 1e-6
    end

    @testset "2. 야코비안 (차분 비교)" begin
        cases = ((SystemLevelHeatExchangerGG(), (true, true)),
            (SystemLevelHeatExchangerTLTL(; fluid=SYSTEM_LEVEL_WATER), (false, false)),
            (SystemLevelHeatExchangerTLG(; fluid=SYSTEM_LEVEL_WATER), (false, true)))
        for (component, gases) in cases
            for flows in ((0.1, -0.08), (-0.05, 0.12), (3e-5, -2e-5))
                z, x = system_level_point(gases, flows)
                @test isempty(system_level_jacobian_mismatches(component, z, x))
            end
        end
    end

    @testset "3. 정상 3구간 모델: 맞춘 G로 명목 열, 대향류 > 평행류" begin
        gg = SystemLevelHeatExchangerGG()
        sides = (gg.side_1, gg.side_2)
        pressures = (101325.0 - 500, 101325.0 - 500)
        counter = NuriNetwork.system_level_steady_heat(sides, (0.1, 0.1), (333.15, 293.15), pressures,
            ([1, 2, 3], [3, 2, 1]))
        parallel = NuriNetwork.system_level_steady_heat(sides, (0.1, 0.1), (333.15, 293.15), pressures,
            ([1, 2, 3], [1, 2, 3]))
        @test counter ≈ -1000 rtol = 1e-8
        @test abs(parallel) < abs(counter)
        # 평행류로 맞추면 같은 열에 더 큰 G가 든다.
        parallel_fit = SystemLevelHeatExchangerGG(; flow_arrangement=:parallel)
        @test parallel_fit.side_1.geometry_factor > gg.side_1.geometry_factor
    end

    @testset "4. 회로망 정상 상태 = 명목 열 (평행류로 맞춘 블록)" begin
        gg = SystemLevelHeatExchangerGG(; flow_arrangement=:parallel)
        heat = system_level_nominal_heat(gg, (true, true), SYSTEM_LEVEL_WATER, (1000.0, 1000.0))
        @test heat[1] ≈ -1000 rtol = 1e-3
        @test heat[1] + heat[2] ≈ 0 atol = 1e-6
        tltl = SystemLevelHeatExchangerTLTL(; fluid=SYSTEM_LEVEL_WATER, flow_arrangement=:parallel)
        heat = system_level_nominal_heat(tltl, (false, false), SYSTEM_LEVEL_WATER, (1e4, 1e4))
        @test heat[1] ≈ -1000 rtol = 1e-3
        tlg = SystemLevelHeatExchangerTLG(; fluid=SYSTEM_LEVEL_WATER, flow_arrangement=:parallel)
        heat = system_level_nominal_heat(tlg, (false, true), SYSTEM_LEVEL_WATER, (1e4, 1000.0))
        @test heat[1] ≈ -1000 rtol = 1e-3
        @test heat[1] + heat[2] ≈ 0 atol = 1e-6
    end

    @testset "4b. 명목 밖의 유량: Simscape와 같다" begin
        # 기록: benchmarks/data/simscape_lib_fluid_systems_508b_off_{gg,tltl}.csv의 m1x0.3 행 (쪽 2는 B2 → A2 대향류).
        liquid = SystemLevelHeatExchangerTLTL(; fluid=SYSTEM_LEVEL_WATER)
        references = ((true, SystemLevelHeatExchangerGG(), 1000.0, -521.4896), (false, liquid, 1e4, -571.6829))
        for (gas, component, drop, reference) in references
            network = PhysicalNetwork()
            add_system_level_side!(network, 1, gas, SYSTEM_LEVEL_WATER; mass_flow=0.03, inlet_pressure_Pa=101325.0,
                drop_Pa=drop, temperature_K=333.15)
            add_system_level_side!(network, 2, gas, SYSTEM_LEVEL_WATER; mass_flow=-0.1,
                inlet_pressure_Pa=101325.0 - drop, drop_Pa=-drop, temperature_K=293.15)
            add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network))
            result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10); t_end=1500.0, n_steps=4)
            @test result.outputs["net"][1, end] ≈ reference rtol = 2e-4
        end
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "system_level_heat_exchanger_tl_g", "flow_arrangement" => "parallel", "a_1" => 0.03,
            "volume_2_m3" => 0.2))
        @test component isa SystemLevelHeatExchanger
        @test component.side_1.nusselt_a == 0.03
        @test component.side_2.volume_m3 == 0.2
    end
end
