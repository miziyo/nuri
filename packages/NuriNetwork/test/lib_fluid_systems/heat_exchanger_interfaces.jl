# 작업 507 열교환기 인터페이스 (G, TL)와 비소산 인터페이스 (G, TL)의 시험:
# 압력 손실·열전달 계수 식, 야코비안, 회로망 출력, 케이스 파일.
using NuriNetwork
using NuriSystem
using Test

# 인터페이스 하나의 잔차와 야코비안. z = (p_A, T_A, p_B, T_B, T_H, ṁ_A, Φ_A, T_cA, ṁ_B, Φ_B, T_cB, Q_H), x = (p_I, T_I).
function interface_residual(component, z, x)
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:5), 6:N, 1:2, 1:0, 1:2, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), nothing)
    return residual, jacobian
end

function interface_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = interface_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus, _ = interface_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = interface_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    # 나가는 온도 행 (값 ~ h/c_p ≈ 300 K)의 ṁ 기울기는 차분 반올림 잡음 (~1e-7)과 크기가 비슷해 행 크기의 1e-6을 잡음 바닥으로 더한다.
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-6 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 저장조 A (p_A, T_A) → 유량 센서 → 인터페이스 → 유량 센서 ← 유량원 ← 저장조 B. H에는 열유량원 Q_H.
# 출력: (ṁ_A, Φ_A, 인터페이스 출력 2개, ṁ_B, Φ_B, T_H). 시작 시각의 대수 해만 쓴다.
function interface_network_outputs(component, gas; mass_flow, heat_W=0.0)
    network = PhysicalNetwork()
    if gas
        add_component!(network, "a", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=2e5,
            reservoir_temperature_K=320, area_m2=100), "sa")
        add_component!(network, "fa", FlowRateSensorG(), "sa", "pa")
        add_component!(network, "fb", FlowRateSensorG(), "m", "pb")
        add_component!(network, "src", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_A_m2=100, area_B_m2=100), "m", "sb")
        add_component!(network, "b", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=1e5,
            reservoir_temperature_K=300, area_m2=100), "sb")
    else
        add_component!(network, "a", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5,
            reservoir_temperature_K=330, area_m2=100), "sa")
        add_component!(network, "fa", FlowRateSensorTL(; mass_flow=true, energy_flow=true), "sa", "pa")
        add_component!(network, "fb", FlowRateSensorTL(; mass_flow=true, energy_flow=true), "m", "pb")
        add_component!(network, "src", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_m2=100), "m", "sb")
        add_component!(network, "b", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=2e5,
            reservoir_temperature_K=300, area_m2=100), "sb")
    end
    add_component!(network, "hx", component, "pa", "pb", "h")
    add_component!(network, "q", HeatFlowRateSource(; heat_flow_W=heat_W), "ground", "h")
    add_component!(network, "t", TemperatureSensor(), "h", "ground")
    block = NetworkBlock(network)
    outputs = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(outputs, block, NuriSystem.initial_state(block), Float64[], 0.0)
    # 출력 순서는 부품 추가 순서 (fa, fb, hx, t)다. (fa, hx, fb, t)로 바꿔 돌려준다.
    return outputs[[1, 2, 5, 6, 3, 4, 7]]
end

@testset "507. 열교환기 인터페이스 (G, TL)" begin
    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError HeatExchangerInterfaceG(; loss_spec=:moody)
        @test_throws ArgumentError HeatExchangerInterfaceTL(; heat_spec=:dittus)
        @test_throws ArgumentError SpecificDissipationHeatExchangerInterfaceG(; volume_m3=0)
        @test_throws ArgumentError SpecificDissipationHeatExchangerInterfaceTL(; mass_flows_kg_s=[1.0, 0.5],
            pressure_drops_Pa=[1.0, 2.0])
        @test NuriNetwork.port_domains(HeatExchangerInterfaceG()) == (Gas, GasEnergy, Gas, GasEnergy, Thermal)
        @test NuriNetwork.port_domains(HeatExchangerInterfaceTL()) ==
              (ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid, ThermalLiquidEnergy, Thermal)
        @test NuriNetwork.component_internals(SpecificDissipationHeatExchangerInterfaceTL()) == 7
        @test NuriNetwork.component_states(SpecificDissipationHeatExchangerInterfaceG()) == 2
    end

    @testset "2. 압력 손실과 열전달 계수 식" begin
        model = heat_exchanger_flow_model(; loss_spec=:loss_coefficient)
        # 난류 (Re > Re_tur): Δp = K ṁ |ṁ| / (2 ρ S²) = 0.1 · 1 / (2 · 1000 · 1e-4) = 0.5 Pa.
        @test heat_exchanger_pressure_loss(model, 1.0, 1000.0, 1e-3) ≈ 0.5 rtol = 1e-14
        @test heat_exchanger_pressure_loss(model, -1.0, 1000.0, 1e-3) ≈ -0.5 rtol = 1e-14
        # 층류 (Re < Re_lam): Δp = K ṁ_lam ṁ / (2 ρ S²), ṁ_lam = Re_lam μ S / D_h = 0.2 kg/s.
        @test heat_exchanger_pressure_loss(model, 0.01, 1000.0, 1e-3) ≈ 0.1 * 0.2 * 0.01 / 0.2 rtol = 1e-14
        # 상수 방식은 HC = h.
        @test heat_exchanger_heat_coefficient(model, 0.3, 1e-3, 0.6, 7.0) == 100
        # Gnielinski 층류는 Nu_lam k / D_ht, D_ht = 4 S L / S_H = 0.1 m.
        gnielinski = heat_exchanger_flow_model(; heat_spec=:gnielinski)
        @test heat_exchanger_heat_coefficient(gnielinski, 0.001, 1e-3, 0.6, 7.0) ≈ 3.66 * 0.6 / 0.1 rtol = 1e-12
        # 비소산 표: 표 마디 값, 0 아래 대칭, 범위 밖은 끝 구간 연장.
        table = specific_dissipation_flow_model()
        @test NuriNetwork.specific_dissipation_table_loss(table, 1.0) == 10e3
        @test NuriNetwork.specific_dissipation_table_loss(table, -1.0) == -10e3
        @test NuriNetwork.specific_dissipation_table_loss(table, 3.0) ≈ 65e3 rtol = 1e-14
    end

    @testset "3. 야코비안 (차분 비교)" begin
        gas = NuriNetwork.DEFAULT_GAS
        fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
        gas_components = (
            HeatExchangerInterfaceG(; loss_spec=:haaland, heat_spec=:gnielinski),
            HeatExchangerInterfaceG(; loss_spec=:tabulated_euler),
            SpecificDissipationHeatExchangerInterfaceG(),
        )
        for component in gas_components
            bound = NuriNetwork.with_domain_parameters(component, (gas, gas, gas, gas, nothing))
            for flow in (0.02, -0.004, 3e-5)
                z = [2.0e5 + 30, 320.0, 2.0e5 - 25, 300.0, 318.0, flow, 1e3, 319.0, -flow, -1e3, 301.0, -50.0]
                mismatches = interface_jacobian_mismatches(bound, z, [2.0e5, 310.0])
                isempty(mismatches) || println("G ", typeof(bound.flow), " ", flow, " ", mismatches)
                @test isempty(mismatches)
            end
        end
        liquid_components = (
            HeatExchangerInterfaceTL(; loss_spec=:haaland, heat_spec=:gnielinski),
            HeatExchangerInterfaceTL(; loss_spec=:tabulated_darcy),
            SpecificDissipationHeatExchangerInterfaceTL(),
        )
        for component in liquid_components
            bound = NuriNetwork.with_domain_parameters(component, (fluid, fluid, fluid, fluid, nothing))
            for flow in (0.6, -0.15, 3e-4)
                z = [3.0e5 + 300, 330.0, 3.0e5 - 250, 300.0, 328.0, flow, 1e4, 329.0, -flow, -1e4, 301.0, -500.0]
                mismatches = interface_jacobian_mismatches(bound, z, [3.0e5, 310.0])
                isempty(mismatches) || println("TL ", typeof(bound.flow), " ", flow, " ", mismatches)
                @test isempty(mismatches)
            end
        end
    end

    @testset "4. 회로망: C = ṁ c_p, M = ṁ, 큰 유량에서 T_H = T_A" begin
        # 기체: 노드 압력이 저장조 A보다 10 Pa 낮아 A에서 흐름이 들어오고, 열 포트 온도는 A 쪽 마디 온도다.
        gas_outputs = interface_network_outputs(HeatExchangerInterfaceG(; initial_pressure_Pa=1.9999e5,
            initial_temperature_K=320), true; mass_flow=0.05)
        @test gas_outputs[3] ≈ gas_outputs[1] * 1000 rtol = 1e-12
        @test gas_outputs[5] ≈ -0.05 rtol = 1e-12
        @test gas_outputs[7] ≈ 320 atol = 1e-3
        sd_outputs = interface_network_outputs(SpecificDissipationHeatExchangerInterfaceG(;
            initial_pressure_Pa=1.9e5, initial_temperature_K=320), true; mass_flow=0.5)
        @test sd_outputs[3] == 1.0
        @test sd_outputs[4] ≈ sd_outputs[1] rtol = 1e-14
        @test sd_outputs[4] > 0
        # 열액체: 열 포트 온도는 들어오는 쪽 마디 온도, C는 평균 c_p를 곱한다.
        liquid_outputs = interface_network_outputs(HeatExchangerInterfaceTL(; initial_pressure_Pa=2.9e5,
            initial_temperature_K=320), false; mass_flow=0.5)
        @test liquid_outputs[7] ≈ 330 atol = 1e-3
        @test 4170 < liquid_outputs[3] / liquid_outputs[1] < 4200
        sd_liquid = interface_network_outputs(SpecificDissipationHeatExchangerInterfaceTL(;
            initial_pressure_Pa=2.9e5, initial_temperature_K=320), false; mass_flow=0.5)
        @test 4.17 < sd_liquid[3] < 4.2
        @test sd_liquid[4] ≈ sd_liquid[1] rtol = 1e-14
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}("type" => "heat_exchanger_interface_tl",
            "loss_spec" => "haaland", "heat_spec" => "gnielinski", "volume_m3" => 0.02))
        @test component isa ThermalLiquidHeatExchangerInterface
        @test component.volume_m3 == 0.02
        @test component.flow.loss_spec === :haaland
        gas = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "specific_dissipation_heat_exchanger_interface_g", "threshold_kg_s" => 1e-5))
        @test gas isa GasHeatExchangerInterface
        @test gas.threshold_kg_s == 1e-5
    end
end
