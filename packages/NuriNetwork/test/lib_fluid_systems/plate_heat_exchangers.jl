# 작업 508c 판 열교환기 (TL-TL)의 시험:
# 기하, 압력 손실 식 (층류·난류·섞음, 마찰 계수 상수), 야코비안 (차분 비교), 회로망 정상 상태 (에너지 보존,
# 포트 압력 손실 = 식), 케이스 파일.
using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Test

# 조립 블록 하나의 잔차와 야코비안. z = (절점 값 8개, 내부 미지수), x = 상태.
function plate_residual(component, z, x)
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:8), 9:N, 1:length(x), 1:0, 1:2, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), 0)
    return residual, jacobian
end

function plate_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = plate_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus, _ = plate_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = plate_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    # 508a 시험과 같은 허용 (나가는 온도 행의 차분 잡음 바닥).
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-6 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 쪽 하나의 (절점 4개, 내부 7개, 상태 2개) 시험값. flow > 0이면 A로 들어와 B로 나간다.
function plate_side_values(flow, temperature_K)
    nodes = [1.0e5 + 3, temperature_K, 1.0e5 - 3, 300.0]
    internals = [flow, 4e5 * flow, temperature_K - 1, -flow, -4e5 * flow, 301.0, -500.0]
    return nodes, internals, [1.0e5, 310.0]
end

# 쪽 회로: 입구 저장조 → 유량원 → 블록 A … B → 출구 저장조 (면적 100 m²). A, B 절점에 압력 감지기.
function add_plate_side!(network, side, mass_flow, temperature_K)
    add_component!(network, "water$side", ThermalLiquidSettingsTL(NuriNetwork.DEFAULT_THERMAL_LIQUID), "s$side")
    add_component!(network, "ra$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=101325.0,
        reservoir_temperature_K=temperature_K, area_m2=100), "s$side")
    add_component!(network, "src$side", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
        area_m2=100), "s$side", "a$side")
    add_component!(network, "rb$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=91325.0,
        reservoir_temperature_K=temperature_K, area_m2=100), "b$side")
    return nothing
end

# 정상 상태 (Q₁, Q₂, p_A1, p_B1, p_A2, p_B2).
function plate_steady_outputs(component; flows=(0.1, 0.1), t_end=3000.0)
    network = PhysicalNetwork()
    add_plate_side!(network, 1, flows[1], 333.15)
    add_plate_side!(network, 2, flows[2], 293.15)
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    for node in ("a1", "b1", "a2", "b2")
        add_component!(network, "p_$node", PressureTemperatureSensorTL(), node)
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10); t_end=t_end, n_steps=4)
    return result.outputs["net"][:, end]
end

@testset "508c. 판 열교환기 (TL-TL)" begin
    @testset "1. 기하와 매개변수" begin
        geometry = plate_geometry()
        @test geometry.volume_m3 ≈ 13 * 5e-3 * 1 * 0.5
        @test geometry.area_m2 ≈ 13 * 5e-3 * 0.5
        @test geometry.transfer_area_m2 ≈ 1.17 * 25 * 0.5
        @test geometry.hydraulic_diameter_m ≈ 2 * 5e-3 / 1.17
        chevron = plate_geometry(; corrugation=:chevron_geometry, depth_pitch_ratio=0.28)
        x = π * 0.28
        @test chevron.enlargement_factor ≈ (1 + sqrt(1 + x^2) + 4 * sqrt(1 + x^2 / 2)) / 6
        component = PlateHeatExchangerTLTL(; side_2_loss_spec=:friction_factor, side_2_heat_spec=:colburn)
        @test component isa TwoFluidHeatExchanger
        @test NuriNetwork.port_domains(component) == (NuriNetwork.TL_TWO_PORTS..., NuriNetwork.TL_TWO_PORTS...)
        @test component.side_1.flow.loss_spec === :martin
        @test component.side_2.flow.loss_spec === :friction_factor
        @test component.side_2.flow.heat_spec === :colburn
        @test component.transfer.entu.flow_arrangement === :counter
        @test_throws ArgumentError PlateHeatExchangerTLTL(; flow_arrangement=:cross)
        @test_throws ArgumentError PlateHeatExchangerTLTL(; plate_count=1)
        @test_throws ArgumentError PlateHeatExchangerTLTL(; side_1_loss_spec=:haaland)
    end

    @testset "2. 압력 손실 식" begin
        flow = PlateHeatExchangerTLTL().side_1.flow
        ρ, μ = 990.0, 6e-4
        D, S, L = flow.hydraulic_diameter_m, flow.area_m2, flow.length_m
        reynolds_flow(re) = re * μ * S / D
        loss(m) = heat_exchanger_pressure_loss(flow, m, ρ, μ)
        # 층류 (Re ≤ 100): Δp는 ṁ에 비례하고 홀함수다.
        @test loss(reynolds_flow(50)) ≈ 2 * loss(reynolds_flow(25)) rtol = 1e-12
        @test loss(-reynolds_flow(50)) ≈ -loss(reynolds_flow(50)) rtol = 1e-12
        # 층류 계수 = Martin 층류 극한 f Re + 다기관 ξ Re_l (S/S_port)² D / L.
        laminar_constant = NuriNetwork.plate_martin_laminar_constant(flow.chevron_angle_rad)
        manifold = flow.manifold_loss_coefficient * (S / flow.port_area_m2)^2 * D / L
        m = reynolds_flow(40)
        @test loss(m) ≈ (laminar_constant + manifold * 100) * μ * L * m / (2ρ * D^2 * S) rtol = 1e-12
        # 난류 (Re ≥ 200): Δp = (f_M(Re) L/D + ξ (S/S_port)²) ṁ|ṁ| / (2 ρ S²).
        m = reynolds_flow(600)
        friction = NuriNetwork.plate_martin_friction(600.0, flow.chevron_angle_rad)
        @test loss(m) ≈ (friction * L / D + flow.manifold_loss_coefficient * (S / flow.port_area_m2)^2) * m^2 /
                        (2ρ * S^2) rtol = 1e-12
        # 섞는 구간 끝에서 이어진다.
        for re in (100.0, 200.0)
            @test loss(reynolds_flow(re) * (1 + 1e-9)) ≈ loss(reynolds_flow(re) * (1 - 1e-9)) rtol = 1e-7
        end
        # 마찰 계수 상수: Δp = (f L/D + ξ (S/S_port)²) ṁ √(ṁ² + ṁ_l²) / (2 ρ S²).
        constant = PlateHeatExchangerTLTL(; side_1_loss_spec=:friction_factor).side_1.flow
        m = reynolds_flow(30)
        @test heat_exchanger_pressure_loss(constant, m, ρ, μ) ≈ (1.7 * L / D + manifold * L / D) * m *
              sqrt(m^2 + reynolds_flow(100)^2) / (2ρ * S^2) rtol = 1e-12
    end

    @testset "3. 야코비안 (차분 비교)" begin
        water = NuriNetwork.DEFAULT_THERMAL_LIQUID
        for keywords in ((;), (; side_1_loss_spec=:friction_factor, side_2_heat_spec=:colburn),
            (; flow_arrangement=:parallel, plate_resistance=true))
            component = NuriNetwork.with_domain_parameters(PlateHeatExchangerTLTL(; keywords...),
                ntuple(_ -> water, 8))
            # 층류, 섞는 구간 (Re ≈ 150), 난류.
            for (flow_1, flow_2) in ((0.02, -0.03), (0.33, 0.25), (1.5, -2.0))
                nodes_1, internals_1, states_1 = plate_side_values(flow_1, 330.0)
                nodes_2, internals_2, states_2 = plate_side_values(flow_2, 295.0)
                z = [nodes_1; nodes_2; internals_1; internals_2; 328.0; 297.0]
                mismatches = plate_jacobian_mismatches(component, z, [states_1; states_2])
                isempty(mismatches) || println(keywords, " ", flow_1, " ", mismatches)
                @test isempty(mismatches)
            end
        end
    end

    @testset "4. 회로망 정상 상태: 에너지 보존, 포트 압력 손실 = 식" begin
        component = PlateHeatExchangerTLTL()
        y = plate_steady_outputs(component)
        @test y[1] < 0
        @test y[1] + y[2] ≈ 0 atol = 1e-6 * abs(y[1])
        # 쪽 1 압력 손실 (Re ≈ 45, 층류)이 회로망에서 0보다 크고 Simscape 기본 조건 (4.39 Pa) 근처다.
        @test 3.0 < y[3] - y[4] < 6.0
        # 대향류가 평행류보다 열을 많이 옮긴다.
        parallel = plate_steady_outputs(PlateHeatExchangerTLTL(; flow_arrangement=:parallel))
        @test abs(parallel[1]) < abs(y[1])
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}("type" => "plate_heat_exchanger_tl_tl",
            "plate_count" => 40, "corrugation" => "chevron_geometry", "flow_arrangement" => "parallel",
            "side_2_loss_spec" => "friction_factor", "side_1_fouling_m2K_W" => 2e-4))
        @test component isa TwoFluidHeatExchanger
        @test component.transfer.entu.flow_arrangement === :parallel
        @test component.side_2.flow.loss_spec === :friction_factor
        @test component.transfer.entu.fouling_m2K_W[1] == 2e-4
        @test component.side_1.volume_m3 ≈ 20.5 * 5e-3 * 0.5
    end
end
