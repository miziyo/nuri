# 작업 504b 축압기·탱크 (TL)의 매개변수, 압력-부피 관계, 질량·에너지 식, 탱크 포트 압력, 야코비안, 시험 모델을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "tl_accumulators_fixtures.jl"))
using .TLAccumulatorsFixtures

# 부품 하나의 잔차와 야코비안. z = (포트 절점 …, 내부 미지수 …), x = 상태, u = 입력.
function tl_storage_view(component, z, u)
    ports = length(NuriNetwork.port_domains(component))
    fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    parameters = ntuple(i -> NuriNetwork.port_domains(component)[i] === Thermal ? nothing : fluid, ports)
    component = NuriNetwork.with_domain_parameters(component, parameters)
    view = NuriNetwork.LocalView(collect(1:ports), (ports + 1):length(z), 1:2, 1:length(u), 1:3, 1:0)
    return component, view
end

function tl_storage_residual(component, z, x, u)
    component, view = tl_storage_view(component, z, u)
    N = length(z)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, u, 0.0), nothing)
    return residual, jacobian
end

function tl_storage_jacobian_mismatches(component, z, x, u)
    N = length(z)
    _, jacobian = tl_storage_residual(component, z, x, u)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus, _ = tl_storage_residual(component, setindex!(copy(z), z[k] + h, k), x, u)
        residual_minus, _ = tl_storage_residual(component, setindex!(copy(z), z[k] - h, k), x, u)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

function tl_storage_derivatives(component, z, x, u)
    component, view = tl_storage_view(component, z, u)
    dx = zeros(2)
    y = zeros(3)
    point = NuriNetwork.NetworkPoint(z, x, u, 0.0)
    NuriNetwork.state_derivatives!(dx, component, view, point, nothing)
    NuriNetwork.component_outputs!(y, component, view, point, nothing)
    return dx, y
end

@testset "504b. 축압기·탱크 (TL)" begin
    fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    property(f, T, p) = f(fluid, T, p).value

    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError GasChargedAccumulatorTL(; precharge_gauge_Pa=-1)
        @test_throws ArgumentError GasChargedAccumulatorTL(; damping_Pa_s_m6=-1)
        @test_throws ArgumentError GasChargedAccumulatorTL(; dead_volume_m3=1)
        @test_throws ArgumentError TankTL(; initial_temperature_K=0)
        @test NuriNetwork.port_domains(GasChargedAccumulatorTL()) == (ThermalLiquid, ThermalLiquidEnergy, Thermal)
        @test NuriNetwork.port_domains(TankTL(; inlet_heights_m=[0.1, 0.2], inlet_areas_m2=[0.01, 0.01])) ==
            (ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid, ThermalLiquidEnergy, Thermal)
        @test NuriNetwork.component_internals(TankTL(; inlet_heights_m=[0.1, 0.2], inlet_areas_m2=[0.01, 0.01])) == 7
        @test NuriNetwork.component_inputs(TankTL(; pressure_spec=:input)) == 1
        @test NuriNetwork.component_outputs(TankTL()) == 3
    end

    @testset "2. 축압기 압력, 부피와 시작 상태" begin
        component = GasChargedAccumulatorTL(; precharge_gauge_Pa=1e6, initial_pressure_Pa=2e6)
        @test NuriNetwork.initial_states(component) == [2e6, 293.15]
        component = NuriNetwork.with_domain_parameters(component, (fluid, fluid, nothing))
        precharge = 1e6 + fluid.atmospheric_pressure_Pa
        density = property(NuriNetwork.tl_density, 300.0, 2e6)
        # 기체 구간: p_pr (V_T/(V_T − V))^k = p_L, S = k p_L/V_G.
        V, S = NuriNetwork.tl_accumulator_liquid_volume(component, 2e6, 0.0, density)
        @test precharge * (8e-3 / (8e-3 - V))^1.4 ≈ 2e6 rtol = 1e-12
        @test S ≈ 1.4 * 2e6 / (8e-3 - V) rtol = 1e-12
        # 위 멈춤 (채우는 흐름): p_G(V) + (V − V_C)(K_s + K_d ṁ/ρ) = p_L. V_dead 3e-3이면 p_G(V_C) ≈ 4.35 MPa다.
        flow = 0.3
        p_L = 5e6
        stop_component = NuriNetwork.with_domain_parameters(
            GasChargedAccumulatorTL(; precharge_gauge_Pa=1e6, dead_volume_m3=3e-3), (fluid, fluid, nothing))
        density = property(NuriNetwork.tl_density, 300.0, p_L)
        V, S = NuriNetwork.tl_accumulator_liquid_volume(stop_component, p_L, flow, density)
        V_C = 5e-3
        stop = 1e10 + 1e10 * flow / density
        @test V > V_C
        @test precharge * (8e-3 / (8e-3 - V))^1.4 + (V - V_C) * stop ≈ p_L rtol = 1e-12
        @test S ≈ 1.4 * precharge * (8e-3 / (8e-3 - V))^1.4 / (8e-3 - V) + stop rtol = 1e-10
        # 아래 멈춤 (비우는 흐름): p_G(V) + V (K_s − K_d ṁ/ρ) = p_L.
        p_L = 0.5e6
        density = property(NuriNetwork.tl_density, 300.0, p_L)
        V, _ = NuriNetwork.tl_accumulator_liquid_volume(component, p_L, -flow, density)
        @test V < 0
        @test precharge * (8e-3 / (8e-3 - V))^1.4 + V * (1e10 + 1e10 * flow / density) ≈ p_L rtol = 1e-12
        # 시작 압력이 없으면 시작 부피의 정적 압력이다.
        by_volume = GasChargedAccumulatorTL(; precharge_gauge_Pa=1e6, initial_liquid_volume_m3=1e-3)
        @test NuriNetwork.initial_states(by_volume)[1] ≈ precharge * (8e-3 / 7e-3)^1.4 rtol = 1e-12
        # 포트 압력 p_A = p_L.
        residual, _ = tl_storage_residual(component, [2e6 + 30.0, 300.0, 300.0, flow, 0.0, 300.0, 0.0], [2e6, 300.0],
            Float64[])
        @test residual[4] ≈ 30.0
    end

    @testset "3. 질량·에너지 식" begin
        component = GasChargedAccumulatorTL(; precharge_gauge_Pa=1e6)
        pressure = 2.5e6
        T = 310.0
        flow = 0.4
        energy = 6e5
        heat = -2e3
        rates, _ = tl_storage_derivatives(component, [pressure, T, T, flow, energy, T, heat], [pressure, T], Float64[])
        ρ = property(NuriNetwork.tl_density, T, pressure)
        u = property(NuriNetwork.tl_internal_energy, T, pressure)
        β = property(NuriNetwork.tl_bulk_modulus, T, pressure)
        α = property(NuriNetwork.tl_expansion, T, pressure)
        c_p = property(NuriNetwork.tl_specific_heat, T, pressure)
        h = u + pressure / ρ
        V, S = NuriNetwork.tl_accumulator_liquid_volume(
            NuriNetwork.with_domain_parameters(component, (fluid, fluid, nothing)), pressure, flow, ρ)
        # 질량: ρ V (ṗ/β − α Ṫ) + ρ ṗ/S = ṁ. 에너지: V (ṗ (ρh/β − Tα) + Ṫ ρ (c_p − hα)) + ρ h ṗ/S = Φ + Q.
        @test ρ * V * (rates[1] / β - α * rates[2]) + ρ * rates[1] / S ≈ flow rtol = 1e-10
        @test V * (rates[1] * (ρ * h / β - T * α) + rates[2] * ρ * (c_p - h * α)) + ρ * h * rates[1] / S ≈
            energy + heat rtol = 1e-10
        # 탱크: Ṁ = Σ ṁ, (M + ρ A 1 mm) (∂u/∂T) Ṫ = Σ Φ + Q − (h + g L) Σ ṁ, 출력 (V = M/ρ, L, T).
        tank = TankTL(; inlet_heights_m=[0.1, 0.2], inlet_areas_m2=[0.01, 0.01], tank_area_m2=0.5)
        P = fluid.atmospheric_pressure_Pa
        z = [P, T, P, T, T, 0.5, 7e5, T, -0.2, -2.5e5, T, 1e3]
        ρ = property(NuriNetwork.tl_density, T, P)
        mass = 0.4 * ρ
        rates, outputs = tl_storage_derivatives(tank, z, [mass, T], Float64[])
        h = property(NuriNetwork.tl_internal_energy, T, P) + P / ρ
        u_T = NuriNetwork.tl_internal_energy(fluid, T, P).slope_T
        capacity = (mass + ρ * 0.5 * 1e-3) * u_T
        @test rates[2] ≈ (7e5 - 2.5e5 + 1e3 - (h + 9.81 * 0.8) * 0.3) / capacity rtol = 1e-12
        @test rates[1] ≈ 0.3 rtol = 1e-12
        @test outputs ≈ [0.4, 0.8, T] rtol = 1e-12
        # 표 부피의 1 mm 부피: 1차 보간.
        table_tank = TankTL(; volume_spec=:tabulated, level_table_m=[0, 2, 4], volume_table_m3=[0, 1, 3])
        @test NuriNetwork.tank_volume_at_level(table_tank.tank, 1e-3) ≈ 5e-4 rtol = 1e-12
    end

    @testset "4. 탱크 포트 압력" begin
        tank = TankTL(; inlet_heights_m=[0.1], inlet_areas_m2=[1e-3], pressure_spec=:specified, tank_pressure_Pa=2e5)
        T = 320.0
        level = 1.0
        density = property(NuriNetwork.tl_density, T, 2e5)
        mass = density * level
        static = 2e5 + density * 9.81 * (level - 0.1)
        residual, _ = tl_storage_residual(tank, [static, T, T, 0.5, 0.0, T, 0.0], [mass, T], Float64[])
        @test abs(residual[4]) < 1e-9
        flow = -0.7
        port = static - 200.0
        residual, _ = tl_storage_residual(tank, [port, T, T, flow, 0.0, T, 0.0], [mass, T], Float64[])
        @test residual[4] ≈ port - static + flow^2 / (2 * density * 1e-6) rtol = 1e-12
    end

    @testset "5. 야코비안" begin
        component = GasChargedAccumulatorTL(; precharge_gauge_Pa=1e6)
        for (x, z) in (([2.5e6, 310.0], [2.5e6, 330.0, 310.0, 0.4, 5e5, 329.0, -1e3]),
                ([1.9e6, 300.0], [1.9e6, 300.0, 305.0, -0.4, -4e5, 300.5, 1e3]))
            @test isempty(tl_storage_jacobian_mismatches(component, z, x, Float64[]))
        end
        tank = TankTL(; inlet_heights_m=[0.1, 0.4], inlet_areas_m2=[1e-3, 2e-3], tank_area_m2=1, pressure_spec=:input)
        z = [1.1e5, 330.0, 1.05e5, 310.0, 312.0, 0.4, 5e5, 329.0, -0.7, -3e5, 311.0, 2e3]
        @test isempty(tl_storage_jacobian_mismatches(tank, z, [495.0, 311.0], [1e5]))
    end

    @testset "6. 시험 모델과 기준해" begin
        reference = tl_accumulators_reference("C1")
        result = simulate(build_tl_accumulators_system("C1"), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
            t_end=TL_ACCUMULATORS_END_S, n_steps=TL_ACCUMULATORS_STEPS)
        @test tl_accumulators_relative_error(result.outputs["net"], reference.outputs) < 4e-8
    end
end
