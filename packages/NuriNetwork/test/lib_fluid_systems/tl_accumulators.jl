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

    @testset "2. 축압기 압력과 시작 상태" begin
        component = GasChargedAccumulatorTL(; precharge_gauge_Pa=1e6, initial_pressure_Pa=2e6)
        V, T = NuriNetwork.initial_states(component)
        precharge = 1e6 + fluid.atmospheric_pressure_Pa
        @test precharge * (8e-3 / (8e-3 - V))^1.4 ≈ 2e6 rtol = 1e-12
        @test T == 293.15
        # 위 멈춤에서 채우는 흐름: p_A = p_s + (V − V_C) K_d ṁ/ρ.
        V_stop = 8e-3 - 4e-5 + 1e-6
        static, _ = NuriNetwork.tl_accumulator_static_pressure(
            NuriNetwork.with_domain_parameters(component, (fluid, fluid, nothing)), V_stop)
        density = property(NuriNetwork.tl_density, 300.0, static)
        flow = 0.3
        residual, _ = tl_storage_residual(component, [static, 300.0, 300.0, flow, 0.0, 300.0, 0.0], [V_stop, 300.0],
            Float64[])
        @test residual[4] ≈ -1e-6 * 1e10 * flow / density rtol = 1e-12
        # 비우는 흐름에는 위 멈춤 감쇠가 없다.
        residual, _ = tl_storage_residual(component, [static, 300.0, 300.0, -flow, 0.0, 300.0, 0.0], [V_stop, 300.0],
            Float64[])
        @test abs(residual[4]) < 1e-6
    end

    @testset "3. 질량·에너지 식" begin
        component = GasChargedAccumulatorTL(; precharge_gauge_Pa=1e6)
        V = 3e-3
        T = 310.0
        flow = 0.4
        energy = 6e5
        heat = -2e3
        pressure, slope = NuriNetwork.tl_accumulator_static_pressure(
            NuriNetwork.with_domain_parameters(component, (fluid, fluid, nothing)), V)
        rates, _ = tl_storage_derivatives(component, [pressure, T, T, flow, energy, T, heat], [V, T], Float64[])
        ρ = property(NuriNetwork.tl_density, T, pressure)
        u = property(NuriNetwork.tl_internal_energy, T, pressure)
        β = property(NuriNetwork.tl_bulk_modulus, T, pressure)
        α = property(NuriNetwork.tl_expansion, T, pressure)
        c_p = property(NuriNetwork.tl_specific_heat, T, pressure)
        h = u + pressure / ρ
        # 질량: ρ V (S V̇/β − α Ṫ) + ρ V̇ = ṁ. 에너지: d(ρ u V)/dt = Φ + Q.
        @test ρ * V * (slope * rates[1] / β - α * rates[2]) + ρ * rates[1] ≈ flow rtol = 1e-10
        @test V * (slope * rates[1] * (ρ * h / β - T * α) + rates[2] * ρ * (c_p - h * α)) + ρ * u * rates[1] ≈
            energy + heat rtol = 1e-10
        # 탱크: Ṁ = Σ ṁ, M c_p Ṫ = Σ Φ − h Σ ṁ + Q, 출력 (V = M/ρ, L, T).
        tank = TankTL(; inlet_heights_m=[0.1, 0.2], inlet_areas_m2=[0.01, 0.01], tank_area_m2=0.5)
        P = fluid.atmospheric_pressure_Pa
        z = [P, T, P, T, T, 0.5, 7e5, T, -0.2, -2.5e5, T, 1e3]
        ρ = property(NuriNetwork.tl_density, T, P)
        mass = 0.4 * ρ
        rates, outputs = tl_storage_derivatives(tank, z, [mass, T], Float64[])
        h = property(NuriNetwork.tl_internal_energy, T, P) + P / ρ
        c_p = property(NuriNetwork.tl_specific_heat, T, P)
        @test rates[2] ≈ (7e5 - 2.5e5 + 1e3 - h * 0.3) / (mass * c_p) rtol = 1e-12
        @test rates[1] ≈ 0.3 rtol = 1e-12
        @test outputs ≈ [0.4, 0.8, T] rtol = 1e-12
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
        for (x, z) in (([3e-3, 310.0], [2.5e6, 330.0, 310.0, 0.4, 5e5, 329.0, -1e3]),
                ([2e-3, 300.0], [1.9e6, 300.0, 305.0, -0.4, -4e5, 300.5, 1e3]))
            @test isempty(tl_storage_jacobian_mismatches(component, z, x, Float64[]))
        end
        # 위 멈춤 안 (감쇠 있음). V_dead를 크게 두어 압력이 표 범위 안에 있게 한다 (차분 반올림 잡음도 작다).
        stop_component = GasChargedAccumulatorTL(; precharge_gauge_Pa=1e6, dead_volume_m3=3e-3)
        @test isempty(tl_storage_jacobian_mismatches(stop_component, [4.4e6, 300.0, 300.0, 0.3, 4e5, 301.0, 0.0],
            [5.001e-3, 300.0], Float64[]))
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
