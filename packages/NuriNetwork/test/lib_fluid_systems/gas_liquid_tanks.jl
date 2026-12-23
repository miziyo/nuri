# 작업 504c 기체-액체 탱크 (Tank (G-IL), Tank (G-TL))의 매개변수, 포트 식, 질량·에너지 식, 빈 탱크 모드,
# 야코비안, 시험 모델을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "gas_liquid_tanks_fixtures.jl"))
using .GasLiquidTanksFixtures

# 포트 분야에 맞는 기본 물성. 열 포트는 물성이 없다.
function gas_liquid_port_parameters(component)
    return map(NuriNetwork.port_domains(component)) do domain
        if domain === Gas || domain === GasEnergy
            return NuriNetwork.DEFAULT_GAS
        end
        if domain === IsothermalLiquid
            return NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
        end
        if domain === ThermalLiquid || domain === ThermalLiquidEnergy
            return NuriNetwork.DEFAULT_THERMAL_LIQUID
        end
        return nothing
    end
end

# 부품 하나의 국소 보기. z = (포트 절점 …, 내부 미지수 …), x = 상태.
function gas_liquid_view(component, z)
    ports = length(NuriNetwork.port_domains(component))
    component = NuriNetwork.with_domain_parameters(component, gas_liquid_port_parameters(component))
    states = NuriNetwork.component_states(component)
    view = NuriNetwork.LocalView(collect(1:ports), (ports + 1):length(z), 1:states, 1:0, 1:2, 1:1)
    return component, view
end

function gas_liquid_residual(component, z, x)
    component, view = gas_liquid_view(component, z)
    N = length(z)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), 0)
    return residual, jacobian
end

function gas_liquid_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = gas_liquid_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        # 기체 포트 출구 온도 식의 ṁ 기울기는 작아서 (~4e-3) 1e-7 차분은 반올림 잡음이 크다.
        h = 1e-6 * max(1.0, abs(z[k]))
        residual_plus, _ = gas_liquid_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = gas_liquid_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

function gas_liquid_derivatives(component, z, x; mode=0)
    component, view = gas_liquid_view(component, z)
    dx = zeros(length(x))
    y = zeros(2)
    guard = zeros(1)
    point = NuriNetwork.NetworkPoint(z, x, Float64[], 0.0)
    NuriNetwork.state_derivatives!(dx, component, view, point, mode)
    NuriNetwork.component_outputs!(y, component, view, point, mode)
    NuriNetwork.guards!(guard, component, view, point, mode)
    return dx, y, guard[1]
end

@testset "504c. 기체-액체 탱크" begin
    gas = NuriNetwork.DEFAULT_GAS
    liquid = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
    water = NuriNetwork.DEFAULT_THERMAL_LIQUID
    property(f, T, p) = f(water, T, p).value
    R = NuriNetwork.specific_gas_constant(gas.model)
    c_p = gas.model.specific_heat_J_kgK
    two_inlets = (inlet_heights_m=[0.1, 0.0], inlet_areas_m2=[1e-3, 2e-3], tank_area_m2=0.5, total_volume_m3=2.0,
        initial_volume_m3=0.5)

    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError TankGIL(; total_volume_m3=1, initial_volume_m3=1)
        @test_throws ArgumentError TankGIL(; gas_inlet_areas_m2=[0.01])
        @test_throws ArgumentError TankGIL(; gas_inlet_areas_m2=[0.01, 0])
        @test_throws ArgumentError TankGIL(; initial_pressure_Pa=0)
        @test_throws ArgumentError TankGTL(; initial_liquid_temperature_K=0)
        tank = TankGIL(; two_inlets...)
        @test NuriNetwork.port_domains(tank) ==
            (Gas, GasEnergy, Gas, GasEnergy, IsothermalLiquid, IsothermalLiquid, Thermal)
        @test NuriNetwork.component_internals(tank) == 9
        @test NuriNetwork.component_states(tank) == 3
        tl_tank = TankGTL(; two_inlets...)
        @test NuriNetwork.port_domains(tl_tank) == (Gas, GasEnergy, Gas, GasEnergy, ThermalLiquid,
            ThermalLiquidEnergy, ThermalLiquid, ThermalLiquidEnergy, Thermal, Thermal)
        @test NuriNetwork.component_internals(tl_tank) == 14
        @test NuriNetwork.component_states(tl_tank) == 4
        @test NuriNetwork.initial_states(tank) ≈ [101325, 293.15, NuriNetwork.liquid_density(liquid, 101325) * 0.5]
    end

    @testset "2. 포트 식" begin
        tank = TankGIL(; two_inlets...)
        p = 2e5
        T = 310.0
        ρ_L = NuriNetwork.liquid_density(liquid, p)
        M = 0.6 * ρ_L
        level = 0.6 / 0.5
        # 액체 포트 A2 (높이 0.1, 들어옴), B2 (바닥, 나감): p_i = p + ρ_L g (L − h_i) − [ṁ < 0] ṁ²/(2 ρ_L A²).
        p_A2 = p + ρ_L * 9.81 * (level - 0.1)
        flow = -1.5
        p_B2 = p + ρ_L * 9.81 * level - flow^2 / (2 * ρ_L * 4e-6)
        z = [p, T, p, T, p_A2, p_B2, T, 0.0, 0.0, T, 0.0, 0.0, T, 0.8, flow, 0.0]
        residual, _ = gas_liquid_residual(tank, z, [p, T, M])
        @test abs(residual[14]) < 1e-8
        @test abs(residual[15]) < 1e-8
        # 기체 포트 압력은 p, 열 포트 온도는 T다.
        @test abs(residual[8]) < 1e-9
        @test abs(residual[11]) < 1e-9
        @test abs(residual[16]) < 1e-12
        residual, _ = gas_liquid_residual(tank, setindex!(copy(z), p + 50.0, 3), [p, T, M])
        @test residual[11] ≈ 50.0
    end

    @testset "3. 질량·에너지 식 (G-IL)" begin
        tank = TankGIL(; two_inlets...)
        p = 2.5e5
        T = 330.0
        ρ_L = NuriNetwork.liquid_density(liquid, p)
        M = 0.6 * ρ_L
        gas_flows = (0.02, -0.01)
        gas_energy = (9e3, -4.5e3)
        liquid_flows = (0.8, -0.3)
        heat = -200.0
        z = [p, 340.0, p, T, p, p, T, gas_flows[1], gas_energy[1], T, gas_flows[2], gas_energy[2], T,
            liquid_flows..., heat]
        rates, outputs, guard = gas_liquid_derivatives(tank, z, [p, T, M])
        V_L = M / ρ_L
        V_G = 2.0 - V_L
        ρ = NuriNetwork.gas_density(gas, T, p)
        h = NuriNetwork.gas_enthalpy(gas, T)
        compliance = V_L * NuriNetwork.liquid_density_derivative(liquid, p) / ρ_L
        Ṁ_L = sum(liquid_flows)
        # 기체 질량: d(ρ V_G)/dt = Σ ṁ_G, V̇_G = c ṗ − Ṁ_L/ρ_L.
        V̇_G = compliance * rates[1] - Ṁ_L / ρ_L
        @test V_G * (ρ / p * rates[1] - ρ / T * rates[2]) + ρ * V̇_G ≈ sum(gas_flows) rtol = 1e-10
        # 기체 에너지: dU/dt + p V̇_G + C_0 Ṫ = ΣΦ + Q, U = (ρ h − p) V_G, C_0 = c_v ρ(p₀, T₀) A·1 mm (Simscape 기록).
        C_0 = (c_p - R) * NuriNetwork.gas_density(gas, tank.initial_temperature_K, tank.initial_pressure_Pa) * 0.5e-3
        U̇ = V_G * ((h / (R * T) - 1) * rates[1] + ρ * (c_p - h / T) * rates[2]) + (ρ * h - p) * V̇_G
        @test U̇ + p * V̇_G + C_0 * rates[2] ≈ sum(gas_energy) + heat rtol = 1e-10
        @test rates[3] ≈ Ṁ_L rtol = 1e-12
        @test outputs ≈ [V_L, V_L / 0.5] rtol = 1e-12
        @test guard ≈ -M
        # 빈 탱크 모드: Ṁ_L = 0이고 감시 함수는 Σ ṁ_L이다.
        rates, _, guard = gas_liquid_derivatives(tank, z, [p, T, 0.0]; mode=1)
        @test rates[3] == 0.0
        @test guard ≈ Ṁ_L
    end

    @testset "4. 질량·에너지 식 (G-TL)" begin
        tank = TankGTL(; two_inlets...)
        p = 2.5e5
        T = 330.0
        T_L = 310.0
        ρ_L = property(NuriNetwork.tl_density, T_L, p)
        M = 0.6 * ρ_L
        gas_flows = (0.02, -0.01)
        gas_energy = (9e3, -4.5e3)
        liquid_flows = (0.8, -0.3)
        liquid_energy = (2.5e5, -0.9e5)
        heats = (-200.0, 1e3)
        z = [p, 340.0, p, T, p, T_L, p, T_L, T, T_L, gas_flows[1], gas_energy[1], T, gas_flows[2], gas_energy[2], T,
            liquid_flows[1], liquid_energy[1], T_L, liquid_flows[2], liquid_energy[2], T_L, heats...]
        rates, outputs, _ = gas_liquid_derivatives(tank, z, [p, T, M, T_L])
        V_L = M / ρ_L
        V_G = 2.0 - V_L
        level = V_L / 0.5
        β = property(NuriNetwork.tl_bulk_modulus, T_L, p)
        α = property(NuriNetwork.tl_expansion, T_L, p)
        c_p_L = property(NuriNetwork.tl_specific_heat, T_L, p)
        h_L = property(NuriNetwork.tl_internal_energy, T_L, p) + p / ρ_L
        ρ = NuriNetwork.gas_density(gas, T, p)
        h = NuriNetwork.gas_enthalpy(gas, T)
        Ṁ_L = sum(liquid_flows)
        # V̇_G = V_L (ṗ/β − α Ṫ_L) − Ṁ_L/ρ_L.
        V̇_G = V_L * (rates[1] / β - α * rates[4]) - Ṁ_L / ρ_L
        @test V_G * (ρ / p * rates[1] - ρ / T * rates[2]) + ρ * V̇_G ≈ sum(gas_flows) rtol = 1e-10
        C_0 = (c_p - R) * NuriNetwork.gas_density(gas, tank.tank.initial_temperature_K, tank.tank.initial_pressure_Pa) *
            0.5e-3
        U̇ = V_G * ((h / (R * T) - 1) * rates[1] + ρ * (c_p - h / T) * rates[2]) + (ρ * h - p) * V̇_G
        @test U̇ + p * V̇_G + C_0 * rates[2] ≈ sum(gas_energy) + heats[1] rtol = 1e-10
        # 액체 에너지: −T α V ṗ + c_p (M + ρ A·1 mm) Ṫ_L = Q₂ + ΣΦ + Σ ṁ_i g (h_i − L) − h_L Σ ṁ.
        gravity_work = 9.81 * (liquid_flows[1] * (0.1 - level) + liquid_flows[2] * (0.0 - level))
        @test -T_L * α * V_L * rates[1] + c_p_L * (M + ρ_L * 0.5e-3) * rates[4] ≈
            heats[2] + sum(liquid_energy) + gravity_work - h_L * Ṁ_L rtol = 1e-10
        @test rates[3] ≈ Ṁ_L rtol = 1e-12
        @test outputs ≈ [V_L, level] rtol = 1e-12
    end

    @testset "5. 야코비안" begin
        tank = TankGIL(; two_inlets...)
        p = 2e5
        x = [p, 320.0, 0.6 * NuriNetwork.liquid_density(liquid, p)]
        z = [2.0001e5, 330.0, 1.9999e5, 318.0, 2.1e5, 2.05e5, 321.0, 0.03, 1.3e4, 329.0, -0.02, -8e3, 320.5,
            0.7, -0.9, 150.0]
        @test isempty(gas_liquid_jacobian_mismatches(tank, z, x))
        tl_tank = TankGTL(; two_inlets...)
        x = [p, 320.0, 0.6 * property(NuriNetwork.tl_density, 305.0, p), 305.0]
        z = [2.0001e5, 330.0, 1.9999e5, 318.0, 2.1e5, 330.0, 2.05e5, 303.0, 321.0, 306.0, 0.03, 1.3e4, 329.0,
            -0.02, -8e3, 320.5, 0.7, 2.6e5, 329.0, -0.9, -2.8e5, 304.0, 150.0, -40.0]
        @test isempty(gas_liquid_jacobian_mismatches(tl_tank, z, x))
    end

    @testset "6. 시험 모델과 기준해" begin
        for name in GAS_LIQUID_TANKS_MODELS
            reference = gas_liquid_tanks_reference(name)
            result = simulate(build_gas_liquid_tanks_system(name),
                BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=GAS_LIQUID_TANKS_END_S,
                n_steps=GAS_LIQUID_TANKS_STEPS)
            @test gas_liquid_tanks_relative_error(result.outputs["net"], reference.outputs) < 1e-8
        end
    end
end
