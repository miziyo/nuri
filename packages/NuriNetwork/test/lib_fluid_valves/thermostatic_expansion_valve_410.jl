# 작업 410: Thermostatic Expansion Valve (2P).
# 기준값은 PC Simscape R2026a (물, Two-Phase Fluid Properties (2P) 기본값)의 정상 상태 값이다.
# A = 저장조 (p_A, 과냉), B = 저장조 p_B, S = 저장조 0.2 MPa (증기, 온도 T_bulb).
# Simscape 물 표의 포화 온도는 우리 표 (IAPWS)와 약 0.04 K 다르다. 그래서 감지 구 압력 p_bulb를 같게 맞춘다:
# 우리 표에서 p_sat(T) = p_bulb(Simscape)인 T를 S의 온도로 쓴다.

using NuriODE: BDF

const TXV_FLUID = NuriNetwork.DEFAULT_TWO_PHASE_FLUID

# 우리 표에서 p_sat(T) = p [Pa]인 온도 T [K] (이분법).
function txv_saturation_temperature(pressure_Pa)
    low_K = 300.0
    high_K = 500.0
    for _ in 1:100
        middle_K = (low_K + high_K) / 2
        if NuriNetwork.expansion_valve_saturation_pressure(TXV_FLUID, middle_K) < pressure_Pa
            low_K = middle_K
        else
            high_K = middle_K
        end
    end
    return (low_K + high_K) / 2
end

# 정상 상태 [ṁ (kg/s), 열림 비율]을 반환한다.
function run_expansion_valve(inlet_Pa, subcooling_K, outlet_Pa, bulb_K; valve=ThermostaticExpansionValve2P(),
        t_end=0.01)
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "a")
    inlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_Pa, energy_spec=:subcooling,
        reservoir_subcooling_K=subcooling_K)
    add_component!(network, "inlet", inlet, "a")
    add_component!(network, "sensor", FlowRateSensor2P(; energy_flow=false), "a", "a1")
    add_component!(network, "valve", valve, "a1", "b", "s")
    outlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_Pa, energy_spec=:quality,
        reservoir_quality=0.2)
    add_component!(network, "outlet", outlet, "b")
    bulb = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, energy_spec=:temperature,
        reservoir_temperature_K=bulb_K)
    add_component!(network, "bulb", bulb, "s")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    outputs = simulate(system, method; t_end, n_steps=2).outputs["net"]
    return outputs[:, end]
end

@testset "410. Thermostatic Expansion Valve (2P): Simscape 값" begin
    # (p_B, p_bulb, ṁ, 열림 비율), p_A = 1.5 MPa, 과냉 5 K.
    open_cases = (
        (0.3e6, 0.457363386e6, 1.0372492e-2),
        (0.25e6, 0.457363386e6, 1.0585674e-2),
    )
    for (outlet_Pa, bulb_Pa, mass_flow) in open_cases
        result = run_expansion_valve(1.5e6, 5.0, outlet_Pa, txv_saturation_temperature(bulb_Pa))
        @test result[1] ≈ mass_flow rtol = 2e-4
        @test result[2] == 1
    end
    # 중간 열림: Simscape는 Δp_s, Δp_n을 자기 포화 표로 계산한다. 표 차이로 1.6 % 안에서 맞는다.
    partial_cases = (
        (0.3e6, 0.377382560e6, 4.556355e-3, 0.43930419),
        (0.3e6, 0.399074261e6, 7.806013e-3, 0.75257441),
        (0.25e6, 0.327030913e6, 4.596308e-3, 0.43422573),
        (0.25e6, 0.346789993e6, 7.617232e-3, 0.71958515),
    )
    for (outlet_Pa, bulb_Pa, mass_flow, fraction) in partial_cases
        result = run_expansion_valve(1.5e6, 5.0, outlet_Pa, txv_saturation_temperature(bulb_Pa))
        @test result[1] ≈ mass_flow rtol = 2e-2
        @test result[2] ≈ fraction rtol = 2e-2
        # 중간 열림에서 ṁ = 열림 비율 × 완전 열림 ṁ (Simscape와 같은 성질).
        full = run_expansion_valve(1.5e6, 5.0, outlet_Pa, txv_saturation_temperature(0.457363386e6))
        @test result[1] ≈ result[2] * full[1] rtol = 1e-4
    end
    # 입구 밀도와 압력 차의 영향: ṁ ∝ √(ρ_A Δp) (p_B 0.25 MPa, 완전 열림).
    inlet_cases = (
        (1.5e6, 20.0, 1.0687340e-2),
        (1.5e6, 40.0, 1.0810967e-2),
        (1.0e6, 5.0, 8.293538e-3),
        (2.0e6, 5.0, 1.2406074e-2),
    )
    for (inlet_Pa, subcooling_K, mass_flow) in inlet_cases
        result = run_expansion_valve(inlet_Pa, subcooling_K, 0.25e6, txv_saturation_temperature(0.457363386e6))
        @test result[1] ≈ mass_flow rtol = 2e-4
    end
    # 닫힘 열림 비율 = f_leak S_nom/S_max (Simscape 7.5131e-7).
    closed = run_expansion_valve(1.5e6, 5.0, 0.3e6, txv_saturation_temperature(0.300000001e6))
    @test closed[2] ≈ 7.5131e-7 rtol = 1e-3
end

# 해석 야코비안을 중앙 차분과 비교한다. ṁ (~1e-3)과 압력 (~1e6)의 크기가 크게 달라 변수마다 간격
# 1e-6 max(|zᵢ|, 1)을 쓴다.
function check_expansion_valve_jacobian(valve, across_values, internals)
    z = vcat(across_values, internals)
    count = length(across_values)
    _, jacobian = valve_residual(valve, across_values; internals)
    for i in eachindex(z)
        step = 1e-6 * max(abs(z[i]), 1.0)
        upper_z = copy(z)
        lower_z = copy(z)
        upper_z[i] += step
        lower_z[i] -= step
        upper, _ = valve_residual(valve, upper_z[1:count]; internals=upper_z[count + 1:end])
        lower, _ = valve_residual(valve, lower_z[1:count]; internals=lower_z[count + 1:end])
        difference = (upper - lower) / (2 * step)
        @test Matrix(jacobian)[:, i] ≈ difference rtol = 1e-5 atol = 1e-9
    end
    return nothing
end

@testset "410. Thermostatic Expansion Valve (2P): 야코비안, 감지 구 동역학, 검사" begin
    valve = with_domain_parameters(ThermostaticExpansionValve2P(), (TXV_FLUID,))
    liquid_J_kg = NuriNetwork.two_phase_initial_energy(TXV_FLUID, 1.5e6, :temperature, 5.0; subcool_superheat=-1)
    outlet_J_kg = NuriNetwork.two_phase_energy_from_unorm(TXV_FLUID, 0.2, 0.3e6)
    bulb_K = txv_saturation_temperature(0.35e6)
    vapor_J_kg = NuriNetwork.two_phase_initial_energy(TXV_FLUID, 2e5, :temperature, bulb_K)
    across_values = [1.5e6, liquid_J_kg, 0.3e6, outlet_J_kg, 2e5, vapor_J_kg]
    check_expansion_valve_jacobian(valve, across_values, [4e-3, 3e3, -3e3, 8e5])
    # 감지 구 동역학: T_b가 τ로 T_S에 다가간다. 시작 T_b가 닫힘 쪽이면 처음에는 닫혀 있다.
    slow_valve = ThermostaticExpansionValve2P(; bulb_dynamics=true, bulb_time_constant_s=2.0,
        initial_bulb_temperature_K=400.0)
    early = run_expansion_valve(1.5e6, 5.0, 0.3e6, bulb_K; valve=slow_valve, t_end=0.01)
    settled = run_expansion_valve(1.5e6, 5.0, 0.3e6, bulb_K; valve=slow_valve, t_end=60.0)
    direct = run_expansion_valve(1.5e6, 5.0, 0.3e6, bulb_K)
    @test early[1] < 1e-7
    @test settled[1] ≈ direct[1] rtol = 1e-6
    @test_throws ArgumentError ThermostaticExpansionValve2P(; nominal_superheat_K=4)
    @test_throws ArgumentError ThermostaticExpansionValve2P(; maximum_heat_W=1e3)
    @test_throws ArgumentError ThermostaticExpansionValve2P(; leakage_fraction=1)
    @test_throws ArgumentError ThermostaticExpansionValve2P(; condenser_pressure_Pa=0.2e6)
    @test_throws ArgumentError ThermostaticExpansionValve2P(; capacity_spec=:table)
    # ṁ 지정: S_max/S_nom = ṁ_max/ṁ_nom.
    flow_valve = with_domain_parameters(ThermostaticExpansionValve2P(; capacity_spec=:mass_flow), (TXV_FLUID,))
    @test flow_valve.maximum_area_m2 / flow_valve.nominal_area_m2 ≈ 0.008 / 0.005 rtol = 1e-12
end
