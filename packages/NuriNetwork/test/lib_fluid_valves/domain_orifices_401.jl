# 작업 401: 분야별 Orifice (G, TL, MA, 2P)와 Flow Coefficient Parameterized Valve (TL).
# 이 블록은 면적을 정한 뒤 국부 조임으로 평가를 넘긴다. 그래서 같은 면적의 국부 조임과 결과가 같아야 한다.

using NuriODE: BDF

# 분야별 시험 망: 입구 저장조 → 유량 센서 → 시험 조임 → 2포트 체적실 (열 저항, 열 질량) → 고정 국부 조임 → 대기 저장조.
function domain_orifice_network(domain, element)
    network = PhysicalNetwork()
    if domain === :G
        add_component!(network, "inlet", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=3e5, area_m2=1e-3), "n0")
        add_component!(network, "sensor", FlowRateSensorG(; energy_flow=false), "n0", "n1")
        add_component!(network, "element", element, "n1", "n2")
        add_component!(network, "chamber", ConstantVolumeChamberG(; volume_m3=2e-3, port_count=2, area_A_m2=1e-3,
            area_B_m2=1e-3, initial_pressure_Pa=1.5e5), "n2", "n3", "h")
        outlet = LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=1e-5, area_m2=1e-3)
        add_component!(network, "outlet_restriction", outlet, "n3", "n4")
        add_component!(network, "outlet", ReservoirG(; area_m2=1e-3), "n4")
    elseif domain === :TL
        add_component!(network, "inlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=5e5, area_m2=1e-3), "n0")
        add_component!(network, "sensor", FlowRateSensorTL(; energy_flow=false), "n0", "n1")
        add_component!(network, "element", element, "n1", "n2")
        add_component!(network, "chamber", ConstantVolumeChamberTL(; volume_m3=1e-3, port_count=2, area_A_m2=1e-3,
            area_B_m2=1e-3, initial_pressure_Pa=2e5), "n2", "n3", "h")
        outlet = LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=1e-5, area_m2=1e-3)
        add_component!(network, "outlet_restriction", outlet, "n3", "n4")
        add_component!(network, "outlet", ReservoirTL(; area_m2=1e-3), "n4")
    elseif domain === :MA
        add_component!(network, "properties", MoistAirPropertiesMA(), "n0")
        inlet = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, area_m2=1e-3)
        add_component!(network, "inlet", inlet, "n0")
        add_component!(network, "sensor", FlowRateSensorMA(), "n0", "n1")
        add_component!(network, "element", element, "n1", "n2")
        add_component!(network, "chamber", ConstantVolumeChamberMA(; volume_m3=2e-3, port_count=2, area_A_m2=1e-3,
            area_B_m2=1e-3, initial_pressure_Pa=1.2e5), "n2", "n3", "h")
        outlet = LocalRestrictionMA(; restriction_type=:fixed, restriction_area_m2=1e-5, area_m2=1e-3)
        add_component!(network, "outlet_restriction", outlet, "n3", "n4")
        add_component!(network, "outlet", ReservoirMA(; area_m2=1e-3), "n4")
    else
        add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
        inlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=3e5, energy_spec=:superheating,
            reservoir_superheating_K=20.0, area_m2=1e-3)
        add_component!(network, "inlet", inlet, "n0")
        add_component!(network, "sensor", FlowRateSensor2P(; energy_flow=false), "n0", "n1")
        add_component!(network, "element", element, "n1", "n2")
        chamber = ConstantVolumeChamber2P(; volume_m3=2e-3, port_count=2, area_A_m2=1e-3, area_B_m2=1e-3,
            energy_spec=:temperature, initial_pressure_Pa=2e5, initial_temperature_K=420.0)
        add_component!(network, "chamber", chamber, "n2", "n3", "h")
        outlet = LocalRestriction2P(; restriction_type=:fixed, restriction_area_m2=1e-5, area_m2=1e-3)
        add_component!(network, "outlet_restriction", outlet, "n3", "n4")
        outlet_reservoir = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=1.5e5, energy_spec=:superheating,
            reservoir_superheating_K=10.0, area_m2=1e-3)
        add_component!(network, "outlet", outlet_reservoir, "n4")
    end
    # 체적실 열 포트 → 열 저항 → 벽 열 질량.
    add_component!(network, "wall_resistance", ThermalResistance(; resistance_K_W=0.5), "h", "w")
    wall = ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "wall", wall, "w")
    return network
end

# 망 입력 1에 사인 입력을 넣고 BDF (rtol 1e-10)로 푼 출력 행렬을 반환한다.
function domain_orifice_outputs(network, amplitude, bias; t_end=0.2)
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias, frequency_Hz=5.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("u1", 1), ("net", 1))
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    return simulate(system, method; t_end, n_steps=20).outputs["net"]
end

const DOMAIN_ORIFICE_CASES = (
    (:G, OrificeG, LocalRestrictionG),
    (:TL, OrificeTL, LocalRestrictionTL),
    (:MA, OrificeMA, LocalRestrictionMA),
    (:TwoPhase, Orifice2P, LocalRestriction2P),
)

@testset "401. 분야별 Orifice (G, TL, MA, 2P): 같은 면적의 국부 조임과 같은 해" begin
    for (domain, orifice_type, restriction_type) in DOMAIN_ORIFICE_CASES
        # 선형 면적 S = S_leak + (S_max − S_leak) u/Δh는 u의 1차식이다 (매끈하게 하기 끔, 0 < u < Δh).
        # 위치 u = a sin + b는 면적 S = k a sin + (S_leak + k b), k = (S_max − S_leak)/Δh로 바뀐다.
        leakage = 1e-9
        largest = 2e-5
        travel = 4e-3
        orifice = orifice_type(; port_area_m2=1e-3, maximum_area_m2=largest, leakage_area_m2=leakage, travel_m=travel,
            smoothing_factor=0)
        restriction = restriction_type(; minimum_area_m2=leakage, maximum_area_m2=largest, area_m2=1e-3)
        if domain === :G || domain === :MA
            # 기체·습공기 밸브는 이상 노즐 유량 식을 쓴다 (작업 175, Simscape 밸브와 같음).
            restriction = NuriNetwork.valve_nozzle(restriction)
        elseif domain === :TwoPhase
            # 2상 밸브는 압력 회복이 없는 오리피스 식을 쓴다 (작업 175b).
            restriction = NuriNetwork.two_phase_valve(restriction, false)
        end
        slope = (largest - leakage) / travel
        orifice_outputs = domain_orifice_outputs(domain_orifice_network(domain, orifice), 1.5e-3, 2e-3)
        restriction_outputs = domain_orifice_outputs(domain_orifice_network(domain, restriction), slope * 1.5e-3,
            leakage + slope * 2e-3)
        difference = maximum(abs, orifice_outputs .- restriction_outputs) / maximum(abs, restriction_outputs)
        println("ORIFICE_401 $domain 상대 차이 = $difference")
        @test difference <= 1e-8
        @test component_inputs(orifice_type(; orifice_type=:constant, area_m2=1e-5)) == 0
        @test_throws ArgumentError orifice_type(; maximum_area_m2=2e-3, port_area_m2=1e-3)
        @test_throws ArgumentError orifice_type(; leakage_area_m2=0)
    end
end

@testset "401. Orifice (2P)의 유량 식" begin
    # 차압이 문턱보다 크면 ṁ = C_d S √(2Δp/v)/√(PLR (1 − r²))다.
    plain = LocalRestriction2P(; restriction_type=:fixed, restriction_area_m2=2e-3, area_m2=4e-3,
        discharge_coefficient=0.6)
    volume = 1e-3
    ideal = 0.6 * 2e-3 * sqrt(2 * 1e6 / volume / (1 - 0.5^2))
    without = NuriNetwork.two_phase_valve(plain, false)
    @test NuriNetwork.two_phase_valve_flow(without, 2e-3, 0.4, 1.1e6, 1e5, volume) ≈ ideal rtol = 1e-6
    with = NuriNetwork.two_phase_valve(plain, true)
    @test NuriNetwork.two_phase_valve_flow(with, 2e-3, 0.4, 1.1e6, 1e5, volume) ≈ ideal / sqrt(0.4) rtol = 1e-6
    # 부호가 바뀌면 유량도 뒤집힌다. 차압이 0이면 0이다.
    @test NuriNetwork.two_phase_valve_flow(without, 2e-3, 0.4, 1e5, 1.1e6, volume) ≈ -ideal rtol = 1e-6
    @test NuriNetwork.two_phase_valve_flow(without, 2e-3, 0.4, 1e5, 1e5, volume) == 0
end

@testset "401. 열림 면적 규칙과 Flow Coefficient Parameterized Valve (TL)" begin
    rule = ValveOpeningArea(; maximum_area_m2=1e-4, leakage_area_m2=1e-8, travel_m=2e-3, closed_position_m=1e-3,
        smoothing_factor=0)
    @test NuriNetwork.opening_area(rule, 2e-3) ≈ 1e-8 + 0.5 * (1e-4 - 1e-8) rtol = 1e-14
    @test NuriNetwork.opening_area(rule, 0.0) == 1e-8
    table_rule = ValveOpeningArea(; parameterization=:area_table, opening_table_m=[0, 1e-3, 2e-3],
        area_table_m2=[1e-8, 3e-5, 4e-5])
    @test NuriNetwork.opening_area(table_rule, 1.5e-3) ≈ 3.5e-5 rtol = 1e-14
    @test NuriNetwork.opening_area(table_rule, 5e-3) == 4e-5
    @test NuriNetwork.largest_area(table_rule) == 4e-5

    # K_v = 3.6 m³/h는 Δp = 1 bar, ρ = 1000 kg/m³에서 q = 1e-3 m³/s다. 등가 면적은 C_d S √(2ρΔp) = ρ q.
    area = NuriNetwork.flow_coefficient_area(3.6, 0.64)
    @test 0.64 * area * sqrt(2 * 1000 * 1e5) ≈ 1000 * 1e-3 rtol = 1e-14
    linear = FlowCoefficientValveTL(; maximum_coefficient=10, leakage_coefficient=0.01, smoothing_factor=0)
    @test NuriNetwork.valve_flow_coefficient(linear, 0.25) ≈ 0.01 + 0.25 * 9.99 rtol = 1e-14
    percentage = FlowCoefficientValveTL(; characteristic=:equal_percentage, rangeability=50, smoothing_factor=0)
    @test NuriNetwork.valve_flow_coefficient(percentage, 0.5) ≈ 10 * 50^(-0.5) rtol = 1e-14
    quick = FlowCoefficientValveTL(; characteristic=:quick_opening, leakage_coefficient=0.01, smoothing_factor=0)
    @test NuriNetwork.valve_flow_coefficient(quick, 0.25) ≈ 0.01 + 0.5 * 9.99 rtol = 1e-14
    cv = FlowCoefficientValveTL(; flow_coefficient=:cv, maximum_coefficient=10, smoothing_factor=0)
    @test NuriNetwork.valve_flow_coefficient(cv, 1.0) ≈ 8.65 rtol = 1e-14

    # 열림 비 λ가 일정하면 등가 면적의 고정 국부 조임 (압력 회복 없음)과 같은 해다.
    valve = FlowCoefficientValveTL(; maximum_coefficient=2, leakage_coefficient=1e-4, smoothing_factor=0,
        port_area_m2=1e-3)
    equivalent = LocalRestrictionTL(; restriction_type=:fixed, area_m2=1e-3, pressure_recovery=false,
        restriction_area_m2=NuriNetwork.flow_coefficient_area(1e-4 + 0.6 * (2 - 1e-4), 0.64))
    valve_outputs = domain_orifice_outputs(domain_orifice_network(:TL, valve), 0.0, 0.6)
    network = domain_orifice_network(:TL, equivalent)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    reference = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.2,
        n_steps=20).outputs["net"]
    @test maximum(abs, valve_outputs .- reference) / maximum(abs, reference) <= 1e-8

    @test_throws ArgumentError FlowCoefficientValveTL(; rangeability=1)
    @test_throws ArgumentError FlowCoefficientValveTL(; characteristic=:other)
    @test_throws ArgumentError FlowCoefficientValveTL(; maximum_coefficient=1e6, port_area_m2=1e-4)
end
