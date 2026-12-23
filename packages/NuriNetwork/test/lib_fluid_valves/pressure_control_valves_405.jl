# 작업 405: 압력 제어 밸브 (Relief, Check, Reducing, Compensator) IL 4개, H 4개, G 3개, TL 4개, MA 4개, 2P 3개.
# 면적 규칙, 유량 식, 야코비안 (제어 압력 열 포함), 열림 동역학, 분야별 국부 조임과의 동치, 매개변수 검사.

# 시험용 면적 식 (매끈하게 하기 끔): p̂ = clamp((p_c − p_set)/Δp, 0, 1).
function expected_pressure_area(control_Pa, set_Pa, range_Pa, largest_m2, leakage_m2; normally_open=false)
    fraction = min(max((control_Pa - set_Pa) / range_Pa, 0.0), 1.0)
    if normally_open
        return largest_m2 - fraction * (largest_m2 - leakage_m2)
    end
    return leakage_m2 + fraction * (largest_m2 - leakage_m2)
end

@testset "405. 압력 제어 밸브: 면적 규칙" begin
    rule = NuriNetwork.pressure_opening_rule(; normally_open=false, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        range_Pa=1e5, smoothing_factor=0, pressure_table_Pa=[0, 1], area_table_m2=[1, 2])
    for control_Pa in (-1e5, 0.0, 3e4, 7e4, 1e5, 2e5)
        area, _ = NuriNetwork.pressure_opening_area(rule, control_Pa, 0.0)
        @test area ≈ expected_pressure_area(control_Pa, 0.0, 1e5, 1e-4, 1e-10) rtol = 1e-12
    end
    # 매끈한 규칙의 기울기는 중앙 차분과 같다.
    smooth = NuriNetwork.pressure_opening_rule(; normally_open=true, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        range_Pa=1e5, smoothing_factor=0.05, pressure_table_Pa=[0, 1], area_table_m2=[1, 2])
    for control_Pa in (1e3, 5e4, 9.9e4)
        _, slope = NuriNetwork.pressure_opening_area(smooth, control_Pa, 0.0)
        upper, _ = NuriNetwork.pressure_opening_area(smooth, control_Pa + 1.0, 0.0)
        lower, _ = NuriNetwork.pressure_opening_area(smooth, control_Pa - 1.0, 0.0)
        @test slope ≈ (upper - lower) / 2 rtol = 1e-6
    end
    # 표: 첫 압력이 p_set에 오도록 옮긴다.
    table = NuriNetwork.pressure_opening_rule(; normally_open=false, parameterization=:area_table,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, range_Pa=1e5, pressure_table_Pa=[2e5, 4e5, 6e5],
        area_table_m2=[1e-10, 1e-6, 3e-6])
    area, slope = NuriNetwork.pressure_opening_area(table, 3e5, 2e5)
    @test area ≈ 5e-7 + 5e-11 rtol = 1e-9
    @test slope ≈ (1e-6 - 1e-10) / 2e5 rtol = 1e-9
end

@testset "405. 압력 제어 밸브 (IL, H): 유량 식과 야코비안" begin
    high = 3e6
    low = 101325.0
    # 릴리프 (차압): p_c = p_A − p_B.
    relief = PressureReliefValveIL(; set_pressure_Pa=2.85e6, pressure_range_Pa=1e5, smoothing_factor=0)
    area = expected_pressure_area(high - low, 2.85e6, 1e5, 1e-4, 1e-10)
    residual, _ = valve_residual(relief, [high, low])
    @test residual[1] ≈ expected_il_orifice_flow(area, high, low) rtol = 1e-10
    check_valve_jacobian(PressureReliefValveIL(; set_pressure_Pa=2.85e6, pressure_range_Pa=1e5), [high, low];
        rtol=1e-5)
    # 체크 (포트 A 계기압).
    check = CheckValveIL(; pressure_spec=:port_a, smoothing_factor=0)
    pressure_a = low + 1.5e5
    area = expected_pressure_area(pressure_a - 101325, 1e5, 1e5, 1e-4, 1e-12)
    residual, _ = valve_residual(check, [pressure_a, low])
    @test residual[1] ≈ expected_il_orifice_flow(area, pressure_a, low) rtol = 1e-10
    check_valve_jacobian(CheckValveIL(; pressure_spec=:port_a), [pressure_a, low]; rtol=1e-5)
    # 감압: p_c = p_B − p_atm, 상시 열림.
    reducing = PressureReducingValveIL(; smoothing_factor=0)
    pressure_b = 101325 + 6e5
    area = expected_pressure_area(6e5, 1e5, 1e6, 1e-4, 1e-10; normally_open=true)
    residual, _ = valve_residual(reducing, [high, pressure_b])
    @test residual[1] ≈ expected_il_orifice_flow(area, high, pressure_b) rtol = 1e-10
    check_valve_jacobian(PressureReducingValveIL(), [high, pressure_b]; rtol=1e-5)
    # 보상: p_c = p_X − p_Y, X와 Y로는 흐름이 없다.
    compensator = PressureCompensatorValveIL(; smoothing_factor=0)
    across_values = [high, low, low + 4e4, low]
    area = expected_pressure_area(4e4, 0.0, 1e5, 1e-4, 1e-10; normally_open=true)
    residual, _ = valve_residual(compensator, across_values)
    @test residual[1] ≈ expected_il_orifice_flow(area, high, low) rtol = 1e-10
    @test residual[3] == 0
    @test residual[4] == 0
    check_valve_jacobian(PressureCompensatorValveIL(), across_values; rtol=1e-5)
    # 설정 압력을 입력으로 받는다.
    controlled = PressureReducingValveIL(; set_pressure_control=:controlled, smoothing_factor=0)
    @test component_inputs(controlled) == 1
    residual, _ = valve_residual(controlled, [high, pressure_b]; inputs=[1e5])
    reference, _ = valve_residual(reducing, [high, pressure_b])
    @test residual ≈ reference
    # 유압: 계기압, p_atm = 0.
    relief_h = PressureReliefValveH(; set_pressure_Pa=6e6, maximum_area_m2=5e-5, smoothing_factor=0)
    area = expected_pressure_area(6.2e6, 6e6, 5e5, 5e-5, 1e-12)
    residual, _ = valve_residual(relief_h, [6.2e6, 0.0])
    @test residual[1] ≈ expected_h_orifice_flow(area, 6.2e6) rtol = 1e-10
    check_valve_jacobian(PressureReliefValveH(), [6.2e6, 1e5]; rtol=1e-5)
    check_valve_jacobian(CheckValveH(), [8e4, 1e4]; rtol=1e-5)
    check_valve_jacobian(PressureReducingValveH(), [5e6, 3.2e6]; rtol=1e-5)
    check_valve_jacobian(PressureCompensatorH(), [5e6, 1e6, 2.2e6, 1e6]; rtol=1e-5)
    @test port_domains(PressureCompensatorH()) == (Hydraulic, Hydraulic, Hydraulic, Hydraulic)
end

@testset "405. 압력 제어 밸브: 열림 동역학" begin
    valve = PressureReliefValveIL(; set_pressure_Pa=0, pressure_range_Pa=1e5, smoothing_factor=0,
        opening_dynamics=true, time_constant_s=0.05)
    @test component_states(valve) == 1
    @test initial_states(valve) == [1e-10]
    view = valve_local_view(valve)
    point = NetworkPoint([2e5, 1.5e5], [2e-6], Float64[], 0.0)
    dx = zeros(1)
    NuriNetwork.state_derivatives!(dx, valve, view, point, initial_mode(valve))
    target = expected_pressure_area(5e4, 0.0, 1e5, 1e-4, 1e-10)
    @test dx[1] ≈ (target - 2e-6) / 0.05 rtol = 1e-12
    residual, _ = valve_residual(valve, [2e5, 1.5e5]; states=[2e-6])
    @test residual[1] ≈ expected_il_orifice_flow(2e-6, 2e5, 1.5e5) rtol = 1e-10
    @test initial_states(PressureReducingValveIL(; opening_dynamics=true)) == [1e-4]
end

# 분야별 밸브: 제어 압력이 해에 따라 바뀌므로 망 비교 대신 국소 잔차를 같은 면적의 고정 국부 조임과 비교하고,
# 제어 압력 열의 야코비안을 면적 차분으로 확인한다.
function domain_valve_point(valve, pressures)
    view = valve_local_view(valve)
    width = NuriNetwork.pressure_port_width(valve)
    port_values = Float64[]
    for pressure in pressures
        push!(port_values, pressure)
        for _ in 2:width
            push!(port_values, 1.0)
        end
    end
    return view, vcat(port_values, initial_internals(valve))
end

# 시험 점 (p_A 4e5, p_B 2e5)이 열림 구간 가운데에 오도록 체크·감압 밸브 압력을 정한다 (끝에서는 기울기가 0이다).
const DOMAIN_PRESSURE_VALVES = (
    ("relief G", PressureReliefValveG(; set_pressure_Pa=1e5, pressure_range_Pa=2e5, maximum_area_m2=1e-5)),
    ("check G", CheckValveG(; maximum_area_m2=1e-5, cracking_pressure_Pa=1e5,
        maximum_opening_pressure_Pa=3e5)),
    ("reducing G", PressureReducingValveG(; maximum_area_m2=1e-5, set_pressure_Pa=5e4,
        pressure_range_Pa=1e5)),
    ("relief TL", PressureReliefValveTL(; set_pressure_Pa=1e5, pressure_range_Pa=2e5, maximum_area_m2=1e-5)),
    ("check TL", CheckValveTL(; maximum_area_m2=1e-5, cracking_pressure_Pa=1e5,
        maximum_opening_pressure_Pa=3e5)),
    ("reducing TL", PressureReducingValveTL(; maximum_area_m2=1e-5, set_pressure_Pa=5e4,
        pressure_range_Pa=1e5)),
    ("compensator TL", PressureCompensatorValveTL(; maximum_area_m2=1e-5)),
    ("relief MA", PressureReliefValveMA(; set_pressure_Pa=1e5, pressure_range_Pa=2e5, maximum_area_m2=1e-5)),
    ("check MA", CheckValveMA(; maximum_area_m2=1e-5, cracking_pressure_Pa=1e5,
        maximum_opening_pressure_Pa=3e5)),
    ("reducing MA", PressureReducingValveMA(; maximum_area_m2=1e-5, set_pressure_Pa=5e4,
        pressure_range_Pa=1e5)),
    ("compensator MA", PressureCompensatorValveMA(; maximum_area_m2=1e-5)),
    ("relief 2P", PressureReliefValve2P(; set_pressure_Pa=1e5, pressure_range_Pa=2e5, maximum_area_m2=1e-5)),
    ("check 2P", CheckValve2P(; maximum_area_m2=1e-5, cracking_pressure_Pa=1e5,
        maximum_opening_pressure_Pa=3e5)),
    ("reducing 2P", PressureReducingValve2P(; maximum_area_m2=1e-5, set_pressure_Pa=5e4,
        pressure_range_Pa=1e5)),
)

@testset "405. 압력 제어 밸브 (G, TL, MA, 2P): 국부 조임 위임과 제어 압력 야코비안" begin
    for (label, valve) in DOMAIN_PRESSURE_VALVES
        pressures = valve.port_count == 4 ? [4e5, 2e5, 1.6e5, 1.2e5] : [4e5, 2e5]
        view, z = domain_valve_point(valve, pressures)
        point = NetworkPoint(z, Float64[], Float64[], 0.0)
        mode = initial_mode(valve)
        residual = zeros(length(z))
        jacobian = zeros(length(z), length(z))
        evaluate!(residual, jacobian, valve, view, point, mode)
        # 같은 면적의 고정 국부 조임 잔차와 같다.
        area, area_slope = NuriNetwork.pressure_valve_area(valve, view, point)
        fixed = NuriNetwork.fixed_area_restriction(valve.flow, area)
        sub_view = NuriNetwork.restriction_view(valve, view)
        reference = zeros(length(z))
        reference_jacobian = zeros(length(z), length(z))
        evaluate!(reference, reference_jacobian, fixed, sub_view, point, mode)
        @test residual == reference
        @test area_slope != 0
        # 제어 포트 압력 열: 전체 잔차의 중앙 차분과 같다.
        width = NuriNetwork.pressure_port_width(valve)
        for port in valve.control_ports
            column = (port - 1) * width + 1
            step = 10.0
            upper_z = copy(z)
            lower_z = copy(z)
            upper_z[column] += step
            lower_z[column] -= step
            upper = zeros(length(z))
            lower = zeros(length(z))
            evaluate!(upper, NuriNetwork.NoJacobian(), valve, view, NetworkPoint(upper_z, Float64[], Float64[], 0.0), mode)
            evaluate!(lower, NuriNetwork.NoJacobian(), valve, view, NetworkPoint(lower_z, Float64[], Float64[], 0.0), mode)
            difference = (upper - lower) / (2 * step)
            scale = maximum(abs, difference) + eps()
            @test maximum(abs, jacobian[:, column] - difference) <= 1e-4 * scale
        end
        println("PRESSURE_VALVE_405 $label 통과")
    end
end

@testset "405. 압력 제어 밸브: 망에서 릴리프가 압력을 제한한다" begin
    # 펌프 (유량 원천) → 체적실 ← 릴리프 → 대기. 정상 상태 압력은 설정 압력 근처다.
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "n0")
    add_component!(network, "pump", FlowRateSourceIL(; source_type=:constant, mass_flow_kg_s=0.5), "n0", "n1")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=1e-5, initial_pressure_Pa=101325), "n1")
    relief = PressureReliefValveIL(; set_pressure_Pa=5e6, pressure_range_Pa=5e5, maximum_area_m2=1e-4)
    add_component!(network, "relief", relief, "n1", "n0")
    add_component!(network, "pressure", PressureSensorIL(; pressure_measure=:gauge), "n1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-6); t_end=0.5, n_steps=50)
    final_Pa = result.outputs["net"][1, end]
    println("PRESSURE_VALVE_405 릴리프 정상 압력 = $final_Pa")
    @test 5e6 < final_Pa < 5.5e6
end

@testset "405. 압력 제어 밸브 (G, TL, MA, 2P): 망에서 풀린다" begin
    # 401의 분야별 시험 망 (입구 저장조 → 밸브 → 체적실 → 고정 조임 → 출구)에 체크 밸브를 넣는다.
    cases = (
        (:G, CheckValveG(; maximum_area_m2=1e-5, port_area_m2=1e-3)),
        (:TL, CheckValveTL(; maximum_area_m2=1e-5, port_area_m2=1e-3)),
        (:MA, CheckValveMA(; maximum_area_m2=1e-5, port_area_m2=1e-3)),
        (:TwoPhase, CheckValve2P(; maximum_area_m2=1e-5, port_area_m2=1e-3)),
    )
    for (domain, valve) in cases
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(domain_orifice_network(domain, valve)))
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
        outputs = simulate(system, method; t_end=0.1, n_steps=10).outputs["net"]
        println("PRESSURE_VALVE_405 체크 밸브 $domain 끝 출력 = $(outputs[:, end])")
        @test all(isfinite, outputs)
        @test any(outputs[:, end] .!= outputs[:, 1])
    end
end

@testset "405. 압력 제어 밸브: 매개변수 검사" begin
    @test_throws ArgumentError PressureReliefValveIL(; pressure_range_Pa=0)
    @test_throws ArgumentError PressureReliefValveIL(; pressure_spec=:port_b)
    @test_throws ArgumentError CheckValveIL(; cracking_pressure_Pa=2e5, maximum_opening_pressure_Pa=1e5)
    @test_throws ArgumentError PressureReducingValveIL(; leakage_area_m2=1e-3)
    @test_throws ArgumentError PressureCompensatorValveIL(; valve_specification=:open)
    @test_throws ArgumentError PressureReliefValveIL(; parameterization=:area_table, area_table_m2=[0, 1, 2, 3, 4, 5])
    @test_throws ArgumentError PressureReliefValveG(; port_area_m2=1e-6)
    @test_throws ArgumentError PressureReliefValveIL(; opening_dynamics=true, time_constant_s=0)
end
