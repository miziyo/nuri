# 작업 406: 경로가 여러 개인 압력 제어 밸브 (파일럿 체크, 카운터밸런스, 3방향 감압, 셔틀) IL 4개, H 4개,
# G·TL·MA 파일럿 체크 3개, TL 카운터밸런스 1개. 제어 압력 식, 경로 면적, 야코비안, 분야별 위임.

# 매끈하게 하기를 끈 선형 면적 (시험용, 블록 코드와 따로 쓴다).
function expected_linear_area(control_Pa, set_Pa, range_Pa, largest_m2, leakage_m2; normally_open=false)
    fraction = min(max((control_Pa - set_Pa) / range_Pa, 0.0), 1.0)
    if normally_open
        return largest_m2 - fraction * (largest_m2 - leakage_m2)
    end
    return leakage_m2 + fraction * (largest_m2 - leakage_m2)
end

@testset "406. 파일럿 체크 밸브 (IL): 제어 압력" begin
    pressures = [2e5, 1.95e5, 1.5e5]
    pilot = 1.5e5 - 2e5
    # 파일럿 열림, p_pilot = p_X − p_A, k_p = 0.2: p_c = 0.2 p_pilot + (p_A − p_B).
    valve = PilotOperatedCheckValveIL(; pilot_ratio=0.2, smoothing_factor=0)
    control = 0.2 * pilot + 5e3
    @test NuriNetwork.path_control_pressure(valve, valve.paths[1].control, valve_local_view(valve),
        NetworkPoint(pressures, Float64[], Float64[], 0.0)) ≈ control
    area = expected_linear_area(control, 1e4, 1e4, 1e-4, 1e-10)
    residual, _ = valve_residual(valve, pressures)
    @test residual[1] ≈ expected_il_orifice_flow(area, 2e5, 1.95e5) rtol = 1e-10
    @test residual[3] == 0
    # 계기압 파일럿, 파일럿 닫힘.
    gauge = PilotOperatedCheckValveIL(; pilot_ratio=0.1, pilot_pressure_spec=:gauge, pilot_direction=:pilot_to_close)
    expected = -0.1 * (1.5e5 - 101325) + 5e3
    @test NuriNetwork.path_control_pressure(gauge, gauge.paths[1].control, valve_local_view(gauge),
        NetworkPoint(pressures, Float64[], Float64[], 0.0)) ≈ expected
    closing = PilotOperatedCheckValveIL(; pilot_ratio=0.1, pilot_direction=:pilot_to_close)
    @test NuriNetwork.path_control_pressure(closing, closing.paths[1].control, valve_local_view(closing),
        NetworkPoint(pressures, Float64[], Float64[], 0.0)) ≈ -0.1 * (1.5e5 - 1.95e5) + 5e3
    check_valve_jacobian(PilotOperatedCheckValveIL(; pilot_ratio=0.2), [2e5, 1.9e5, 2.4e5]; rtol=1e-5)
end

@testset "406. 파일럿 체크 밸브 (TL): 파일럿 압력은 밸브를 열기만 한다" begin
    # k_p = 2, p_A = 200 kPa, p_B = 195 kPa. p_X가 p_A보다 크면 2 (p_X − p_A)를 더하고, 작으면 더하지 않는다.
    valve = PilotOperatedCheckValveTL(; pilot_ratio=2)
    control_Pa(pilot_Pa) = NuriNetwork.path_control_pressure(valve, valve.paths[1].control, valve_local_view(valve),
        NetworkPoint([2e5, 300.0, 1.95e5, 300.0, pilot_Pa, 300.0], Float64[], Float64[], 0.0))
    @test control_Pa(2.04e5) ≈ 5e3 + 2 * 4e3
    @test control_Pa(1.0e5) ≈ 5e3
end

@testset "406. 카운터밸런스, 3방향 감압, 셔틀 (IL): 경로 면적과 야코비안" begin
    # 카운터밸런스: 포트 (L, B, P). 릴리프 L→B p_c = 3 p_P + p_L − 4 p_B, 체크 B→L p_c = p_B − p_L.
    valve = CounterbalanceValveIL(; smoothing_factor=0)
    load = 6e6
    back = 2e5
    pilot = 1e5
    relief_area = expected_linear_area(3 * pilot + load - 4 * back, 5e6, 1e6, 1e-4, 1e-10)
    check_area = expected_linear_area(back - load, 1e4, 9e4, 1e-4, 1e-10)
    residual, _ = valve_residual(valve, [load, back, pilot])
    expected = expected_il_orifice_flow(relief_area, load, back) - expected_il_orifice_flow(check_area, back, load)
    @test residual[1] ≈ expected rtol = 1e-10
    @test residual[3] == 0
    check_valve_jacobian(CounterbalanceValveIL(), [5.8e6, 2e5, 1e5]; rtol=1e-5)
    # 체크 쪽: 배압이 부하보다 크면 B→L로 흐른다.
    reverse, _ = valve_residual(valve, [1e5, 1.6e5, 1e5])
    reverse_area = expected_linear_area(6e4, 1e4, 9e4, 1e-4, 1e-10)
    @test reverse[2] ≈ expected_il_orifice_flow(reverse_area, 1.6e5, 1e5) rtol = 1e-6
    # 3방향 감압: 포트 (P, A, T), p_c = p_A − p_T.
    reducing = PressureReducingThreeWayValveIL(; smoothing_factor=0)
    supply = 2e6
    tank = 101325.0
    for outlet in (tank + 5e5, tank + 6.1e5, tank + 6.6e5)
        control = outlet - tank
        reducing_area = expected_linear_area(control, 6e5, 3e4, 1e-4, 1e-10; normally_open=true)
        relief_area = expected_linear_area(control, 6.5e5, 3e4, 1e-4, 1e-10)
        residual, _ = valve_residual(reducing, [supply, outlet, tank])
        @test residual[1] ≈ expected_il_orifice_flow(reducing_area, supply, outlet) rtol = 1e-10
        @test residual[3] ≈ -expected_il_orifice_flow(relief_area, outlet, tank) rtol = 1e-10
    end
    check_valve_jacobian(PressureReducingThreeWayValveIL(), [supply, tank + 6.1e5, tank]; rtol=1e-5)
    controlled = PressureReducingThreeWayValveIL(; set_pressure_control=:controlled, smoothing_factor=0)
    shifted, _ = valve_residual(controlled, [supply, tank + 6.1e5, tank]; inputs=[6e5])
    reference, _ = valve_residual(reducing, [supply, tank + 6.1e5, tank])
    @test shifted ≈ reference
    # 셔틀: 포트 (A, A1, B), p̂ = (p_A − p_A1 + 1e4)/2e4. 전환 구간에서 A→B 면적이 S_leak에서 S_max로 늘고
    # A1→B 면적은 같은 만큼 준다 (합이 일정, PC Simscape 비교, 작업 175).
    shuttle = ShuttleValveIL(; smoothing_factor=0)
    for difference in (-2e4, -5e3, 0.0, 4e3, 2e4)
        ab_area = expected_linear_area(difference, -1e4, 2e4, 1e-4, 1e-10)
        a1b_area = expected_linear_area(difference, -1e4, 2e4, 1e-4, 1e-10; normally_open=true)
        @test ab_area + a1b_area ≈ 1e-4 + 1e-10 rtol = 1e-12
        pressure_a = 3e5 + difference
        residual, _ = valve_residual(shuttle, [pressure_a, 3e5, 1e5])
        @test residual[1] ≈ expected_il_orifice_flow(ab_area, pressure_a, 1e5) rtol = 1e-10
        @test residual[2] ≈ expected_il_orifice_flow(a1b_area, 3e5, 1e5) rtol = 1e-10
    end
    check_valve_jacobian(ShuttleValveIL(), [3.002e5, 3e5, 1e5]; rtol=1e-5)
end

@testset "406. 유압 (H)과 열림 동역학" begin
    check_valve_jacobian(PilotOperatedCheckValveH(), [2e5, 1.9e5, 1e6]; rtol=1e-5)
    check_valve_jacobian(CounterbalanceValveH(; opening_dynamics=false), [5.8e6, 2e5, 1e5]; rtol=1e-5)
    check_valve_jacobian(PressureReducingThreeWayValveH(), [2e6, 6.1e5, 0.0]; rtol=1e-5)
    check_valve_jacobian(ShuttleValveH(), [3.002e6, 3e6, 1e6]; rtol=1e-5)
    @test port_domains(ShuttleValveH()) == (Hydraulic, Hydraulic, Hydraulic)
    # 파일럿 계기압의 p_atm은 0이다.
    valve = PilotOperatedCheckValveH(; pilot_pressure_spec=:gauge, pilot_ratio=0.5)
    @test valve.paths[1].control.reference_Pa == 0
    dynamic = PressureReducingThreeWayValveIL(; opening_dynamics=true, time_constant_s=0.02, smoothing_factor=0)
    @test component_states(dynamic) == 2
    @test initial_states(dynamic) == [1e-4, 1e-10]
    view = valve_local_view(dynamic)
    point = NetworkPoint([2e6, 101325 + 6.1e5, 101325], [5e-5, 1e-10], Float64[], 0.0)
    dx = zeros(2)
    NuriNetwork.state_derivatives!(dx, dynamic, view, point, initial_mode(dynamic))
    target = expected_linear_area(6.1e5, 6e5, 3e4, 1e-4, 1e-10; normally_open=true)
    @test dx[1] ≈ (target - 5e-5) / 0.02 rtol = 1e-12
end

@testset "406. 분야별 파일럿 체크, 카운터밸런스 (G, TL, MA): 국부 조임 위임" begin
    cases = (
        ("pilot G", PilotOperatedCheckValveG(; maximum_area_m2=1e-5, pilot_ratio=0.5), [3e5, 2.9e5, 1.35e5]),
        # TL은 p_X < p_A이면 파일럿 몫이 0이다: 두 점 모두 p_c = 1.5e4 Pa (열리는 구간의 가운데)다.
        ("pilot TL, 낮은 파일럿 압력", PilotOperatedCheckValveTL(; maximum_area_m2=1e-5, pilot_ratio=0.5),
            [3e5, 2.85e5, 1.35e5]),
        ("pilot TL, 높은 파일럿 압력", PilotOperatedCheckValveTL(; maximum_area_m2=1e-5, pilot_ratio=0.5),
            [3e5, 2.9e5, 3.1e5]),
        ("pilot MA", PilotOperatedCheckValveMA(; maximum_area_m2=1e-5, pilot_ratio=0.5), [3e5, 2.9e5, 1.35e5]),
        ("counterbalance TL", CounterbalanceValveTL(; maximum_area_m2=1e-5, check_maximum_area_m2=1e-5),
            [5.8e6, 2e5, 1e5]),
    )
    for (label, valve, pressures) in cases
        view = valve_local_view(valve)
        width = NuriNetwork.path_port_width(valve)
        port_values = Float64[]
        for pressure in pressures
            push!(port_values, pressure)
            for _ in 2:width
                push!(port_values, 1.0)
            end
        end
        z = vcat(port_values, initial_internals(valve))
        point = NetworkPoint(z, Float64[], Float64[], 0.0)
        mode = initial_mode(valve)
        residual = zeros(length(z))
        jacobian = zeros(length(z), length(z))
        evaluate!(residual, jacobian, valve, view, point, mode)
        reference = zeros(length(z))
        for k in eachindex(valve.paths)
            area, _ = NuriNetwork.path_valve_area(valve, k, view, point)
            fixed = NuriNetwork.fixed_area_restriction(valve.flow, area)
            evaluate!(reference, zeros(length(z), length(z)), fixed, NuriNetwork.pressure_path_view(valve, view, k),
                point, mode)
        end
        @test residual == reference
        # 첫 경로 제어 포트 압력 열: 전체 잔차의 중앙 차분과 같다.
        for port in valve.paths[1].control.ports
            column = (port - 1) * width + 1
            upper_z = copy(z)
            lower_z = copy(z)
            upper_z[column] += 10.0
            lower_z[column] -= 10.0
            upper = zeros(length(z))
            lower = zeros(length(z))
            evaluate!(upper, NuriNetwork.NoJacobian(), valve, view, NetworkPoint(upper_z, Float64[], Float64[], 0.0), mode)
            evaluate!(lower, NuriNetwork.NoJacobian(), valve, view, NetworkPoint(lower_z, Float64[], Float64[], 0.0), mode)
            difference = (upper - lower) / 20.0
            scale = maximum(abs, difference) + eps()
            @test maximum(abs, jacobian[:, column] - difference) <= 1e-4 * scale + 1e-12
        end
        println("PRESSURE_PATH_406 $label 통과")
    end
end

@testset "406. 경로 압력 밸브: 열림 식 이음점 감시 함수 (locate_kinks)" begin
    # 기본은 꺼져 있어 감시 함수가 없다.
    @test NuriNetwork.component_guards(ShuttleValveH()) == 0
    @test NuriNetwork.component_guards(CounterbalanceValveIL(; smoothing_factor=0)) == 0
    # 켜면 경로마다 이음점 (0, w, 1 − w, 1), f = 0이면 (0, 1)이다.
    valve = CounterbalanceValveH(; smoothing_factor=0.2, locate_kinks=true, opening_dynamics=false)
    @test NuriNetwork.component_guards(valve) == 8
    @test NuriNetwork.guard_directions(valve) == ntuple(_ -> 0, 8)
    @test NuriNetwork.component_guards(CounterbalanceValveH(; smoothing_factor=0, locate_kinks=true,
        opening_dynamics=false)) == 4
    view = valve_local_view(valve)
    pressures = [5.8e6, 2e5, 1e5]
    point = NetworkPoint(pressures, Float64[], Float64[], 0.0)
    g = zeros(8)
    NuriNetwork.guards!(g, valve, view, point, 0)
    for (k, path) in enumerate(valve.paths)
        fraction = (NuriNetwork.path_control_pressure(valve, path.control, view, point) - path.set_Pa) /
            path.rule.range_Pa
        @test g[4 * (k - 1) + 1:4 * k] ≈ fraction .- [0.0, 0.1, 0.9, 1.0]
    end
    # 식은 모드를 쓰지 않는다: 모드가 달라도 잔차와 야코비안이 같다.
    residual = zeros(3)
    jacobian = zeros(3, 3)
    evaluate!(residual, jacobian, valve, view, point, 0)
    shifted_residual = zeros(3)
    shifted_jacobian = zeros(3, 3)
    evaluate!(shifted_residual, shifted_jacobian, valve, view, point, 5)
    @test residual == shifted_residual
    @test jacobian == shifted_jacobian
    @test NuriNetwork.next_mode(valve, 2, 3) == 3
    @test_throws ArgumentError ShuttleValveH(; locate_kinks=1)
end

@testset "406. 경로 압력 밸브: 매개변수 검사" begin
    @test_throws ArgumentError PilotOperatedCheckValveIL(; pilot_ratio=0)
    @test_throws ArgumentError PilotOperatedCheckValveIL(; cracking_pressure_Pa=3e4)
    @test_throws ArgumentError CounterbalanceValveIL(; maximum_opening_pressure_Pa=4e6)
    @test_throws ArgumentError PressureReducingThreeWayValveIL(; transition_range_Pa=-1)
    @test_throws ArgumentError ShuttleValveIL(; a1b_open_pressure_Pa=2e4)
end
