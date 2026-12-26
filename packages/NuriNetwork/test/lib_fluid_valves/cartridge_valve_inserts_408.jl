# 작업 408: 카트리지 밸브 삽입체 (IL, H, H 원뿔 자리).
# 힘 평형 F̂ = (p_A A_A + p_B A_B − p_X A_X − F_pre)/(k x_stroke)에서 면적과 유량, 야코비안 (제어 포트 열 포함).

@testset "408. 카트리지 밸브 삽입체: 힘 평형, 면적, 야코비안" begin
    # A_A = 1e-4, 비 0.5: A_X = 2e-4, A_B = 1e-4. F_pre = 25 N, k x_stroke = 75 N.
    pressure_a = 3e6
    pressure_b = 1e6
    pressure_x = 1.79e6
    force_fraction = (pressure_a * 1e-4 + pressure_b * 1e-4 - pressure_x * 2e-4 - 25) / 75
    @test 0 < force_fraction < 1
    valve = CartridgeValveInsertIL(; seat=:linear, smoothing_factor=0)
    residual, _ = valve_residual(valve, [pressure_a, pressure_b, pressure_x])
    area = 1e-10 + force_fraction * (1e-4 - 1e-10)
    @test residual[1] ≈ expected_il_orifice_flow(area, pressure_a, pressure_b) rtol = 1e-10
    @test residual[3] == 0
    # 원뿔 자리: h = F̂ x_stroke, S = S_leak + π h sin 60° (d + h/2 sin 120°) (h ≤ h_max).
    conical = CartridgeValveInsertIL(; smoothing_factor=0)
    opening = force_fraction * 5e-3
    travel = 0.01 * (sqrt(1 + cos(π / 3)) - 1) / sin(2π / 3)
    @test opening < travel
    exact_area = 1e-10 + π * opening * sin(π / 3) * (0.01 + opening / 2 * sin(2π / 3))
    residual, _ = valve_residual(conical, [pressure_a, pressure_b, pressure_x])
    @test residual[1] ≈ expected_il_orifice_flow(exact_area, pressure_a, pressure_b) rtol = 1e-10
    # 파일럿 압력이 높으면 닫힌다 (누설).
    residual, _ = valve_residual(valve, [pressure_a, pressure_b, 3e6])
    @test residual[1] ≈ expected_il_orifice_flow(1e-10, pressure_a, pressure_b) rtol = 1e-10
    static_h = (CartridgeValveInsertH(; opening_dynamics=false), CartridgeValveInsertConicalH(; opening_dynamics=false))
    for candidate in (valve, conical, CartridgeValveInsertIL(), static_h...)
        check_valve_jacobian(candidate, [pressure_a, pressure_b, pressure_x]; rtol=1e-5)
    end
    # H: IL과 같은 면적·스프링으로 두면 같은 F̂를 쓴다.
    hydraulic = CartridgeValveInsertH(; maximum_area_m2=1e-4, poppet_area_A_m2=1e-4, pilot_area_ratio=0.5,
        preload_N=25, stiffness_N_m=15e3, opening_dynamics=false, smoothing_factor=0)
    residual, _ = valve_residual(hydraulic, [pressure_a, pressure_b, pressure_x])
    expected = expected_h_orifice_flow(1e-12 + force_fraction * (1e-4 - 1e-12), pressure_a - pressure_b;
        low_Pa=pressure_b)
    @test residual[1] ≈ expected rtol = 1e-8
    # H 기본값 (Simscape 매개변수표): 열림 지연이 켜져 있고 시작 면적은 누설 면적이다.
    @test initial_states(CartridgeValveInsertH()) == [1e-12]
    dynamic = CartridgeValveInsertIL(; seat=:linear, opening_dynamics=true)
    @test initial_states(dynamic) == [1e-10]
    @test_throws ArgumentError CartridgeValveInsertIL(; pilot_area_ratio=1)
    @test_throws ArgumentError CartridgeValveInsertIL(; seat=:ball)
    @test_throws ArgumentError CartridgeValveInsertH(; stiffness_N_m=0)
end

@testset "408. 원뿔 자리의 열림: 매끈하게 자르기와 지연" begin
    # q = q_t λ_s(p/q_t), S = S_leak + S_stem(h_e λ_s(q/q_e)). f = 0.2이면 w = 0.1이고
    # λ_s(λ) = (λ − 0.05)/0.9 (0.1 ≤ λ ≤ 0.9), λ_s(0.05) = 0.05²/(0.2 · 0.9).
    travel = 0.01 * (sqrt(1 + cos(π / 3)) - 1) / sin(2π / 3)
    seat_area(opening) = 1e-10 + π * opening * sin(π / 3) * (0.01 + opening / 2 * sin(2π / 3))
    rule = CartridgeValveInsertIL(; smoothing_factor=0.2).rule
    # Δp_range = k x_stroke/A_A = 0.75 MPa, q_e = Δp_range h_max/x_stroke.
    full_Pa = 7.5e5 * travel / 5e-3
    @test NuriNetwork.opening_state_target(rule, 0.5full_Pa + 1e5, 1e5) ≈ 0.5full_Pa rtol = 1e-12
    @test NuriNetwork.opening_state_target(rule, 0.23full_Pa, 0.0) ≈ 0.2full_Pa rtol = 1e-12
    @test NuriNetwork.opening_state_target(rule, 0.05full_Pa, 0.0) ≈ 0.05^2 / 0.18 * full_Pa rtol = 1e-12
    @test NuriNetwork.opening_state_target(rule, 3full_Pa, 0.0) == full_Pa
    @test NuriNetwork.opening_state_target(rule, -full_Pa, 0.0) == 0
    @test NuriNetwork.opening_state_area(rule, 0.23full_Pa) ≈ seat_area(0.2travel) rtol = 1e-12
    @test NuriNetwork.opening_state_area(rule, full_Pa) ≈ seat_area(travel) rtol = 1e-12
    # 지연이 없으면 두 식을 이어서 쓴다: 0.23 → 0.2 → 0.15/0.9.
    area, _ = NuriNetwork.pressure_opening_area(rule, 0.23full_Pa, 0.0)
    @test area ≈ seat_area(0.15 / 0.9 * travel) rtol = 1e-12
    # H는 행정 끝 (Δp_range)까지 움직이고, 면적은 h_max에서 멈춘다.
    hydraulic = CartridgeValveInsertConicalH(; poppet_area_A_m2=1e-4, stiffness_N_m=15e3)
    @test initial_states(hydraulic) == [0.0]
    @test NuriNetwork.opening_state_target(hydraulic.rule, 3full_Pa, 0.0) ≈ 7.5e5 rtol = 1e-12
    @test NuriNetwork.opening_state_area(hydraulic.rule, 7.5e5) ≈ seat_area(travel) - 1e-10 + 1e-12 rtol = 1e-12
end
