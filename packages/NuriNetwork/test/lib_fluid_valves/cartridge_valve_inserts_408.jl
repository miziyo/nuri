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
    # 51점 표 보간 오차 (2차 항)만큼 다르다.
    @test residual[1] ≈ expected_il_orifice_flow(exact_area, pressure_a, pressure_b) rtol = 1e-4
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
