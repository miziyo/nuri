# 작업 210: MATLAB 탐침 (2026-12-22)으로 확인한 두 모드 토크 컨버터를 시험한다.

@testset "210 두 모드 토크 컨버터" begin
    converter = TwoModeTorqueConverter()
    rpm = pi / 30
    @test port_domains(converter) == (MechanicalRotational, MechanicalRotational)
    @test initial_mode(converter) == 1
    @test component_guards(converter) == 1
    # 탐침 값: ω_I = 1000 rpm, ω_T = 300 rpm (구동), 1200 rpm (역구동).
    impeller, turbine, _ = two_mode_converter_torques(converter, 1, 1000rpm, 300rpm)
    @test impeller ≈ 68.816 atol = 1e-3
    @test turbine ≈ -125.282 atol = 1e-3
    impeller, turbine, _ = two_mode_converter_torques(converter, 2, 1000rpm, 1200rpm)
    @test impeller ≈ -46.994 atol = 1e-3
    @test turbine ≈ -impeller
    # 편미분을 중앙 차분과 비교한다.
    for mode in (1, 2)
        speeds = (1000rpm, mode == 1 ? 730rpm : 1130rpm)
        _, _, slopes = two_mode_converter_torques(converter, mode, speeds...)
        step = 1e-6
        plus = two_mode_converter_torques(converter, mode, speeds[1] + step, speeds[2])
        minus = two_mode_converter_torques(converter, mode, speeds[1] - step, speeds[2])
        @test slopes[1] ≈ (plus[1] - minus[1]) / (2step) rtol = 1e-6
        @test slopes[3] ≈ (plus[2] - minus[2]) / (2step) rtol = 1e-6
        plus = two_mode_converter_torques(converter, mode, speeds[1], speeds[2] + step)
        minus = two_mode_converter_torques(converter, mode, speeds[1], speeds[2] - step)
        @test slopes[2] ≈ (plus[1] - minus[1]) / (2step) rtol = 1e-6
        @test slopes[4] ≈ (plus[2] - minus[2]) / (2step) rtol = 1e-6
    end
    @test next_mode(converter, 1, 1) == 2
    @test next_mode(converter, 2, 1) == 1
    @test_throws ArgumentError TwoModeTorqueConverter(; speed_band_rpm=0)
end
