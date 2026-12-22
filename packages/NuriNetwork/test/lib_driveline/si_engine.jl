# 작업 213: SI Combustion Cylinder 식, 모드 차트, Spark Ignition Engine 조립을 확인한다.

@testset "213 SI Combustion Cylinder, Spark Ignition Engine" begin
    cylinder = SICombustionCylinder(; bore_m=0.0725, stroke_m=0.0805, discharge_coefficient=0.9)
    @test NuriSystem.n_inputs(cylinder) == 7
    @test NuriSystem.n_outputs(cylinder) == 8
    # 부피: BDC − TDC = 행정 부피, TDC = V_c. PC 탐침 V(230°) = 320.289 cm³, V(340°) = 46.0341 cm³.
    displacement = pi * 0.03625^2 * 0.0805
    @test si_cylinder_volume(cylinder, 180.0)[1] - si_cylinder_volume(cylinder, 0.0)[1] ≈ displacement
    @test si_cylinder_volume(cylinder, 0.0)[1] ≈ displacement / 10
    @test si_cylinder_volume(cylinder, 230.0)[1] * 1e6 ≈ 320.289 atol = 1e-3
    @test si_cylinder_volume(cylinder, 340.0)[1] * 1e6 ≈ 46.0341 atol = 1e-4
    # dV/dθ를 중앙 차분과 비교한다.
    step_deg = 1e-5
    difference = (si_cylinder_volume(cylinder, 70.0 + step_deg)[1] - si_cylinder_volume(cylinder, 70.0 - step_deg)[1]) /
                 deg2rad(2step_deg)
    @test si_cylinder_volume(cylinder, 70.0)[2] ≈ difference rtol = 1e-7

    # 모드 차트: 밸브 각 기본값 IVO 705, IVC 230, EVO 485, EVC 10.
    mode = NuriSystem.simulation_internal_state(cylinder)
    @test (mode.intake_open_deg, mode.intake_close_deg, mode.exhaust_open_deg, mode.exhaust_close_deg) ==
          (705.0, 230.0, 485.0, 10.0)
    running = 2000 * pi / 30
    # ca₀ = 0은 겹침 안이라 느린 흡기 (1)로 시작한다 (PC MATLAB 탐침).
    @test NuriNetwork.si_initial_chart(mode, 0.0, running) == 1
    # 원본 시작 조건은 IVO > 360°일 때 흡기를 IVO ≤ ca₀로만 본다. 그래서 100°도 첫 모드 (1)다.
    @test NuriNetwork.si_initial_chart(mode, 100.0, running) == 1
    @test NuriNetwork.si_initial_chart(mode, 300.0, running) == 11
    @test NuriNetwork.si_initial_chart(mode, 600.0, running) == 12
    @test NuriNetwork.si_initial_chart(mode, 300.0, 0.0) == 2
    # 정상 흐름: 10 → 11 (IVC) → 12 (EVO) → 14 (IVO, TDC 걸친 겹침) → 10 (EVC).
    mode.chart = 10
    mode.phase = 1
    @test NuriNetwork.si_next_chart(mode, 230.0, running) == 11
    mode.chart = 11
    mode.phase = 2
    @test NuriNetwork.si_next_chart(mode, 400.0, running) == 11
    @test NuriNetwork.si_next_chart(mode, 485.0, running) == 12
    mode.chart = 12
    @test NuriNetwork.si_next_chart(mode, 705.0, running) == 14
    mode.chart = 14
    mode.phase = 1
    @test NuriNetwork.si_next_chart(mode, 5.0, running) == 14
    @test NuriNetwork.si_next_chart(mode, 10.0, running) == 10
    # 느린 흐름 (PC 탐침 시작): 3 → 5 (IVO) → 10 (EVC, ω > 10 rpm).
    mode.chart = 3
    mode.phase = 2
    @test NuriNetwork.si_next_chart(mode, 705.0, running) == 5
    mode.chart = 5
    mode.phase = 1
    @test NuriNetwork.si_next_chart(mode, 10.0, running) == 10
    @test NuriNetwork.si_next_chart(mode, 10.0, 0.5) == 1

    # 내부 EGR (PC 탐침): 겹침 2.08333 ms, Pex 117.992, Pim 98.8094 kPa → 3.70712e-4.
    mode.exhaust_close_time_s = 0.960833333333
    mode.intake_open_time_s = 0.95875
    mode.intake_open_exhaust_Pa = 117992.0
    mode.intake_open_manifold_Pa = 98809.4
    @test NuriNetwork.si_residual_fraction(mode) ≈ 3.70712e-4 rtol = 1e-4

    # 점화 (PC 탐침 사건 값): P_ivc 98.8095 kPa, AFR 14.6, 점화 340° → ΔT 2462.43 K, T₃ 2946.66 K, p₃ 6794.48 kPa.
    mode.chart = 11
    mode.residual_fraction = 3.70712e-4
    mode.intake_close_pressure_Pa = 98809.5
    mode.intake_close_temperature_K = 298.15
    mode.intake_close_volume_m3 = si_cylinder_volume(cylinder, 230.0)[1]
    mode.air_fuel_ratio = 14.6
    inputs = [1.0, 14.6, 0.0, 0.0, 98809.5, 340.0, running]
    NuriNetwork.si_ignite!(mode, cylinder, inputs, 0.0)
    @test mode.burning
    @test mode.spark_deg == 340.0
    @test mode.temperature_rise_K ≈ 2462.43 atol = 0.01
    @test mode.burn_temperature_K ≈ 2946.66 atol = 0.01
    @test mode.burn_pressure_Pa ≈ 6794.48e3 rtol = 1e-5
    # 점화 창 (270° ~ 450°) 밖이면 점화하지 않는다.
    late = NuriSystem.simulation_internal_state(cylinder)
    late.chart = 11
    late.intake_close_pressure_Pa = 98809.5
    NuriNetwork.si_ignite!(late, cylinder, [1.0, 14.6, 0.0, 0.0, 98809.5, 460.0, running], 0.0)
    @test !late.burning

    @test_throws ArgumentError SICombustionCylinder(; compression_ratio=1)
    @test_throws ArgumentError SICombustionCylinder(; rod_length_m=0.03)
    @test_throws ArgumentError SparkIgnitionEngine(; cylinders=5)

    # 조립: 회로망 부품 넷, 실린더 블록과 입력 이득 블록이 시스템에 들어간다.
    engine = SparkIgnitionEngine(; cylinders=4)
    network = PhysicalNetwork()
    add_spark_ignition_engine!(network, "engine", engine, "f")
    # 크랭크 입력 4 (일률), 출력 5 (crkpos 4, ω). 점화기 입력 6 (IgSw, crkpos 4, SA), 출력 4.
    @test network_signal_offsets(network, "engine_intake") == (4 + 6, 5 + 4)
    @test_throws ArgumentError network_signal_offsets(network, "missing")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    connect_spark_ignition_engine!(system, "engine", engine, network, "net")
    @test "engine_cyl4" in system.names
    @test "engine_Thr" in system.names
end
