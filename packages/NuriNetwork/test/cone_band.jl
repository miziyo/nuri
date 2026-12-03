# 045 Cone Clutch 위치 경계의 반올림 띠를 검증한다: 경계에 붙어 쉬던 링이 사건 순간 떠나는 재현 모델,
# 밀어붙이는 쪽의 대조, 시작 모드의 감시 값 불변식, 반올림 위치의 감시 값, Synchronizer 손 조립 (SY2, SY3).
# 재현 모델은 prototypes/045-event-zero-guard/repro.jl이고 Synchronizer 도우미 (synchronizer_system)는
# network_robustness.jl에 있으므로 그 파일 뒤에 포함한다.

using NuriODE: BDF, NDF

# 재현 모델: 질량 0.5 kg (s), 링이 간격 경계 (x = gap = 3 mm)에 서 있는 ConeClutch conserving (연결 점성 0),
# 힘 원천 (s)의 입력은 0.5 s에 0 N에서 step_force_N [N]으로 바뀌는 계단이다.
# 출력 행: 1 센서 속도 v [m/s], 2 센서 위치 [m], 3 cone X [m].
function band_repro_system(step_force_N)
    network = PhysicalNetwork()
    add_component!(network, "ms", TranslationalMotionSensor(), "s", "ground")
    add_component!(network, "m", Mass(; mass_kg=0.5), "s")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=1.0), "b")
    add_component!(network, "jf", Inertia(; inertia_kg_m2=1.0), "f")
    add_component!(network, "cone", ConeClutch(; shift_linkage=:conserving, initial_position_m=0.003,
        linkage_viscous_N_s_m=0.0), "b", "f", "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "f", NuriSystem.Step(0.5, 0.0, step_force_N; zero_crossing=true))
    connect!(system, ("f", 1), ("net", 1))
    return system
end

# 위치 x [m]에서 연결 모드 link_mode (클러치 모드 2)의 감시 함수 5개를 계산한다.
# 점은 S 속도 v_S = 0, 회전 속도 0이다 (회로망 해의 S 속도는 점의 z[3]).
function band_guard_values(component, link_mode, position_m)
    cone_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:5)
    point = NetworkPoint(zeros(4), [position_m], Float64[], 0.0)
    guard_values = zeros(5)
    guards!(guard_values, component, cone_view, point, NuriNetwork.cone_clutch_mode(2, link_mode))
    return guard_values
end

# 시작 모드의 연결 감시 함수 개수: l = 0이면 위치 감시 함수 둘 (1, 2), 그 밖이면 하나 (1)다.
# 링 접촉 (l = 1, 2)의 감시 2는 수직력 감시 함수라 시작 모드 정리가 맡으므로 세지 않는다.
function band_position_guard_count(link_mode)
    if link_mode == 0
        return 2
    end
    return 1
end

# Synchronizer 손 조립의 기록: 출력 행 1 ω_H, 3 ω_R, 5 dog X, 6 cone X (X2). 기록 k는 t = (k − 1) dt이고 dt = 1 ms다.
function band_synchronizer_outputs(model, method)
    result = simulate(synchronizer_system(model), method; t_end=3.0, n_steps=3000)
    return result.outputs["net"]
end

@testset "045. Cone Clutch 위치 경계의 반올림 띠" begin
    @testset "1. 재현 모델: 경계에 서 있던 링이 계단 순간 떠난다" begin
        # 맞는 해: 0.5 s부터 자유 운동. x(1) = 0.003 − ½ (0.01 / 0.5) 0.5² = 0.0005 m, v(1) = −0.01 m/s.
        methods = (
            ("DOPRI5", DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)),
            ("BDF", BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)),
            ("NDF", NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)),
        )
        for (label, method) in methods
            @testset "$label" begin
                result = simulate(band_repro_system(-0.01), method; t_end=1.0, n_steps=10)
                y = result.outputs["net"]
                @test abs(y[3, end] - 0.0005) <= 1e-7
                @test abs(y[1, end] - (-0.01)) <= 1e-7
                # 사건: 계단, 링이 띠를 지나 접촉을 떠남.
                @test length(result.events) == 2
            end
        end
    end

    @testset "2. 미는 쪽 계단은 링을 접촉에 둔다" begin
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        result = simulate(band_repro_system(0.01), method; t_end=1.0, n_steps=10)
        y = result.outputs["net"]
        # 링은 간격 경계를 떠나지 않고 스프링을 약 1e-8 m 누른다.
        @test y[3, end] > 0.003
    end

    @testset "3. 불변식: 시작 모드의 위치 감시 함수는 모두 음수다" begin
        # (이름, 부품, 기대하는 처음 연결 모드).
        cases = (
            ("x₀ 0, back_stop", ConeClutch(; shift_linkage=:conserving, initial_position_m=0.0), 0),
            ("x₀ 0.003", ConeClutch(; shift_linkage=:conserving, initial_position_m=0.003), 1),
            ("x₀ 0.0035, 잠김", ConeClutch(; shift_linkage=:conserving, initial_position_m=0.0035,
                initial_state=:locked), 1),
            ("x₀ −0.001, back_stop 없음", ConeClutch(; shift_linkage=:conserving, initial_position_m=-0.001,
                back_stop=false), 0),
            ("x₀ −0.001, 뒤 접촉", ConeClutch(; shift_linkage=:conserving, initial_position_m=-0.001), -1),
            ("direction :negative, x₀ −0.003", ConeClutch(; shift_linkage=:conserving, direction=:negative,
                initial_position_m=-0.003), 1),
        )
        for (label, component, expected_link_mode) in cases
            @testset "$label" begin
                start_mode = initial_mode(component)
                @test NuriNetwork.link_mode_part(start_mode) == expected_link_mode
                start_position = initial_states(component)[1]
                guard_values = band_guard_values(component, NuriNetwork.link_mode_part(start_mode), start_position)
                for index in 1:band_position_guard_count(expected_link_mode)
                    @test guard_values[index] < 0
                end
            end
        end
    end

    @testset "4. 반올림 위치의 감시 값" begin
        component = ConeClutch(; shift_linkage=:conserving)
        # 빈 구간 (l = 0)의 링이 간격 경계 위 반올림 (1e-16 m)에 있으면 링 접촉 감시 값 x − gap − ε은 음수다.
        empty_values = band_guard_values(component, 0, 0.003 + 1e-16)
        @test empty_values[1] < 0
        # 링 접촉 (l = 1)의 링이 간격 경계 아래 반올림 (4e-19 m)에 있으면 떠남 감시 값 gap − ε − x는 음수다.
        contact_values = band_guard_values(component, 1, 0.003 - 4e-19)
        @test contact_values[1] < 0
        # 빈 구간 (l = 0)의 링이 뒤 멈춤 아래 반올림 (−1e-60 m)에 있으면 뒤 멈춤 감시 값 −x − ε은 음수다.
        back_values = band_guard_values(component, 0, -1e-60)
        @test back_values[2] < 0
    end

    @testset "5. Synchronizer 손 조립" begin
        # Simscape 값: SY3 (dynamicmodal)의 2.004 s X2, SY2 (backlash)의 1.135 s X2와 끝 ω_H.
        simscape_x2_sy3 = -3.68768e-6
        simscape_x2_sy2 = 0.0030015259
        simscape_end_h_sy2 = 0.0144185845

        @testset "SY3 BDF rtol 1e-6" begin
            method = BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-9)
            y = band_synchronizer_outputs("dynamicmodal", method)
            @test size(y, 2) == 3001
            # 2.004 s 기록은 2005번째다. 고치기 전에는 0.00299488이었다.
            @test abs(y[6, 2005] - simscape_x2_sy3) <= 1e-6
        end

        @testset "SY3 DOPRI5 rtol 1e-13" begin
            method = DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16)
            y = band_synchronizer_outputs("dynamicmodal", method)
            @test size(y, 2) == 3001
            # 고치기 전에는 0.0029947이었다.
            @test abs(y[6, 2005] - simscape_x2_sy3) <= 1e-7
        end

        @testset "SY2 NDF rtol 1e-10" begin
            method = NDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
            y = band_synchronizer_outputs("backlash", method)
            @test size(y, 2) == 3001
            # 1.135 s 기록은 1136번째다. 고치기 전에는 0.0030509였다.
            @test abs(y[6, 1136] - simscape_x2_sy2) <= 1e-7
            @test abs(y[1, end] - simscape_end_h_sy2) <= 1e-5 * abs(simscape_end_h_sy2)
        end
    end
end
