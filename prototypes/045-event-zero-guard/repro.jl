# 045 재현: cone 링이 간격 경계 (x = gap = 3 mm)에 정확히 서 있다가 (연결 모드 1, 감시 함수 gap − x = 0) 0.5 s 힘 계단으로 당겨진다.
# 질량 0.5 kg (s, 처음 속도 0), ConeClutch conserving (연결 점성 0, 처음 위치 0.003), 힘 −0.01 N (0.5 s부터).
# 맞는 해: 0.5 s부터 링은 접촉을 바로 떠나 자유 운동한다. x(t) = 0.003 − ½ (0.01/0.5) (t − 0.5)², x(1) = 0.0005, v(1) = −0.01.
# 고치기 전: 링이 연결 모드 1에 남아 k (x − gap) 스프링이 x = gap − 1e-8에 붙든다.
using NuriNetwork
using NuriSystem
using NuriODE
using Printf

function zero_guard_system()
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
    add_block!(system, "f", NuriSystem.Step(0.5, 0.0, -0.01; zero_crossing=true))
    connect!(system, ("f", 1), ("net", 1))
    return system
end

for (label, method) in (("DOPRI5", DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)),
        ("BDF", BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)),
        ("NDF", NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)))
    result = simulate(zero_guard_system(), method; t_end=1.0, n_steps=10)
    y = result.outputs["net"]
    # 출력: ms (v, x), cone X
    @printf("%s: x(1) %.12g (맞는 값 0.0005), v(1) %.12g (−0.01), cone X %.12g, 사건 %d\n", label, y[2, end], y[1, end], y[3, end],
        length(result.events))
end
