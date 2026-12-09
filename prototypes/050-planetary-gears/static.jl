# 050 단위 테스트 3 (정적 토크)의 기대값: 시제품 회로망 값과 BigFloat 직접 풀이를 함께 낸다.
# 회로망: 원천 vL (각속도 ω_L, 마디 nL − 기준), 센서 sL (nL − L), 원천 vC (ω_C, nC − 기준), 센서 sC (nC − C),
# 토크 원천 (자유 마디 F, 입력 1 N·m). 맞물림 포트: kind 표의 (C, X, Y). 손실 쪽 L은 SP S, RP P, PP Pi.
# 센서 출력 = 기어 포트로 들어가는 토크 (맞물림 토크 + 점성).
include(joinpath(@__DIR__, "nuri_proto.jl"))
setprecision(BigFloat, 256)

function direct(kind, g, eta, p, mu, wL, wC, tF)
    # 손실 쪽 토크 t_L을 BigFloat Newton으로 구한다. 자유 마디의 맞물림 토크 = tF.
    g, eta, p, mu, wL, wC, tF = big.((g, eta, p, mu, wL, wC, tF))
    w = wL - wC
    other = kind == :RP ? -1 / g : 1 / g     # SP: t_S = t_P/g + Trq, PP: t_Pi = t_Po/g + Trq, RP: t_P = −t_R/g + Trq
    t = other * tF
    for _ in 1:100
        x = 4t * w / p
        k = ((1 - eta^2) * tanh(x) + 2eta - eta^2 - 1) / (2eta)
        kx = (1 - eta^2) / (2eta) * sech(x)^2
        f = t - other * tF - t * k
        df = 1 - k - t * kx * 4w / p
        t -= f / df
    end
    torque_L = t + mu * w
    torque_C = -t - tF - mu * w
    return Float64(torque_L), Float64(torque_C)
end

function network_value(kind, g, eta, p, mu, wL, wC, tF)
    net = PhysicalNetwork()
    # 포트 이름: C, L (손실 쪽), F (자유)
    nodes = kind == :RP ? ("C", "L", "F") : ("C", "F", "L")
    add_component!(net, "vL", ControlledAngularVelocitySource(), "nL", "ground")
    add_component!(net, "sL", TorqueSensor(), "nL", "L")
    add_component!(net, "vC", ControlledAngularVelocitySource(), "nC", "ground")
    add_component!(net, "sC", TorqueSensor(), "nC", "C")
    add_component!(net, "tF", ControlledTorqueSource(), "F", "ground")
    add_component!(net, "mesh", MeshP(kind, g, eta, Float64[], Float64[], p, mu), nodes...)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    for (k, v) in enumerate((wL, wC, tF))
        add_block!(system, "c$k", Constant(v))
        connect!(system, ("c$k", 1), ("net", k))
    end
    result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.1, n_steps=2)
    y = result.outputs["net"]
    return y[1, end], y[2, end]
end

cases = [(:SP, 2.0, 0.9, 0.5, 0.1, 2.0, 0.3, 1.0), (:SP, 2.0, 0.9, 0.5, 0.1, -2.0, 0.3, 1.0),
         (:RP, 3.0, 0.8, 0.2, 0.05, 1.5, -0.4, 1.0), (:RP, 3.0, 0.8, 0.2, 0.05, -1.5, -0.4, 1.0),
         (:PP, 1.5, 0.85, 0.3, 0.02, 0.7, 0.1, 1.0), (:SP, 2.0, 0.9, 0.5, 0.0, 0.31, 0.3, 1.0)]
for c in cases
    d = direct(c...)
    n = network_value(c...)
    println(c, "  direct ", repr(d[1]), " ", repr(d[2]), "  network diff ", abs(n[1] - d[1]), " ", abs(n[2] - d[2]))
end
