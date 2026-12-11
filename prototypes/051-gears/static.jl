# 051 단위 테스트 4 (정적 흐름)의 기대값: 시제품 회로망 값과 BigFloat 직접 풀이를 함께 낸다.
# 회로망: 전달 포트 j (블록 표의 "전달 포트")는 자유 마디이고 흐름 원천 (입력 1 N·m 또는 1 N)을 단다.
# 다른 포트 i마다 속도 원천 v_i (마디 n_i − 기준)와 센서 (n_i − 포트 i)를 둔다.
# 센서 출력 = 기어 포트로 들어가는 흐름 (맞물림 흐름 + 점성). 출력 순서는 포트 순서 (j 제외).
include(joinpath(@__DIR__, "nuri_proto.jl"))
setprecision(BigFloat, 256)

geometry(alpha_deg, lead_deg, k) = ((cosd(alpha_deg) - k * tand(lead_deg)) / (cosd(alpha_deg) + k / tand(lead_deg)),
                                    max((cosd(alpha_deg) - k / tand(lead_deg)) / (cosd(alpha_deg) + k * tand(lead_deg)), 0.0))

function direct(p::Part, speeds)
    n = length(p.nodes)
    j = only(p.transmit)
    v = Vector{BigFloat}(undef, n)
    known = [i for i in 1:n if i != j]
    for (i, s) in zip(known, speeds)
        v[i] = big(s)
    end
    k = big.(p.kin)
    v[j] = -sum(k[i] * v[i] for i in known) / k[j]
    viscous = zeros(BigFloat, n)
    for (a, b, mu) in p.viscous
        dv = v[a] - (b == 0 ? big(0) : v[b])
        viscous[a] += big(mu) * dv
        if b != 0
            viscous[b] -= big(mu) * dv
        end
    end
    λ = (1 - viscous[j]) / k[j]
    vrel = v[p.L] - (p.ref == 0 ? big(0) : v[p.ref])
    ed = big(p.eta_d)
    er = big(p.eta_r)
    t = k[p.L] * λ
    for _ in 1:200
        x = 4t * vrel / big(p.pth)
        th = tanh(x)
        c = ed * (1 + th) / 2 + (1 - th) / (2er)
        cx = (ed - 1 / er) * (1 - th^2) / 2
        f = t * c - k[p.L] * λ
        df = c + t * cx * 4vrel / big(p.pth)
        t -= f / df
    end
    mesh = zeros(BigFloat, n)
    mesh[p.L] = t
    mesh[j] = k[j] * λ
    if p.balance !== nothing
        bport, list = p.balance
        mesh[bport] = -sum(mesh[i] for i in list)
    end
    return [Float64(mesh[i] + viscous[i]) for i in known], Float64(v[j])
end

function network_value(p::Part, translational, speeds)
    net = PhysicalNetwork()
    n = length(p.nodes)
    j = only(p.transmit)
    known = [i for i in 1:n if i != j]
    names = ["P$i" for i in 1:n]
    for i in known
        if i in translational
            add_component!(net, "v$i", ControlledVelocitySource(), "n$i", "ground")
            add_component!(net, "s$i", ForceSensor(), "n$i", names[i])
        else
            add_component!(net, "v$i", ControlledAngularVelocitySource(), "n$i", "ground")
            add_component!(net, "s$i", TorqueSensor(), "n$i", names[i])
        end
    end
    if j in translational
        add_component!(net, "f", ControlledForceSource(), names[j], "ground")
        add_component!(net, "w", TranslationalMotionSensor(), names[j], "ground")
    else
        add_component!(net, "f", ControlledTorqueSource(), names[j], "ground")
        add_component!(net, "w", RotationalMotionSensor(), names[j], "ground")
    end
    domains = [i in translational ? MechanicalTranslational : MechanicalRotational for i in 1:n]
    renamed = Part(names, p.kin, p.L, p.ref, p.transmit, p.balance, p.eta_d, p.eta_r, p.pth, p.viscous)
    add_component!(net, "gear", MeshG(renamed, domains, Float64[]), names...)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    inputs = [speeds..., 1.0]
    for (k, value) in enumerate(inputs)
        add_block!(system, "c$k", Constant(value))
        connect!(system, ("c$k", 1), ("net", k))
    end
    result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.1, n_steps=2)
    y = result.outputs["net"]
    m = length(known)
    return [y[i, end] for i in 1:m], y[m + 1, end]
end

wg = geometry(17.5, 20.0, 0.08)
ls = geometry(14.5, 15.0, 0.08)
cases = [
    ("SimpleGear g 2 opposite η 0.9 p 0.5 μ (0.1, 0.2), ω_B 2", simple_gear("B", "F"; g=2.0, s=-1.0, eta=0.9, pth=0.5, mu=(0.1, 0.2)), Int[], [2.0]),
    ("SimpleGear 같은 값, ω_B −2", simple_gear("B", "F"; g=2.0, s=-1.0, eta=0.9, pth=0.5, mu=(0.1, 0.2)), Int[], [-2.0]),
    ("RackAndPinion r 0.05 negative η 0.85 p 0.3 μ (0.01, 0.5), ω_P 3", rack_pinion("P", "R"; r=-0.05, eta=0.85, pth=0.3, muP=0.01, muR=0.5), [2], [3.0]),
    ("WormGear R 10 left geometry (17.5°, 20°, 0.08) p 0.5 μ (0.01, 0.05), ω_G 0.5", worm_gear("W", "G"; R=10.0, sigma=-1.0, eta_wg=wg[1], eta_gw=wg[2], pth=0.5, mu=(0.01, 0.05)), Int[], [0.5]),
    ("WormGear 같은 값, ω_G −0.5", worm_gear("W", "G"; R=10.0, sigma=-1.0, eta_wg=wg[1], eta_gw=wg[2], pth=0.5, mu=(0.01, 0.05)), Int[], [-0.5]),
    ("WormGear R 8 right η_WG 0.7 η_GW −0.2 p 0.5, ω_G 0.5", worm_gear("W", "G"; R=8.0, sigma=1.0, eta_wg=0.7, eta_gw=-0.2, pth=0.5), Int[], [0.5]),
    ("Leadscrew ℓ 0.01 right geometry (14.5°, 15°, 0.08) p 0.5 μ 0.001, v_N 0.02", leadscrew("S", "N"; lead=0.01, sigma=1.0, eta_sn=ls[1], eta_ns=ls[2], pth=0.5, mu=0.001), [2], [0.02]),
    ("CycloidalDrive 20/24 η_BF 0.9 η_FB 0.3 p 0.5, ω_B 3", cycloidal("B", "F"; r=0.2, eff_bf=0.9, eff_fb=0.3, pth=0.5), Int[], [3.0]),
    ("CycloidalDrive 같은 값, ω_B 0.3 (tanh가 휘는 곳)", cycloidal("B", "F"; r=0.2, eff_bf=0.9, eff_fb=0.3, pth=0.5), Int[], [0.3]),
    ("WormGear R 8 right η_WG 0.7 η_GW −0.2 p 0.5, ω_G 0.01 (tanh가 휘는 곳)", worm_gear("W", "G"; R=8.0, sigma=1.0, eta_wg=0.7, eta_gw=-0.2, pth=0.5), Int[], [0.01]),
    ("CycloidalDrive 링 회전 같은 값, ω_B 3, ω_R 0.4", cycloidal_ring("B", "R", "F"; r=0.2, eff_bf=0.9, eff_fb=0.3, pth=0.5), Int[], [3.0, 0.4]),
    ("SunPlanetBevel g 1.5 right η 0.9 p 0.5 μ 0.01, ω_C 0.3, ω_S 2", bevel("C", "P", "S"; g=1.5, sigma=-1.0, eta=0.9, pth=0.5, mu=0.01), Int[], [0.3, 2.0]),
    ("SunPlanetWormGear R 10 right η_WG 0.8 η_GW 0.5 p 0.5 μ (0.01, 0.005), ω_C 0.3, ω_S 1.2", sun_planet_worm("C", "W", "S"; R=10.0, sigma=1.0, eta_wg=0.8, eta_gw=0.5, pth=0.5, mu=(0.01, 0.005)), Int[], [0.3, 1.2]),
]
println("geometry Worm (17.5, 20, 0.08): ", repr.(wg), "  Leadscrew (14.5, 15, 0.08): ", repr.(ls))
for (label, part, translational, speeds) in cases
    d, vj = direct(part, speeds)
    nv, nj = network_value(part, translational, speeds)
    println(label)
    println("   sensors ", join(repr.(d), ", "), "  free speed ", repr(vj), "  network diff ", maximum(abs.(nv .- d)), " ", abs(nj - vj))
end
