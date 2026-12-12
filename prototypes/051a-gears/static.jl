# 051a 단위 테스트 (정적 흐름)의 기대값: 시제품 회로망 값과 BigFloat 직접 풀이를 함께 낸다.
# 회로망 (051 static.jl과 같은 방식): B에 속도 원천 ω_B (n_B − 기준)와 센서 (n_B − B),
# F는 자유 마디이고 흐름 원천 u (F − 기준)와 운동 센서. 열 모델은 H에 온도 원천 T.
# 부품 추가 순서: 속도 원천, 센서, 흐름 원천, 운동 센서, (온도 원천), 기어. 입력 순서: ω_B, u, (E).
# 센서 출력 = 기어 B로 들어가는 흐름 (t_B + μ_B ω_B). 기어 F의 흐름 = u (−s g λ + μ_F ω_F = u).
include(joinpath(@__DIR__, "nuri_proto.jl"))
setprecision(BigFloat, 256)

function table_value(m, T, L)
    temps = big.(m.temps)
    loads = big.(m.loads)
    T = clamp(T, first(temps), last(temps))
    L = clamp(L, first(loads), last(loads))
    i = clamp(searchsortedlast(temps, T), 1, length(temps) - 1)
    j = clamp(searchsortedlast(loads, L), 1, length(loads) - 1)
    wa = (T - temps[i]) / (temps[i + 1] - temps[i])
    wb = (L - loads[j]) / (loads[j + 1] - loads[j])
    M = big.(m.matrix)
    low = M[i, j] + wa * (M[i + 1, j] - M[i, j])
    high = M[i, j + 1] + wa * (M[i + 1, j + 1] - M[i, j + 1])
    return low + wb * (high - low)
end

function direct(m::GearModel, wB, u, T, E)
    s = big(m.s)
    g = big(m.g)
    wB = big(wB)
    wF = wB / (s * g)
    tF = big(u) - big(m.muF) * wF                 # 점성을 뺀 F의 맞물림 토크
    λ = tF / (-s * g)
    if m.kind === :variable
        eta = clamp(big(E), big(m.emin), big(1))
        tB = λ
        for _ in 1:200
            x = 4tB * wB / big(m.pth)
            th = tanh(x)
            c = eta * (1 + th) / 2 + (1 - th) / (2eta)
            dc = (eta - 1 / eta) * (1 - th^2) / 2
            tB -= (tB * c - λ) / (c + tB * dc * 4wB / big(m.pth))
        end
    else
        th = tanh(4wF / big(m.wthr))
        a = abs(th)
        output = tF * wF < 0
        if m.kind === :load
            eta_o = 1 / (1 / big(m.eta) - g * big(m.Ti) / big(m.Tn))
            eta_i = big(m.eta) + g * big(m.Ti) / big(m.Tn)
            c = output ? 1 / (1 - a * (1 - eta_o)) : 1 / (1 + a * (1 / eta_i - 1))
            tB = c * λ + s * big(m.Ti) * th
        else
            tB = λ
            for _ in 1:400   # 표 칸 안에서 t_B에 대해 직선이므로 고정점 반복이 수렴한다
                eta = table_value(m, big(T), tB)
                c = output ? 1 / (1 - a * (1 - eta)) : 1 / (1 + a * (1 / eta - 1))
                tB = c * λ
            end
        end
    end
    return Float64(tB + big(m.muB) * wB), Float64(wF)
end

function network_value(m::GearModel, wB, u, T, E)
    net = PhysicalNetwork()
    add_component!(net, "v", ControlledAngularVelocitySource(), "nB", "ground")
    add_component!(net, "s", TorqueSensor(), "nB", "B")
    add_component!(net, "f", ControlledTorqueSource(), "F", "ground")
    add_component!(net, "w", RotationalMotionSensor(), "F", "ground")
    nodes = ("B", "F")
    if m.thermal !== nothing
        add_component!(net, "temp", TemperatureSource(; temperature_K=T), "H")
        nodes = ("B", "F", "H")
    end
    gear = m.kind === :variable ? VarGearP(m) : LoadGearP(m)
    add_component!(net, "gear", gear, nodes...)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    inputs = m.kind === :variable ? [wB, u, E] : [wB, u]
    for (k, value) in enumerate(inputs)
        add_block!(system, "c$k", Constant(value))
        connect!(system, ("c$k", 1), ("net", k))
    end
    result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.1, n_steps=2)
    y = result.outputs["net"]
    return y[1, end], y[2, end]
end

const DEFAULT_MATRIX = [0.85 0.8 0.75; 0.95 0.9 0.85; 0.85 0.8 0.7]
const DUMMY = ThermalSpec(1.0, 300.0, 1.0, 300.0)
load_gear = GearModel(; name="LD", kind=:load, g=3.0, s=-1.0, muB=0.01, muF=0.02, Ti=0.05, Tn=5.0, eta=0.85, wthr=0.05, ext=Ext[])
harmonic = GearModel(; name="HD", kind=:load, g=50.0, s=-1.0, muB=0.001, muF=0.01, Ti=0.002, Tn=5.0, eta=0.85, wthr=0.05, ext=Ext[])
table_gear = GearModel(; name="TL", kind=:table, g=2.0, s=-1.0, muB=0.01, muF=0.02, wthr=0.1,
    temps=[280.0, 300.0, 320.0], loads=[1.0, 5.0, 10.0], matrix=DEFAULT_MATRIX, thermal=DUMMY, ext=Ext[])
variable_gear = GearModel(; name="VE", kind=:variable, g=2.0, s=-1.0, muB=0.01, muF=0.02, emin=0.15, pth=0.5, ext=Ext[])
cases = [
    ("부하 의존 g 3 opposite τ_i 0.05 T_n 5 η 0.85 ω_th 0.05 μ (0.01, 0.02)", load_gear, 2.0, 1.0, 0.0, 0.0),
    ("같은 부품", load_gear, 2.0, -1.0, 0.0, 0.0),
    ("같은 부품", load_gear, -0.06, 1.0, 0.0, 0.0),
    ("같은 부품", load_gear, -0.06, -1.0, 0.0, 0.0),
    ("HarmonicDrive 100/102 부하 의존 τ_i 0.002 T_n 5 η 0.85 ω_th 0.05 μ (0.001, 0.01)", harmonic, 3.0, 1.0, 0.0, 0.0),
    ("온도·부하 g 2 opposite ω_th 0.1 μ (0.01, 0.02), 기본 표", table_gear, 3.0, 6.0, 310.0, 0.0),
    ("같은 부품", table_gear, 3.0, -6.0, 350.0, 0.0),
    ("같은 부품", table_gear, -3.0, 20.0, 290.0, 0.0),
    ("가변 효율 g 2 opposite η_min 0.15 p_th 0.5 μ (0.01, 0.02)", variable_gear, 2.0, 1.0, 0.0, 0.6),
    ("같은 부품", variable_gear, -0.1, 1.0, 0.0, 0.6),
    ("같은 부품", variable_gear, -0.1, 1.0, 0.0, 0.05),
    ("같은 부품", variable_gear, -0.1, -1.0, 0.0, 0.05),
    ("같은 부품", variable_gear, 2.0, 1.0, 0.0, 1.2),
    ("051 식 대조: η 0.15 (모드 1), 높은 동력", variable_gear, 2.0, 1.0, 0.0, 0.15),
    ("051 식 대조: η 0.3 (모드 1), 높은 동력", variable_gear, 2.0, 1.0, 0.0, 0.3),
]
for (label, m, wB, u, T, E) in cases
    d, wF = direct(m, wB, u, T, E)
    n, nF = try
        network_value(m, wB, u, T, E)
    catch err
        println(label, " | ω_B ", wB, ", u ", u, ", E ", E, " | network ERROR ", first(sprint(showerror, err), 80))
        continue
    end
    @printf("%s | ω_B %g, u %g, T %g, E %g | sensor %s  ω_F %s  network diff %.2e %.2e\n",
        label, wB, u, T, E, repr(d), repr(wF), abs(n - d), abs(nF - wF))
end
