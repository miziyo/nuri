# 작업 311o: Battery Single Particle의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# 회로: 제어 전류원이 전지 +로 I(t)를 넣는다 (I > 0 충전). 열 포트 H는 대류 0.5 W/K로 298.15 K 주변에 연결한다.
# - S1: 기본 매개변수 (OCV는 Nuri 기본 곡선), I = 3 sin(2π t/300 + 0.2) A, 600 s.
# - S2: SEI와 도금을 켜고 I = 8 sin(2π t/300 + 0.2) A, 600 s (충전 반주기에 도금, 방전 반주기에 벗김).
# 기록 (출력 순서): 단자 전압 V, 온도 T.
# 기준해: 블록 docstring의 식 (PC 정리 사양)을 여기서 따로 쓴 상미분 방정식을 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
# 전류가 주어지므로 대수식이 없다. 모드 (충전/방전)는 I의 부호다.
module ElectricalBatterySingleParticleFixtures

using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export SINGLE_PARTICLE_CASE_NAMES, SINGLE_PARTICLE_CASES, single_particle_case_system,
    single_particle_reference_outputs, single_particle_relative_error

const SINGLE_PARTICLE_CASE_NAMES = ("S1", "S2")
const SINGLE_PARTICLE_CASES = Dict(name => (stop_s=600.0, steps=300) for name in SINGLE_PARTICLE_CASE_NAMES)
const AMPLITUDE_A = Dict("S1" => 3.0, "S2" => 8.0)
const PHASE = 0.2
const PERIOD_S = 300.0
const AMBIENT_K = 298.15
const CONVECTION_W_K = 0.5

side_reactions(name) = name == "S2"
single_particle_block(name) = BatterySingleParticle(; sei=side_reactions(name), plating=side_reactions(name))

"""
    single_particle_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이고 입력은 전류 I다.
"""
function single_particle_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "battery", single_particle_block(name), "p", "ground", "h")
    add_component!(network, "source", ControlledCurrentSource(), "p", "ground")
    add_component!(network, "convection", ConvectiveHeatTransfer(; area_m2=1, coefficient_W_m2_K=CONVECTION_W_K),
        "h", "ambient")
    add_component!(network, "ambient", TemperatureSource(; temperature_K=AMBIENT_K), "ambient")
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    add_component!(network, "temperature", TemperatureSensor(), "h", "ground")
    system = BlockSystem()
    add_block!(system, "current", SineWave(; amplitude=AMPLITUDE_A[name], frequency_Hz=1 / PERIOD_S, phase_rad=PHASE))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("current", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해 (기본 매개변수를 값으로 다시 적는다)

const F = 96485.33
const F_SIDE = 96485.0
const RGAS = 8.314
const TREF = 298.15
const LA, LS, LC = 3.4e-5, 2.5e-5, 8e-5
const NA_E, NS_E, NC_E = 10, 5, 10
const AREA = 0.18
const RA, RC = 5e-6, 5e-8
const NA, NC = 10, 10
const EPSA, EPSC = 0.58, 0.374
const CMAXA, CMAXC = 30555.0, 22806.0
const XMAXA, XMAXC = 0.811, 0.74
const XMINA, XMINC = 0.0132, 0.035
const DA, DC = 3e-15, 5.9e-20
const SIGA, SIGC = 100.0, 0.5
const KA, KC = 8.8e-14, 2.8e-13
const EPSE = (0.3874, 0.45, 0.5725)
const BRUG = 1.5
const KAPPA, DE, TPLUS = 0.29, 2e-10, 0.363
const CTH = 77.0
const SEI_VM, SEI_NU, SEI_D, SEI_KAPPA, SEI_E = 5e-3, 2.0, 1e-20, 5e-6, 39000.0
const PL_I, PL_E, PL_BETA = 3e-4, 3000.0, 0.5
const SURFACE = 3 * EPSA * LA * AREA / RA

arr(value, energy, T) = value * exp(energy / RGAS * (1 / TREF - 1 / T))
current(name, t) = AMPLITUDE_A[name] * sin(2pi * t / PERIOD_S + PHASE)

ocv_anode(z) = 0.08 + 0.9 * exp(-20 * z) + 0.05 * (1 - z)
ocv_cathode(z) = 4.3 - 0.6 * z - 0.3 * z^8
# 표 (39점) 선형 보간, 밖은 끝값.
function table(f, z)
    points = range(0.0, 1.0; length=39)
    if z <= 0
        return f(0.0)
    elseif z >= 1
        return f(1.0)
    end
    k = min(floor(Int, z * 38) + 1, 38)
    z0, z1 = points[k], points[k + 1]
    return f(z0) + (f(z1) - f(z0)) * (z - z0) / (z1 - z0)
end
anode_U(c) = table(ocv_anode, (c / CMAXA - XMINA) / (XMAXA - XMINA))
cathode_U(c) = table(ocv_cathode, (c / CMAXC - XMINC) / (XMAXC - XMINC))

function shell_mean(c)
    n = length(c)
    weights = [k < n ? k^2 : n * (n - 1) / 2 for k in 1:n]
    return sum(weights .* c) / sum(weights)
end

function inverse_sinh(q)
    if abs(q) <= sinh(5.0)
        return asinh(q)
    end
    return sign(q) * (5 + (abs(q) - sinh(5.0)) / cosh(5.0))
end

logistic(u) = 1 / (1 + exp(-u / 0.0005))

function layout(name)
    electrolyte = (NA + NC + 1):(NA + NC + NA_E + NS_E + NC_E)
    temperature = last(electrolyte) + 1
    return (anode=1:NA, cathode=(NA + 1):(NA + NC), electrolyte=electrolyte, temperature=temperature,
        sei=temperature + 1, reversible=temperature + 2, irreversible=temperature + 3)
end

function initial_state(name)
    soc = 0.5
    side = side_reactions(name) ? SURFACE * 1e-7 * SEI_NU / SEI_VM : 0.0
    z_c = 1 - soc - side / (LC * AREA * EPSC * CMAXC * (XMAXC - XMINC))
    state = vcat(fill(CMAXA * (XMINA + soc * (XMAXA - XMINA)), NA), fill(CMAXC * (XMINC + z_c * (XMAXC - XMINC)), NC),
        fill(1200.0, NA_E + NS_E + NC_E), [298.15])
    if side_reactions(name)
        append!(state, (1e-7, 0.0, 0.0))
    end
    return state
end

# 단자 전압, 발열, 부반응 전류, 도금 속도.
function cell(name, x, I)
    ix = layout(name)
    T = x[ix.temperature]
    vt = RGAS * T / F
    ca = x[ix.anode]
    cc = x[ix.cathode]
    ce = x[ix.electrolyte]
    Ua = anode_U(ca[end])
    Uc = cathode_U(cc[end])
    mta = Ua - anode_U(shell_mean(ca))
    mtc = Uc - cathode_U(shell_mean(cc))
    ohm_a = I * LA / (2 * AREA * arr(SIGA, 3000, T))
    ohm_c = I * LC / (2 * AREA * arr(SIGC, 3000, T))
    kap = arr(KAPPA, 11000, T)
    ohm_e = I / (2 * AREA) * (LA / (kap * EPSE[1]^BRUG) + 2 * LS / (kap * EPSE[2]^BRUG) + LC / (kap * EPSE[3]^BRUG))
    eta_e = 2 * (1 - TPLUS) * vt * log(ce[end] / ce[1] - 1e-7)
    charging = I > 0
    xa = ca[end] / CMAXA
    xc = cc[end] / CMAXC
    fa = charging ? logistic(0.9998 - xa) : logistic(xa - 0.005)
    fc = charging ? logistic(xc - 0.002) : logistic(0.995 - xc)
    Ja = I / (AREA * LA)
    Jc = -I / (AREA * LC)
    mean_a = sum(ce[1:NA_E]) / NA_E
    mean_c = sum(ce[(end - NC_E + 1):end]) / NC_E
    i0a = fa * F * arr(KA, 13000, T) * sqrt(ca[end] * (CMAXA - ca[end]) * mean_a)
    i0c = fc * F * arr(KC, 20000, T) * sqrt(cc[end] * (CMAXC - cc[end]) * mean_c)
    eta_a = 2 * vt * inverse_sinh(-Ja * RA / (6 * EPSA * i0a))
    eta_c = 2 * vt * inverse_sinh(-Jc * RC / (6 * EPSC * i0c))
    eta_sei = 0.0
    j_sei = 0.0
    j_pl = 0.0
    plating = (0.0, 0.0)
    if side_reactions(name)
        delta = x[ix.sei]
        eta_sei = I / SURFACE * delta / arr(SEI_KAPPA, SEI_E, T)
        j_sei = F_SIDE * arr(SEI_D, SEI_E, T) * ca[end] / delta
        jstar = -2 * arr(PL_I, PL_E, T) * sinh(F_SIDE * (Ua + eta_a) / (2 * RGAS * T))
        if jstar >= 0
            j_pl = jstar
            plating = (PL_BETA * SURFACE * jstar / F_SIDE, (1 - PL_BETA) * SURFACE * jstar / F_SIDE)
        elseif x[ix.reversible] > 0
            scaled = 1e8 * x[ix.reversible]
            j_pl = scaled / (1 + scaled) * jstar
            plating = (SURFACE * j_pl / F_SIDE, 0.0)
        end
    end
    V = Uc - Ua + ohm_c + ohm_a + (eta_c - eta_a) + ohm_e + eta_e + eta_sei
    Q = I * ((eta_c - eta_a) + eta_e + ohm_e + mtc - mta + ohm_c + ohm_a + eta_sei)
    return (V=V, Q=Q, Ja=Ja, Jc=Jc, j_sei=j_sei, j_pl=j_pl, plating=plating, T=T)
end

function particle_rates!(dx, c, range, radius, D, flux)
    n = length(c)
    h = radius / n
    k1 = D / h^2
    dx[range[1]] = 2 * k1 * (c[2] - c[1])
    for k in 2:(n - 1)
        dx[range[k]] = k1 * ((k - 1) / k * c[k - 1] - 2 * c[k] + (k + 1) / k * c[k + 1])
    end
    dx[range[n]] = 2 * k1 * (c[n - 1] - c[n]) + 2 * (n + 1) / n * flux / (F * h)
    return nothing
end

function rates!(dx, x, name, t)
    ix = layout(name)
    I = current(name, t)
    s = cell(name, x, I)
    T = s.T
    particle_rates!(dx, x[ix.anode], ix.anode, RA, arr(DA, 39000, T), s.Ja * RA / (3 * EPSA) - s.j_sei - s.j_pl)
    particle_rates!(dx, x[ix.cathode], ix.cathode, RC, arr(DC, 35000, T), s.Jc * RC / (3 * EPSC))
    # 전해질 칸: 폭, 유효 확산 계수, 다공도, 반응 항.
    De = arr(DE, 26600, T)
    widths = vcat(fill(LA / NA_E, NA_E), fill(LS / NS_E, NS_E), fill(LC / NC_E, NC_E))
    regions = vcat(fill(1, NA_E), fill(2, NS_E), fill(3, NC_E))
    Deff = [De * EPSE[r]^BRUG for r in regions]
    source = [r == 1 ? s.Ja : (r == 3 ? s.Jc : 0.0) for r in regions]
    ce = x[ix.electrolyte]
    m = length(ce)
    faces = zeros(m + 1)
    for i in 1:(m - 1)
        if regions[i] == regions[i + 1]
            faces[i + 1] = Deff[i] * (ce[i + 1] - ce[i]) / widths[i]
        else
            theta = widths[i] / (widths[i] + widths[i + 1])
            Dface = Deff[i] * Deff[i + 1] / (theta * Deff[i] + (1 - theta) * Deff[i + 1])
            faces[i + 1] = Dface * 2 * (ce[i + 1] - ce[i]) / (widths[i] + widths[i + 1])
        end
    end
    for i in 1:m
        dx[ix.electrolyte[i]] = ((faces[i + 1] - faces[i]) / widths[i] - (1 - TPLUS) * source[i] / F) /
            EPSE[regions[i]]
    end
    dx[ix.temperature] = (s.Q + CONVECTION_W_K * (AMBIENT_K - T)) / CTH
    if side_reactions(name)
        dx[ix.sei] = SEI_VM * s.j_sei / (F_SIDE * SEI_NU)
        dx[ix.reversible] = s.plating[1]
        dx[ix.irreversible] = s.plating[2]
    end
    return nothing
end

"""
    single_particle_reference_outputs(name, times)

시각마다 [V, T] 열을 쌓은 행렬이다.
"""
function single_particle_reference_outputs(name, times_s)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = initial_state(name)
    record(x, t) = (s = cell(name, x, current(name, t)); [s.V, s.T])
    values = reduce(hcat, [record(state, times_s[1])])
    # 전류 부호가 바뀌는 시각 (모드 전환)에서 적분을 끊는다.
    zeros_s = [(k * pi - PHASE) * PERIOD_S / (2pi) for k in 1:8]
    for k in 2:length(times_s)
        points = vcat(times_s[k - 1], filter(z -> times_s[k - 1] < z < times_s[k], zeros_s), times_s[k])
        for j in 2:length(points)
            problem = ODEProblem((dx, x, t) -> rates!(dx, x, name, t), state, (points[j - 1], points[j]))
            state = solve_ode(problem, method).x[:, end]
        end
        values = hcat(values, record(state, times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값 (온도는 298.15 K 위 변화로 잰다).
function single_particle_relative_error(result, reference)
    voltage = maximum(abs, result[1, :] .- reference[1, :]) / maximum(abs, reference[1, :])
    rise = max(1e-12, maximum(abs, reference[2, :] .- AMBIENT_K))
    temperature = maximum(abs, result[2, :] .- reference[2, :]) / rise
    return max(voltage, temperature)
end

end
