# 작업 310r: SPICE NMOS, SPICE PMOS의 시험 모델과 기준해를 만든다.
#
# 회로 (공통 소스): 사인 원천 v_in = 1 V sin(2π 1 kHz t)와 직류 바이어스 V_bias를 직렬로 이어 원천 저항 10 kΩ을
# 거쳐 게이트 G에 넣는다. 드레인 D는 부하 2 kΩ을 거쳐 V_dd = 5 V에, 소스 S는 접지에, 벌크 B는 V_bb = −1 V에 잇는다
# (몸체 효과). 출력은 [드레인 전류 (V_dd에서 부하로), 게이트 전류 (원천에서 G로), 벌크 전류 (V_bb에서 B로)]다.
# 2 ms, 기록 40 구간. PMOS는 모든 원천의 부호를 바꾼다.
#
# 기준해는 블록 코드와 따로 쓴 문서 식과 회로 식이다. 극성 좌표에서 PMOS 회로는 NMOS 회로와 같고 출력만 p배다.
# 정적 경우는 V_G = v_in이고 미지수 (V_d, V_s) (안쪽 마디)를 유한 차분 야코비안 Newton으로 푼다. 전하 경우는 상태
# (G 기준 d, s, B 전압)가 모든 마디 전압을 정하고 (B는 원천에 고정), 마디 G, d, s의 전류 식이 dv/dt에 선형이다.
# 이 3×3 선형 식을 풀어 NuriODE DOPRI5 (rtol 1e-12)로 적분한다.
# - M1: NMOS Level 1 정적. L 10 µm, W 100 µm, KP 1e-4, VTO 1, GAMMA 0.5, PHI 0.6, LAMBDA 0.02, RD 10, RS 5.
#       V_bias 2 V (차단·포화·선형 세 영역).
# - M2: NMOS Level 3 정적. L 5 µm, W 50 µm, LD 0.5 µm, KP 1e-4, VTO 1, GAMMA 0.5, NSUB 1e15, XJ 0.3 µm, THETA 0.05,
#       ETA 1, VMAX 1e5, NFS 1e11, DELTA 0.5, KAPPA 0.2, RD 10, RS 5. V_bias 1.5 V (약반전을 지난다).
# - M3: NMOS Level 1 전하. 겹침 CGSO 1e-3, CGDO 5e-4, CGBO 1e-2 F/m, 접합 CBD 1e-7, CBS 1e-7 F, CJSW 1e-3 F/m,
#       PD = PS 1e-4 m, MJ 0.5, MJSW 0.33, PB 0.8. 용량 고리 (G–s–B)가 있다. 용량을 일부러 키워 시간 상수를 µs~ms로 둔다.
# - M4: NMOS Level 3 전하 (M2 + M3 용량), 처음 조건 ICVGS 1.5, ICVDS 3, ICVBS −1.
# - P1: PMOS Level 1 정적 (M1 매개변수). P2: PMOS Level 3 전하 (M4와 같음, 처음 조건 없음).
module ElectricalSpiceMOSFixtures

using LinearAlgebra
using NuriNetwork
using NuriCore: ConvergenceError
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SPICE_MOS_CASE_NAMES, SPICE_MOS_CASES, spice_mos_case_system, spice_mos_reference_outputs,
    spice_mos_relative_error

const SPICE_MOS_CASE_NAMES = ("M1", "M2", "M3", "M4", "P1", "P2")
const SPICE_MOS_CASES = Dict(name => (stop_s=2e-3, steps=40) for name in SPICE_MOS_CASE_NAMES)

const SOURCE_OHM = 1e4
const LOAD_OHM = 2e3
const SUPPLY_V = 5.0
const BULK_V = -1.0
const AMPLITUDE_V = 1.0
const FREQUENCY_HZ = 1e3

const LEVEL1 = (level=1, L=1e-5, W=1e-4, KP=1e-4, VTO=1.0, GAMMA=0.5, PHI=0.6, LAMBDA=0.02, RD=10.0, RS=5.0)
const LEVEL3 = (level=3, L=5e-6, W=5e-5, LD=5e-7, KP=1e-4, VTO=1.0, GAMMA=0.5, PHI=0.6, NSUB=1e15, XJ=3e-7,
    THETA=0.05, ETA=1.0, VMAX=1e5, NFS=1e11, DELTA=0.5, KAPPA=0.2, RD=10.0, RS=5.0)
const CHARGES = (CGSO=1e-3, CGDO=5e-4, CGBO=1e-2, junction_capacitance=true, CBD=1e-7, CBS=1e-7, CJSW=1e-3, PD=1e-4,
    PS=1e-4, MJ=0.5, MJSW=0.33, PB=0.8)
const INITIAL = (initial_condition=true, ICVGS=1.5, ICVDS=3.0, ICVBS=-1.0)

function case_keywords(name)
    if name == "M1" || name == "P1"
        return LEVEL1
    elseif name == "M2"
        return LEVEL3
    elseif name == "M3"
        return merge(LEVEL1, CHARGES)
    elseif name == "M4"
        return merge(LEVEL3, CHARGES, INITIAL)
    end
    return merge(LEVEL3, CHARGES)
end

polarity(name) = startswith(name, "P") ? -1.0 : 1.0
bias_V(name) = name == "M1" || name == "M3" || name == "P1" ? 2.0 : 1.5

function case_component(name)
    if startswith(name, "P")
        return SpicePMOS(; case_keywords(name)...)
    end
    return SpiceNMOS(; case_keywords(name)...)
end

function spice_mos_case_system(name)
    p = polarity(name)
    network = PhysicalNetwork()
    add_component!(network, "input", ACVoltageSource(; amplitude_V=AMPLITUDE_V * p, frequency_Hz=FREQUENCY_HZ), "in",
        "ground")
    add_component!(network, "bias", DCVoltageSource(; voltage_V=bias_V(name) * p), "biased", "in")
    add_component!(network, "supply", DCVoltageSource(; voltage_V=SUPPLY_V * p), "vdd", "ground")
    add_component!(network, "bulk_supply", DCVoltageSource(; voltage_V=BULK_V * p), "vbb", "ground")
    add_component!(network, "drain_current", CurrentSensor(), "vdd", "x")
    add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "x", "d")
    add_component!(network, "gate_current", CurrentSensor(), "biased", "y")
    add_component!(network, "source", Resistor(; resistance_Ohm=SOURCE_OHM), "y", "g")
    add_component!(network, "bulk_current", CurrentSensor(), "vbb", "b")
    add_component!(network, "transistor", case_component(name), "g", "d", "ground", "b")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 문서 식 (극성 좌표). 상수 k, q는 Nuri 전기 상수와 같은 값이다.

const BOLTZMANN = 1.3806226e-23  # 옛 SPICE 상수 (docs/problems/171 10번)
const CHARGE_C = 1.6021918e-19
const THERMAL_V = BOLTZMANN * 300.15 / CHARGE_C
const VACUUM = 8.854214871e-12

function model_parameters(name)
    keywords = case_keywords(name)
    level3 = keywords.level == 3
    effective = keywords.L - 2 * get(keywords, :LD, 0.0)
    cox = 3.9 * VACUUM / 1e-7
    silicon = 11.7 * VACUUM
    nsub = get(keywords, :NSUB, 0.0) * 1e6
    charges = haskey(keywords, :CGSO)
    return (level3=level3, beta=keywords.KP * keywords.W / effective, vbi=keywords.VTO - keywords.GAMMA * sqrt(0.6),
        gamma=keywords.GAMMA, phi=0.6, lambda=get(keywords, :LAMBDA, 0.0), leff=effective, ld=get(keywords, :LD, 0.0),
        xj=get(keywords, :XJ, 0.0), theta=get(keywords, :THETA, 0.0), eta=get(keywords, :ETA, 0.0), cox=cox,
        vmax=get(keywords, :VMAX, 0.0), u0=600e-4, nfs=get(keywords, :NFS, 0.0) * 1e4,
        fn=get(keywords, :DELTA, 0.0) * pi * silicon / (2 * cox * keywords.W),
        alpha=nsub > 0 ? 2 * silicon / (CHARGE_C * nsub) : 0.0, kappa=get(keywords, :KAPPA, 0.2), IS=1e-14,
        RD=keywords.RD, RS=keywords.RS, charges=charges,
        cgs=charges ? CHARGES.CGSO * keywords.W : 0.0, cgd=charges ? CHARGES.CGDO * keywords.W : 0.0,
        cgb=charges ? CHARGES.CGBO * effective : 0.0, cj=CHARGES.CBD, cjsw=CHARGES.CJSW * CHARGES.PD,
        initial=haskey(keywords, :ICVGS) ? (keywords.ICVGS, keywords.ICVDS, keywords.ICVBS) : nothing)
end

function level1(m, vgs, vds, vbs)
    if vbs <= 0
        von = m.vbi + m.gamma * sqrt(m.phi - vbs)
    elseif vbs <= 2 * m.phi
        von = m.vbi + m.gamma * (sqrt(m.phi) - vbs / (2 * sqrt(m.phi)))
    else
        von = m.vbi
    end
    if vgs <= von
        return 0.0
    elseif vds < vgs - von
        return m.beta * vds * ((vgs - von) - vds / 2) * (1 + m.lambda * vds)
    end
    return m.beta * (vgs - von)^2 * (1 + m.lambda * vds) / 2
end

function level3(m, vgs, vds, vbs)
    vbulk = vbs <= 0 ? m.phi - vbs : m.phi / (1 + vbs / (2 * m.phi))^2
    fs = 1.0
    if m.xj > 0 && m.alpha > 0
        wp = sqrt(m.alpha) * sqrt(vbulk)
        wc = 0.0631353 + 0.8013292 * wp / m.xj - 0.01110777 * (wp / m.xj)^2
        fs = 1 - m.xj / m.leff * ((wc + m.ld / m.xj) * sqrt(1 - (wp / (m.xj + wp))^2) - m.ld / m.xj)
    end
    vth = m.vbi - 8.15e-22 * m.eta / (m.cox * m.leff^3) * vds + m.gamma * fs * sqrt(vbulk) + m.fn * vbulk
    fb = m.gamma * fs / (4 * sqrt(vbulk)) + m.fn
    if m.nfs > 0
        xn = 1 + CHARGE_C * m.nfs / m.cox + (m.gamma * fs * sqrt(vbulk) + m.fn * vbulk) / (2 * vbulk)
        von = vth + xn * THERMAL_V
    else
        if vgs <= vth
            return 0.0
        end
        von = vth
    end
    vgsx = max(vgs, von)
    fgate = 1 / (1 + m.theta * (vgsx - vth))
    vdsat = (vgsx - vth) / (1 + fb)
    if m.vmax > 0
        vc = m.leff * m.vmax / (m.u0 * fgate)
        vdsat = vdsat + vc - sqrt(vdsat^2 + vc^2)
    end
    vdsx = min(vds, vdsat)
    ids0 = m.beta * fgate * (vgsx - vth - (1 + fb) / 2 * vdsx) * vdsx
    ids = ids0
    if m.vmax > 0
        ids = ids0 / (1 + m.u0 * fgate / (m.leff * m.vmax) * vdsx)
    end
    ka = m.kappa * m.alpha
    if vds > vdsat && (m.vmax <= 0 || m.alpha != 0)
        if m.vmax > 0
            sg = m.u0 * fgate / (m.leff * m.vmax)
            # 속도 포화를 반영한 뒤의 전류를 쓴다 (docs/problems/171 9번).
            gdsat = max(1e-12, ids * (1 - 1 / (1 + sg * vdsx)) * sg)
            dl = sqrt((ka * ids / (2 * m.leff * gdsat))^2 + ka * (vds - vdsat)) - ka * ids / (2 * m.leff * gdsat)
            if dl > m.leff / 2
                dl = (1 - m.leff / (4 * dl)) * m.leff
            end
        else
            dl = sqrt(ka * (vds - vdsat))
        end
        ids = ids / (1 - dl / m.leff)
    end
    if m.nfs > 0 && vgs < von
        ids = ids * exp((vgs - von) / (xn * THERMAL_V))
    end
    return ids
end

function channel(m, vgs, vds, vbs)
    model = m.level3 ? level3 : level1
    if vds >= 0
        return model(m, vgs, vds, vbs)
    end
    return -model(m, vgs - vds, -vds, vbs - vds)
end

function diode(m, v)
    if v > 80 * THERMAL_V
        return m.IS * ((v / THERMAL_V - 79) * exp(80.0) - 1) + 1e-12 * v
    end
    return m.IS * (exp(v / THERMAL_V) - 1) + 1e-12 * v
end

# 접합 용량: 바닥 (MJ 0.5) + 측벽 (MJSW 0.33), PB 0.8, FC 0.5.
function junction_capacitance(m, v)
    total = 0.0
    for (c, mj) in ((m.cj, 0.5), (m.cjsw, 0.33))
        if v < 0.5 * 0.8
            total += c * (1 - v / 0.8)^(-mj)
        else
            total += c / (1 - 0.5)^(1 + mj) * (1 - 0.5 * (1 + mj) + mj * v / 0.8)
        end
    end
    return total
end

source_voltage(name, t) = AMPLITUDE_V * sin(2pi * FREQUENCY_HZ * t) + bias_V(name)

function static_residual(m, z, vg)
    vd, vs = z
    ids = channel(m, vg - vs, vd - vs, BULK_V - vs)
    ibd = diode(m, BULK_V - vd)
    ibs = diode(m, BULK_V - vs)
    return [(SUPPLY_V - vd) / (LOAD_OHM + m.RD) - ids + ibd, ids + ibs - vs / m.RS]
end

function newton(residual, guess)
    z = copy(guess)
    for _ in 1:2000
        r = residual(z)
        J = zeros(length(r), length(z))
        for k in eachindex(z)
            step = 1e-7 * max(abs(z[k]), 1e-3)
            shifted = copy(z)
            shifted[k] += step
            J[:, k] = (residual(shifted) - r) / step
        end
        change = J \ r
        scale = min(1.0, 0.1 / max(maximum(abs, change), 1e-300))
        z .-= scale .* change
        if maximum(abs, change) < 1e-13 * max(1.0, maximum(abs, z))
            return z
        end
    end
    throw(ConvergenceError("reference Newton did not converge"))
end

# 전하 경우: 상태 u = (V_d − V_G, V_s − V_G, V_B − V_G). B는 V_bb에 고정이다.
function charge_rates(m, u, vin)
    vg = BULK_V - u[3]
    vd = vg + u[1]
    vs = vg + u[2]
    ids = channel(m, vg - vs, vd - vs, BULK_V - vs)
    ibd = diode(m, BULK_V - vd)
    ibs = diode(m, BULK_V - vs)
    cbd = junction_capacitance(m, BULK_V - vd)
    cbs = junction_capacitance(m, BULK_V - vs)
    # 가지 전류 (w = du/dt, w_G = 0): i_gs = C_gs (0 − w_s), i_gd = C_gd (0 − w_d), i_gb = C_gb (0 − w_B),
    # i_bd = C_bd (w_B − w_d), i_bs = C_bs (w_B − w_s).
    # 마디 식: G: (v_in − V_G)/R − i_gs − i_gd − i_gb = 0
    #          d: (V_dd − V_d)/(R_L + RD) − I_ds + I_bd + i_gd + i_bd = 0
    #          s: I_ds + I_bs + i_gs + i_bs − V_s/RS = 0
    matrix = [m.cgd m.cgs m.cgb;
        -m.cgd - cbd 0.0 cbd;
        0.0 -m.cgs - cbs cbs]
    rhs = [-(vin - vg) / SOURCE_OHM,
        -((SUPPLY_V - vd) / (LOAD_OHM + m.RD) - ids + ibd),
        -(ids + ibs - vs / m.RS)]
    rates = matrix \ rhs
    supply = ibd + ibs + cbd * (rates[3] - rates[1]) + cbs * (rates[3] - rates[2]) - m.cgb * (-rates[3])
    outputs = [(SUPPLY_V - vd) / (LOAD_OHM + m.RD), (vin - vg) / SOURCE_OHM, supply]
    return rates, outputs
end

function spice_mos_reference_outputs(name, times_s)
    m = model_parameters(name)
    p = polarity(name)
    values = zeros(3, length(times_s))
    if !m.charges
        guess = [SUPPLY_V, 0.0]
        for (k, t) in enumerate(times_s)
            vg = source_voltage(name, t)
            guess = newton(z -> static_residual(m, z, vg), guess)
            vd, vs = guess
            bulk = diode(m, BULK_V - vd) + diode(m, BULK_V - vs)
            values[:, k] = p .* [(SUPPLY_V - vd) / (LOAD_OHM + m.RD), 0.0, bulk]
        end
        return values
    end
    function rhs!(du, u, t)
        rates, _ = charge_rates(m, u, source_voltage(name, t))
        du .= rates
        return nothing
    end
    if m.initial === nothing
        state = zeros(3)
    else
        gs, ds, bs = m.initial
        # 소스 기준 (G = ICVGS, d = ICVDS, s = 0, B = ICVBS)을 G 기준으로 바꾼다.
        state = [ds - gs, -gs, bs - gs]
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values[:, 1] = p .* charge_rates(m, state, source_voltage(name, 0.0))[2]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[:, k] = p .* charge_rates(m, state, source_voltage(name, times_s[k]))[2]
    end
    return values
end

"""
    spice_mos_relative_error(result, reference; bulk_floor_A=1e-12)

행마다 최대 오차를 그 행의 최대 크기로 나눈 값의 최대다. 벌크 전류 (3행)의 분모는 `bulk_floor_A` 아래로 내려가지 않는다.
Simscape 비교는 `bulk_floor_A = 1e-10`을 쓴다: Simscape 기록의 벌크 전류 (pA)는 mA 전류의 합에서 나오므로
1e-16 A 정도의 기록 잡음이 있다 (docs/problems/171, M1·P1·M2). 한계 1e-5는 그대로 둔다.
"""
function spice_mos_relative_error(result, reference; bulk_floor_A=1e-12)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(row == 3 ? bulk_floor_A : 1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
