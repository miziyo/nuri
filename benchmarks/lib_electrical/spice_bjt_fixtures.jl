# 작업 310p: SPICE NPN, SPICE PNP의 시험 모델과 기준해를 만든다.
#
# 회로 (공통 이미터): 사인 원천 v_in = A sin(2π 1 kHz t)와 직류 바이어스 V_bias를 직렬로 이어 원천 저항 10 kΩ을 거쳐
# 베이스 B에 넣는다. 컬렉터 C는 부하 1 kΩ을 거쳐 V_cc에, 이미터 E와 기판 S는 접지에 잇는다. 출력은
# [컬렉터 전류 (V_cc에서 부하로), 베이스 전류 (원천에서 B로)]다. 2 ms, 기록 40 구간.
#
# 기준해는 블록 코드와 따로 쓴 Gummel-Poon 식과 회로 식이다. 미지수 (V_B, V_b, V_c, V_e, V_C, i_rb, [전하 전류 …])를
# 유한 차분 야코비안 Newton으로 푼다. 접합 전하가 있으면 상태 (u_be, u_bc, [u_bx], [u_cs])를 NuriODE DOPRI5
# (rtol 1e-12)로 풀고, 용량 행렬 ∂Q/∂u는 전하 함수의 Richardson 중심 차분 (h = 1e-4 V)으로 구한다.
# - N1: NPN 정적, IS 1e-14, BF 100, VAF 50, IKF 0.05, ISE 1e-13, BR 2, VAR 20, IKR 0.02, ISC 1e-13, RB 10, RBM 2,
#       IRB 1e-3, RE 1, RC 10. V_bias 0.7 V, A 1 V, V_cc 5 V.
# - N2: NPN 정적, AREA 2, 온도 350 K (TOFFSET 49.85), XTB 1.5, NF 1.1, VAF 80, IKF 0.1, RB 20, RE 0.5, RC 5.
# - N3: NPN 접합 전하, CJE 1 µF, CJC 0.5 µF, XCJC 0.7, TF 10 µs, XTF 1, ITF 0.01, VTF 5, TR 0.1 ms, CJS 2 µF,
#       VAF 50, RB 50, RE 1, RC 10. 용량을 일부러 키워 가장 빠른 시간 상수 (≈ 1/g_m × C)를 µs로 둔다 (기준해 DOPRI5가
#       풀 수 있게). pF 용량과 1e-4 Ω RE 기본값은 시간 상수가 1e-15 s 안팎이라 NuriODE BDF 최소 걸음보다 작다.
# - P1: PNP 정적 (N1 매개변수), V_bias −0.7 V, V_cc −5 V.
# - P2: PNP 접합 전하, CJE 1 µF, CJC 0.5 µF, TF 10 µs, TR 0.1 ms, RB 50, RE 1, RC 10, V_cc −5 V.
module ElectricalSpiceBJTFixtures

using LinearAlgebra
using NuriNetwork
using NuriCore: ConvergenceError
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SPICE_BJT_CASE_NAMES, SPICE_BJT_CASES, spice_bjt_case_system, spice_bjt_reference_outputs,
    spice_bjt_relative_error

const SPICE_BJT_CASE_NAMES = ("N1", "N2", "N3", "P1", "P2")
const SPICE_BJT_CASES = Dict(name => (stop_s=2e-3, steps=40) for name in SPICE_BJT_CASE_NAMES)

const SOURCE_OHM = 1e4
const LOAD_OHM = 1e3
const AMPLITUDE_V = 1.0
const FREQUENCY_HZ = 1e3

const N1 = (IS=1e-14, BF=100.0, VAF=50.0, IKF=0.05, ISE=1e-13, BR=2.0, VAR=20.0, IKR=0.02, ISC=1e-13, RB=10.0,
    RBM=2.0, IRB=1e-3, RE=1.0, RC=10.0)
const N2 = (AREA=2.0, TOFFSET=49.85, XTB=1.5, NF=1.1, VAF=80.0, IKF=0.1, RB=20.0, RE=0.5, RC=5.0)
const N3 = (CJE=1e-6, CJC=5e-7, XCJC=0.7, TF=1e-5, XTF=1.0, ITF=0.01, VTF=5.0, TR=1e-4, CJS=2e-6, VAF=50.0,
    RB=50.0, RE=1.0, RC=10.0)
const P2 = (CJE=1e-6, CJC=5e-7, TF=1e-5, TR=1e-4, RB=50.0, RE=1.0, RC=10.0)

function case_component(name)
    if name == "N1"
        return SpiceNPN(; N1...)
    elseif name == "N2"
        return SpiceNPN(; area=N2.AREA, TOFFSET=N2.TOFFSET, XTB=N2.XTB, NF=N2.NF, VAF=N2.VAF, IKF=N2.IKF, RB=N2.RB,
            RE=N2.RE, RC=N2.RC)
    elseif name == "N3"
        return SpiceNPN(; junction_capacitance=true, N3...)
    elseif name == "P1"
        return SpicePNP(; N1...)
    end
    return SpicePNP(; junction_capacitance=true, P2...)
end

polarity(name) = startswith(name, "P") ? -1.0 : 1.0

function spice_bjt_case_system(name)
    p = polarity(name)
    network = PhysicalNetwork()
    add_component!(network, "input", ACVoltageSource(; amplitude_V=AMPLITUDE_V, frequency_Hz=FREQUENCY_HZ), "in",
        "ground")
    add_component!(network, "bias", DCVoltageSource(; voltage_V=0.7p), "biased", "in")
    add_component!(network, "supply", DCVoltageSource(; voltage_V=5p), "vcc", "ground")
    add_component!(network, "collector_current", CurrentSensor(), "vcc", "x")
    add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "x", "c")
    add_component!(network, "base_current", CurrentSensor(), "biased", "y")
    add_component!(network, "source", Resistor(; resistance_Ohm=SOURCE_OHM), "y", "b")
    add_component!(network, "transistor", case_component(name), "b", "c", "ground", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 매개변수 묶음 (면적·온도 반영 뒤)과 Gummel-Poon 식. 상수 k, q는 Nuri 전기 상수와 같은 값이다.

const BOLTZMANN = 1.3806226e-23  # 옛 SPICE 상수 (docs/problems/171 10번)
const CHARGE = 1.6021918e-19

function model_parameters(name)
    T = 300.15
    area = 1.0
    values = Dict{Symbol, Float64}(:IS => 1e-16, :BF => 100, :NF => 1, :VAF => Inf, :IKF => Inf, :ISE => 0,
        :NE => 1.5, :BR => 1, :NR => 1, :VAR => Inf, :IKR => Inf, :ISC => 0, :NC => 2, :RB => 1, :IRB => Inf,
        :RBM => 0, :RE => 1e-4, :RC => 0.01, :CJE => 0, :VJE => 0.75, :MJE => 0.33, :TF => 0, :XTF => 0,
        :VTF => Inf, :ITF => 0, :CJC => 0, :VJC => 0.75, :MJC => 0.33, :XCJC => 1, :TR => 0, :CJS => 0,
        :VJS => 0.75, :MJS => 0, :XTB => 0, :XTI => 3, :EG => 1.11, :FC => 0.5, :GMIN => 1e-12)
    if name == "N1" || name == "P1"
        merge!(values, Dict(pairs(N1)))
    elseif name == "N2"
        for key in (:XTB, :NF, :VAF, :IKF, :RB, :RE, :RC)
            values[key] = N2[key]
        end
        area = N2.AREA
        T += N2.TOFFSET
    elseif name == "N3"
        merge!(values, Dict(pairs(N3)))
    else
        merge!(values, Dict(pairs(P2)))
    end
    Tm = 300.15
    r = T / Tm
    Vt = BOLTZMANN * T / CHARGE
    # 온도 보정 (문서 식).
    is_scale = r^values[:XTI] * exp((r - 1) * values[:EG] / Vt)
    beta_scale = r^values[:XTB]
    gap(temperature) = 1.16 - 7.02e-4 * temperature^2 / (temperature + 1108)
    potential(vj) = vj * r - 3 * Vt * log(r) - r * gap(Tm) + gap(T)
    vje = potential(values[:VJE])
    vjc = potential(values[:VJC])
    cje = values[:CJE] * area * (1 + values[:MJE] * (400e-6 * (T - Tm) - (vje - values[:VJE]) / values[:VJE]))
    cjc = values[:CJC] * area * (1 + values[:MJC] * (400e-6 * (T - Tm) - (vjc - values[:VJC]) / values[:VJC]))
    return (p=polarity(name), IS=values[:IS] * area * is_scale, BF=values[:BF] * beta_scale,
        BR=values[:BR] * beta_scale, VF=values[:NF] * Vt, VR=values[:NR] * Vt, VE=values[:NE] * Vt,
        VC=values[:NC] * Vt, ISE=values[:ISE] * area / beta_scale * is_scale^(1 / values[:NE]),
        ISC=values[:ISC] * area / beta_scale * is_scale^(1 / values[:NC]), VAF=values[:VAF], VAR=values[:VAR],
        IKF=values[:IKF] * area, IKR=values[:IKR] * area, RB=values[:RB] / area, RBM=values[:RBM] / area,
        IRB=values[:IRB] * area, RE=values[:RE] / area, RC=values[:RC] / area, GMIN=values[:GMIN],
        CJE=cje, VJE=vje, MJE=values[:MJE], CJC=cjc, VJC=vjc, MJC=values[:MJC], XCJC=values[:XCJC],
        CJS=values[:CJS] * area, VJS=values[:VJS], MJS=values[:MJS], FC=values[:FC], TF=values[:TF],
        XTF=values[:XTF], VTF=values[:VTF], ITF=values[:ITF] * area, TR=values[:TR],
        capacitance=values[:CJE] > 0)
end

# 접선 연장 지수 (문서: 80 U 위에서 직선).
function limited_exp(voltage, emission)
    if voltage > 80 * emission
        return (voltage / emission - 79) * exp(80.0)
    end
    return exp(voltage / emission)
end

function leakage(saturation, voltage, emission, main_emission)
    if voltage > 80 * main_emission
        return saturation * ((voltage - 80 * main_emission + emission) * exp(80 * main_emission / emission) /
            emission - 1)
    end
    return saturation * (exp(voltage / emission) - 1)
end

# (I_C, I_B, I_bef, I_bcr, q_b).
function gummel_poon(m, vbe, vbc)
    ibef = m.IS * (limited_exp(vbe, m.VF) - 1) + m.GMIN * vbe
    ibcr = m.IS * (limited_exp(vbc, m.VR) - 1) + m.GMIN * vbc
    ibee = m.ISE == 0 ? 0.0 : leakage(m.ISE, vbe, m.VE, m.VF)
    ibcc = m.ISC == 0 ? 0.0 : leakage(m.ISC, vbc, m.VC, m.VR)
    q1 = 1 / (1 - vbc / m.VAF - vbe / m.VAR)
    q2 = ibef / m.IKF + ibcr / m.IKR
    eps = 1e-4
    shifted = 1 + 4q2 - eps
    qb = q1 / 2 * (1 + sqrt(0.5 * (sqrt(shifted^2 + eps^2) + shifted) + eps))
    ic = (ibef - ibcr) / qb - ibcr / m.BR - ibcc
    ib = ibef / m.BF + ibee + ibcr / m.BR + ibcc
    return ic, ib, ibef, ibcr, qb
end

function base_resistance(m, ib, qb)
    if isinf(m.IRB)
        return m.RBM + (m.RB - m.RBM) / qb
    end
    x = max(ib, 0.0) / m.IRB
    if x < 1e-20
        return m.RB
    end
    angle = (sqrt(1 + 144x / pi^2) - 1) / (24 / pi^2 * sqrt(x))
    return m.RBM + 3 * (m.RB - m.RBM) * (tan(angle) - angle) / (angle * tan(angle)^2)
end

function depletion(c, vj, mj, fc, v)
    if v < fc * vj
        return c * vj * (1 - (1 - v / vj)^(1 - mj)) / (1 - mj)
    end
    f1 = vj * (1 - (1 - fc)^(1 - mj)) / (1 - mj)
    f2 = (1 - fc)^(1 + mj)
    f3 = 1 - fc * (1 + mj)
    return c * (f1 + (f3 * (v - fc * vj) + mj * (v^2 - (fc * vj)^2) / (2vj)) / f2)
end

function charge_be(m, vbe, vbc)
    _, _, ibef, _, qb = gummel_poon(m, vbe, vbc)
    ratio = m.ITF > 0 ? ibef / (ibef + m.ITF) : 1.0
    tf = m.TF * (1 + m.XTF * exp(vbc / (1.44 * m.VTF)) * ratio^2) / qb
    return tf * ibef + depletion(m.CJE, m.VJE, m.MJE, m.FC, vbe)
end

function charge_bc(m, vbe, vbc)
    _, _, _, ibcr, _ = gummel_poon(m, vbe, vbc)
    return m.TR * ibcr + m.XCJC * depletion(m.CJC, m.VJC, m.MJC, m.FC, vbc)
end

charge_bx(m, v) = (1 - m.XCJC) * depletion(m.CJC, m.VJC, m.MJC, m.FC, v)

function charge_cs(m, v)
    if v < 0
        return m.CJS * m.VJS * (1 - (1 - v / m.VJS)^(1 - m.MJS)) / (1 - m.MJS)
    end
    return m.CJS * (1 + m.MJS * v / (2 * m.VJS)) * v
end

# Richardson 중심 차분 미분.
function derivative(f, x)
    h = 1e-4
    coarse = (f(x + h) - f(x - h)) / (2h)
    fine = (f(x + h / 2) - f(x - h / 2)) / h
    return (4fine - coarse) / 3
end

# 유한 차분 야코비안 Newton. 수렴하지 않으면 ConvergenceError를 던진다 (DOPRI5가 그 시험 걸음을 거부한다).
function newton(residual, guess)
    z = copy(guess)
    for _ in 1:100
        r = residual(z)
        if any(!isfinite, r)
            throw(ConvergenceError("reference Newton: non-finite residual"))
        end
        J = zeros(length(r), length(z))
        for k in eachindex(z)
            step = 1e-7 * max(abs(z[k]), 1e-3)
            shifted = copy(z)
            shifted[k] += step
            J[:, k] = (residual(shifted) - r) / step
        end
        if any(!isfinite, J) || rank(J) < length(z)
            throw(ConvergenceError("reference Newton: singular Jacobian"))
        end
        change = J \ r
        # 접합 전압이 한 번에 너무 크게 바뀌지 않게 줄인다.
        scale = min(1.0, 0.1 / max(maximum(abs, change[1:5]), 1e-300))
        z .-= scale .* change
        if maximum(abs, change) < 1e-13 * max(1.0, maximum(abs, z))
            return z
        end
    end
    throw(ConvergenceError("reference Newton did not converge"))
end

source_voltage(p, t) = AMPLITUDE_V * sin(2pi * FREQUENCY_HZ * t) + 0.7p

has_bx(m) = m.capacitance && m.XCJC < 1 && m.RB > 0
has_cs(m) = m.capacitance && m.CJS > 0

# 회로 잔차. z = (V_B, V_b, V_c, V_e, V_C, i_rb, 전하 전류 …), u = 상태 (접합 전압 …).
function circuit_residual(m, z, u, t)
    p = m.p
    VB, Vb, Vc, Ve, VC, irb = z[1:6]
    ic, ib, _, _, qb = gummel_poon(m, p * (Vb - Ve), p * (Vb - Vc))
    rbb = base_resistance(m, ib, qb)
    charges = zeros(4)
    constraints = Float64[]
    if m.capacitance
        count = 2 + Int(has_bx(m)) + Int(has_cs(m))
        currents = z[7:(6 + count)]
        charges[1] = currents[1]
        charges[2] = currents[2]
        push!(constraints, p * (Vb - Ve) - u[1])
        push!(constraints, p * (Vb - Vc) - u[2])
        k = 3
        if has_bx(m)
            charges[3] = currents[k]
            push!(constraints, p * (VB - Vc) - u[k])
            k += 1
        end
        if has_cs(m)
            charges[4] = currents[k]
            push!(constraints, p * (0 - Vc) - u[k])
        end
    end
    source_current = (source_voltage(p, t) - VB) / SOURCE_OHM
    load_current = (5p - VC) / LOAD_OHM
    collector_resistor = (VC - Vc) / m.RC
    emitter_resistor = Ve / m.RE
    return [source_current - irb - p * charges[3],
        VB - Vb - rbb * irb,
        irb - p * ib - p * (charges[1] + charges[2]),
        collector_resistor - p * ic + p * (charges[2] + charges[3] + charges[4]),
        load_current - collector_resistor,
        p * (ic + ib) + p * charges[1] - emitter_resistor,
        constraints...]
end

function outputs_from(m, z, t)
    load_current = (5m.p - z[5]) / LOAD_OHM
    source_current = (source_voltage(m.p, t) - z[1]) / SOURCE_OHM
    return [load_current, source_current]
end

function spice_bjt_reference_outputs(name, times_s)
    m = model_parameters(name)
    p = m.p
    if !m.capacitance
        guess = [0.7p, 0.7p, 4p, 0.0, 4p, 1e-5p]
        values = zeros(2, length(times_s))
        for (k, t) in enumerate(times_s)
            guess = newton(z -> circuit_residual(m, z, Float64[], t), guess)
            values[:, k] = outputs_from(m, guess, t)
        end
        return values
    end
    count = 2 + Int(has_bx(m)) + Int(has_cs(m))
    unknowns = zeros(6 + count)
    # 받아들인 풀이만 다음 추정값으로 쓴다 (거부된 시험 걸음의 값으로 추정값이 망가지지 않게).
    solve_unknowns(u, t) = (unknowns .= newton(z -> circuit_residual(m, z, u, t), unknowns))
    function rhs!(du, u, t)
        z = solve_unknowns(u, t)
        currents = z[7:end]
        # Q_bc (안쪽)은 u_bc만, Q_be는 u_be, u_bc 둘의 함수다.
        c22 = derivative(v -> charge_bc(m, u[1], v), u[2])
        c11 = derivative(v -> charge_be(m, v, u[2]), u[1])
        c12 = derivative(v -> charge_be(m, u[1], v), u[2])
        du[2] = currents[2] / c22
        du[1] = (currents[1] - c12 * du[2]) / c11
        k = 3
        if has_bx(m)
            du[k] = currents[k] / derivative(v -> charge_bx(m, v), u[k])
            k += 1
        end
        if has_cs(m)
            du[k] = currents[k] / derivative(v -> charge_cs(m, v), u[k])
        end
        return nothing
    end
    state = zeros(count)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values = zeros(2, length(times_s))
    values[:, 1] = outputs_from(m, solve_unknowns(state, 0.0), 0.0)
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[:, k] = outputs_from(m, solve_unknowns(state, times_s[k]), times_s[k])
    end
    return values
end

function spice_bjt_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
