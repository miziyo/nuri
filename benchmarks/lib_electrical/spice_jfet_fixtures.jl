# 작업 310q: SPICE NJFET, SPICE PJFET의 시험 모델과 기준해를 만든다.
#
# 회로 (공통 소스): 사인 원천 v_in = 1 V sin(2π 1 kHz t)와 직류 바이어스 V_bias를 직렬로 이어 원천 저항 10 kΩ을
# 거쳐 게이트 G에 넣는다. 드레인 D는 부하 3 kΩ을 거쳐 V_dd = 10 V에, 소스 S는 접지에 잇는다. 출력은
# [드레인 전류 (V_dd에서 부하로), 게이트 전류 (원천에서 G로)]다. 2 ms, 기록 40 구간. 부하 3 kΩ은 v_gs가 0 근처일 때
# 채널을 선형 영역으로 보낸다 (포화·선형·차단 세 영역을 모두 지난다).
#
# 기준해는 블록 코드와 따로 쓴 문서 식과 회로 식이다. 극성 p를 곱한 극성 좌표에서 PJFET 회로는 NJFET 회로와 같고,
# 출력만 p배다. 정적 경우는 미지수 (V_g, V_d, V_s) (안쪽 마디)를 유한 차분 야코비안 Newton으로 푼다. 접합 전하가
# 있으면 상태 (u_gs, u_gd)에서 V_g가 선형식 하나로 정해지고 (v_ds = u_gs − u_gd가 상태로 정해지므로 채널·게이트
# 전류가 고정), du/dt = i/C(u)를 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
# - J1: NJFET 정적, BETA 1e-3, VTO −2, LAMBDA 0.02, IS 1e-14, RD 10, RS 1. V_bias −1 V.
# - J2: NJFET 정적, AREA 2, 온도 350 K (TOFFSET 49.85), XTI 3, N 1.2, BETA 5e-4, LAMBDA 0.01, RD 5, RS 2.
#       V_bias 0 V (게이트 접합이 순방향으로 켜진다).
# - J3: NJFET 접합 전하, CGS 1 µF, CGD 0.5 µF, VJ 0.8, M 0.4, FC 0.5, J1 매개변수, V_bias 0 V
#       (v_gs > FC·VJ 구간을 지난다). 용량을 일부러 키워 시간 상수를 ms 안팎으로 둔다.
# - P1: PJFET 정적, J1 매개변수 (VTO −2 V, 문서 식은 v_sg로 쓴다), V_bias +1 V, V_dd −10 V.
# - P2: PJFET 접합 전하, J3 매개변수, V_bias 0 V, V_dd −10 V.
module ElectricalSpiceJFETFixtures

using NuriNetwork
using NuriCore: ConvergenceError
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SPICE_JFET_CASE_NAMES, SPICE_JFET_CASES, spice_jfet_case_system, spice_jfet_reference_outputs,
    spice_jfet_relative_error

const SPICE_JFET_CASE_NAMES = ("J1", "J2", "J3", "P1", "P2")
const SPICE_JFET_CASES = Dict(name => (stop_s=2e-3, steps=40) for name in SPICE_JFET_CASE_NAMES)

const SOURCE_OHM = 1e4
const LOAD_OHM = 3e3
const SUPPLY_V = 10.0
const AMPLITUDE_V = 1.0
const FREQUENCY_HZ = 1e3

const J1 = (BETA=1e-3, VTO=-2.0, LAMBDA=0.02, IS=1e-14, RD=10.0, RS=1.0)
const J2 = (area=2.0, TOFFSET=49.85, XTI=3.0, N=1.2, BETA=5e-4, VTO=-2.0, LAMBDA=0.01, IS=1e-14, RD=5.0, RS=2.0)
const CHARGE = (junction_capacitance=true, CGS=1e-6, CGD=5e-7, VJ=0.8, M=0.4, FC=0.5)

function case_component(name)
    if name == "J1"
        return SpiceNJFET(; J1...)
    elseif name == "J2"
        return SpiceNJFET(; J2...)
    elseif name == "J3"
        return SpiceNJFET(; J1..., CHARGE...)
    elseif name == "P1"
        return SpicePJFET(; J1...)
    end
    return SpicePJFET(; J1..., CHARGE...)
end

polarity(name) = startswith(name, "P") ? -1.0 : 1.0
bias_V(name) = name == "J1" ? -1.0 : (name == "P1" ? 1.0 : 0.0)

function spice_jfet_case_system(name)
    p = polarity(name)
    network = PhysicalNetwork()
    add_component!(network, "input", ACVoltageSource(; amplitude_V=AMPLITUDE_V, frequency_Hz=FREQUENCY_HZ), "in",
        "ground")
    add_component!(network, "bias", DCVoltageSource(; voltage_V=bias_V(name)), "biased", "in")
    add_component!(network, "supply", DCVoltageSource(; voltage_V=SUPPLY_V * p), "vdd", "ground")
    add_component!(network, "drain_current", CurrentSensor(), "vdd", "x")
    add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "x", "d")
    add_component!(network, "gate_current", CurrentSensor(), "biased", "y")
    add_component!(network, "source", Resistor(; resistance_Ohm=SOURCE_OHM), "y", "g")
    add_component!(network, "transistor", case_component(name), "g", "d", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 극성 좌표의 매개변수 (면적·온도 반영 뒤)와 문서 식. 상수 k, q는 Nuri 전기 상수와 같은 값이다.

const BOLTZMANN = 1.3806226e-23  # 옛 SPICE 상수 (docs/problems/171 10번)
const CHARGE_C = 1.6021918e-19

function model_parameters(name)
    p = polarity(name)
    if name == "J2"
        T = 300.15 + J2.TOFFSET
        ratio = T / 300.15
        Vt = J2.N * BOLTZMANN * T / CHARGE_C
        IS = J2.IS * J2.area * ratio^(J2.XTI / J2.N) * exp((ratio - 1) * 1.11 / Vt)
        # BETA에는 온도 보정이 없다 (docs/problems/171 8번).
        return (p=p, beta=J2.BETA * J2.area, VTO=J2.VTO, LAMBDA=J2.LAMBDA, IS=IS, Vt=Vt, RD=J2.RD / J2.area,
            RS=J2.RS / J2.area, capacitance=false, CGS=0.0, CGD=0.0, VJ=1.0, M=0.5, FC=0.5)
    end
    Vt = BOLTZMANN * 300.15 / CHARGE_C
    charge = name == "J3" || name == "P2"
    return (p=p, beta=J1.BETA, VTO=J1.VTO, LAMBDA=J1.LAMBDA, IS=J1.IS, Vt=Vt, RD=J1.RD, RS=J1.RS,
        capacitance=charge, CGS=CHARGE.CGS, CGD=CHARGE.CGD, VJ=CHARGE.VJ, M=CHARGE.M, FC=CHARGE.FC)
end

# 문서 채널 전류 (극성 좌표).
function channel(m, vgs, vds)
    if vds >= 0
        x = vgs - m.VTO
        if x <= 0
            return 0.0
        elseif x <= vds
            return m.beta * x^2 * (1 + m.LAMBDA * vds)
        end
        return m.beta * vds * (2x - vds) * (1 + m.LAMBDA * vds)
    end
    x = vgs - vds - m.VTO
    if x <= 0
        return 0.0
    elseif x <= -vds
        return -m.beta * x^2 * (1 - m.LAMBDA * vds)
    end
    return m.beta * vds * (2x + vds) * (1 - m.LAMBDA * vds)
end

function gate(m, v)
    if v > 80 * m.Vt
        return m.IS * ((v / m.Vt - 79) * exp(80.0) - 1) + 1e-12 * v
    end
    return m.IS * (exp(v / m.Vt) - 1) + 1e-12 * v
end

# 문서 공핍 전하의 미분 C(v) = dQ/dv.
function capacitance(m, c, v)
    if v < m.FC * m.VJ
        return c * (1 - v / m.VJ)^(-m.M)
    end
    return c / (1 - m.FC)^(1 + m.M) * (1 - m.FC * (1 + m.M) + m.M * v / m.VJ)
end

source_voltage(name, t) = AMPLITUDE_V * sin(2pi * FREQUENCY_HZ * t) + bias_V(name)

# 정적 회로 잔차 (극성 좌표). 부하와 RD는 직렬이다.
function static_residual(m, z, vin)
    Vg, Vd, Vs = z
    ids = channel(m, Vg - Vs, Vd - Vs)
    igs = gate(m, Vg - Vs)
    igd = gate(m, Vg - Vd)
    return [(vin - Vg) / SOURCE_OHM - igs - igd,
        (SUPPLY_V - Vd) / (LOAD_OHM + m.RD) - ids + igd,
        ids + igs - Vs / m.RS]
end

function newton(residual, guess)
    z = copy(guess)
    for _ in 1:2000
        r = residual(z)
        J = zeros(3, 3)
        for k in 1:3
            step = 1e-7 * max(abs(z[k]), 1e-3)
            shifted = copy(z)
            shifted[k] += step
            J[:, k] = (residual(shifted) - r) / step
        end
        change = J \ r
        # 전압이 한 번에 0.1 V보다 크게 바뀌지 않게 줄인다 (접합 지수의 넘침을 막는다).
        scale = min(1.0, 0.1 / max(maximum(abs, change), 1e-300))
        z .-= scale .* change
        if maximum(abs, change) < 1e-13 * max(1.0, maximum(abs, z))
            return z
        end
    end
    throw(ConvergenceError("reference Newton did not converge"))
end

# 전하 경우: 상태 u = (u_gs, u_gd)에서 V_g와 전하 전류 (i_cgs, i_cgd).
function charge_solution(m, u, vin)
    conductance = 1 / SOURCE_OHM + 1 / m.RS + 1 / (LOAD_OHM + m.RD)
    Vg = (vin / SOURCE_OHM + u[1] / m.RS + (SUPPLY_V + u[2]) / (LOAD_OHM + m.RD)) / conductance
    Vs = Vg - u[1]
    Vd = Vg - u[2]
    ids = channel(m, u[1], u[1] - u[2])
    icgs = Vs / m.RS - ids - gate(m, u[1])
    icgd = ids - gate(m, u[2]) - (SUPPLY_V - Vd) / (LOAD_OHM + m.RD)
    return Vg, Vd, icgs, icgd
end

outputs_from(m, Vg, Vd, vin) = m.p .* [(SUPPLY_V - Vd) / (LOAD_OHM + m.RD), (vin - Vg) / SOURCE_OHM]

function spice_jfet_reference_outputs(name, times_s)
    m = model_parameters(name)
    p = m.p
    values = zeros(2, length(times_s))
    if !m.capacitance
        guess = [p * source_voltage(name, 0.0), 5.0, 0.0]
        for (k, t) in enumerate(times_s)
            vin = p * source_voltage(name, t)
            guess = newton(z -> static_residual(m, z, vin), guess)
            values[:, k] = outputs_from(m, guess[1], guess[2], vin)
        end
        return values
    end
    function rhs!(du, u, t)
        _, _, icgs, icgd = charge_solution(m, u, p * source_voltage(name, t))
        du[1] = icgs / capacitance(m, m.CGS, u[1])
        du[2] = icgd / capacitance(m, m.CGD, u[2])
        return nothing
    end
    record(u, t) = begin
        vin = p * source_voltage(name, t)
        Vg, Vd, _, _ = charge_solution(m, u, vin)
        outputs_from(m, Vg, Vd, vin)
    end
    state = zeros(2)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values[:, 1] = record(state, 0.0)
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[:, k] = record(state, times_s[k])
    end
    return values
end

function spice_jfet_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
