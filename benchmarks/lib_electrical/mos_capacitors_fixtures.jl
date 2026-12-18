# 작업 304e: NMOS·PMOS Capacitor 시험 모델 M1, M2와 기준해를 만든다.
#
# 모델: 3 sin(2π 1 kHz t) V → 100 Ω → MOS 용량 (G) → 접지 (B). 출력 게이트-기판 전압. 2 ms, 기록 400 구간.
# 기준해: 문서 전하식의 용량 C(V) = dQ_G/dV를 따로 다시 써서 C(V) dV/dt = p (v_s − p V)/R을 DOPRI5 (rtol 1e-12)로 푼다.
# - M1: NMOS 기본값 (저주파, 측정 온도).
# - M2: PMOS (V_th −1.1471 V), 고주파 C-V, 모의 온도 320 K.
module ElectricalMOSCapacitorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export MOS_CASE_NAMES, MOS_CASES, mos_case_system, mos_reference_outputs, mos_relative_error

const MOS_CASE_NAMES = ("M1", "M2")
const MOS_CASES = Dict("M1" => (stop_s=2e-3, steps=400), "M2" => (stop_s=2e-3, steps=400))
const AMPLITUDE_V = 3.0
const FREQUENCY_HZ = 1000.0
const SERIES_OHM = 100.0

const CHARGE_C = 1.602176e-19
const BOLTZMANN_J_K = 1.3806503e-23

function mos_component(name)
    if name == "M1"
        return NMOSCapacitor()
    end
    return PMOSCapacitor(; high_frequency=true, simulation_temperature_K=320)
end

function mos_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "source", ACVoltageSource(; amplitude_V=AMPLITUDE_V, frequency_Hz=FREQUENCY_HZ), "s",
        "ground")
    add_component!(network, "series", Resistor(; resistance_Ohm=SERIES_OHM), "s", "g")
    add_component!(network, "capacitor", mos_component(name), "g", "ground")
    add_component!(network, "voltage", VoltageSensor(), "g", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 극성 전압 V에서 용량 dQ_G/dV (문서 식).
function capacitance_function(name)
    Cox = 345.31e-9
    gamma = 1.1798
    phi = 0.9338
    p = name == "M1" ? 1.0 : -1.0
    Vth = 1.1471
    Vfb = Vth - phi - gamma * sqrt(phi)
    high_frequency = name == "M2"
    if name == "M2"
        T = 320.0
        Tm = 298.15
        phi = BOLTZMANN_J_K * T / CHARGE_C * log((Tm / T)^3) + T / Tm * phi + 1.12 * (1 - T / Tm)
        Vth = Vfb + phi + gamma * sqrt(phi)
    end
    depletion_th = Cox / sqrt(1 + 4 * (Vth - Vfb) / gamma^2)
    series_th = Cox * depletion_th / (Cox + depletion_th)
    function capacitance(V)
        if V < Vfb
            return Cox
        elseif V < Vth
            return Cox / sqrt(1 + 4 * (V - Vfb) / gamma^2)
        end
        return high_frequency ? series_th : Cox
    end
    return capacitance, p
end

function mos_reference_outputs(name, times_s)
    capacitance, p = capacitance_function(name)
    # 극성 전압 V = p v. 전류 i = (v_s − v)/R, C(V) dV/dt = p i.
    function rhs!(dx, x, t)
        source_V = AMPLITUDE_V * sin(2pi * FREQUENCY_HZ * t)
        current_A = (source_V - p * x[1]) / SERIES_OHM
        dx[1] = p * current_A / capacitance(x[1])
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values = zeros(1, length(times_s))
    state = [0.0]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[1, k] = p * state[1]
    end
    return values
end

function mos_relative_error(result, reference)
    scale = max(1e-12, maximum(abs, reference))
    return maximum(abs, result .- reference) / scale
end

end
