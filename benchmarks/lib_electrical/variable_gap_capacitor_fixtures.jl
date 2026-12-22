# 작업 310t: Variable Gap Capacitor의 시험 모델과 기준해를 만든다.
#
# 회로: 전압 원천 v_s = V_0 + 10 V sin(2π 100 Hz t)가 전류 센서와 저항 R_s를 거쳐 축전기 +에, −는 접지에 잇는다.
# 기계: 축전기 R은 마디 m (질량 m, 스프링 k, 감쇠기 b를 접지에)에, C는 기계 접지에 잇는다. 병진 운동 센서가 m의 속도와
# 위치를 잰다. 출력은 [전류, 속도, 위치]다. 50 ms, 기록 50 구간.
# A 1e-3 m², d 1e-4 m, m 1e-4 kg, k 100 N/m, b 0.02 N s/m (고유 진동수 159 Hz, 감쇠비 0.1). 정전 인력 때문에 판이
# 다가가 (위치가 음수) 간격의 약 15%까지 움직인다 (당김 불안정 1/3보다 작다).
#
# 기준해는 블록 코드와 따로 쓴 식이다. 상태 (Q, x, v):
#   C = ε₀ ε A/(d + x),  i = (v_s − Q/C)/R_s,  dQ/dt = i,  dx/dt = v,  m dv/dt = −k x − b v − Q²/(2 A ε₀ ε) − E A x/d
# NuriODE DOPRI5 (rtol 1e-12)로 푼다.
# - V1: 진공, V_0 30 V, R_s 1 MΩ (τ ≈ 89 µs), 처음 전압 0.
# - D1: 유전체 ε 3, E 1e3 Pa (E A/d = 1e4 N/m), V_0 80 V, R_s 300 kΩ, 처음 전압 0.
# - I1: 진공, 처음 전압 30 V, V_0 30 V, R_s 1 MΩ.
module ElectricalVariableGapCapacitorFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export GAP_CAPACITOR_CASE_NAMES, GAP_CAPACITOR_CASES, gap_capacitor_case_system, gap_capacitor_reference_outputs,
    gap_capacitor_relative_error

const GAP_CAPACITOR_CASE_NAMES = ("V1", "D1", "I1")
const GAP_CAPACITOR_CASES = Dict(name => (stop_s=0.05, steps=50) for name in GAP_CAPACITOR_CASE_NAMES)

const AREA_M2 = 1e-3
const THICKNESS_M = 1e-4
const MASS_KG = 1e-4
const STIFFNESS_N_M = 100.0
const DAMPING_N_S_M = 0.02
const AMPLITUDE_V = 10.0
const FREQUENCY_HZ = 100.0
const VACUUM = 8.854187817e-12

const PARAMETERS = Dict(
    "V1" => (keywords=(;), bias=30.0, resistance=1e6, permittivity=1.0, modulus=0.0, initial=0.0),
    "D1" => (keywords=(; dielectric=true, relative_permittivity=3.0, youngs_modulus_Pa=1e3), bias=80.0,
        resistance=3e5, permittivity=3.0, modulus=1e3, initial=0.0),
    "I1" => (keywords=(; initial_voltage_V=30.0), bias=30.0, resistance=1e6, permittivity=1.0, modulus=0.0,
        initial=30.0))

function gap_capacitor_case_system(name)
    parameters = PARAMETERS[name]
    network = PhysicalNetwork()
    add_component!(network, "ac", ACVoltageSource(; amplitude_V=AMPLITUDE_V, frequency_Hz=FREQUENCY_HZ), "a",
        "ground")
    add_component!(network, "dc", DCVoltageSource(; voltage_V=parameters.bias), "s", "a")
    add_component!(network, "current", CurrentSensor(), "s", "x")
    add_component!(network, "resistor", Resistor(; resistance_Ohm=parameters.resistance), "x", "p")
    capacitor = VariableGapCapacitor(; plate_area_m2=AREA_M2, thickness_m=THICKNESS_M, parameters.keywords...)
    add_component!(network, "capacitor", capacitor, "p", "ground", "m", "ground")
    add_component!(network, "mass", Mass(; mass_kg=MASS_KG), "m")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=STIFFNESS_N_M), "m", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=DAMPING_N_S_M), "m", "ground")
    add_component!(network, "motion", TranslationalMotionSensor(), "m", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function gap_capacitor_reference_outputs(name, times_s)
    parameters = PARAMETERS[name]
    permittivity = VACUUM * parameters.permittivity
    capacitance(x) = permittivity * AREA_M2 / (THICKNESS_M + x)
    source(t) = parameters.bias + AMPLITUDE_V * sin(2pi * FREQUENCY_HZ * t)
    current(u, t) = (source(t) - u[1] / capacitance(u[2])) / parameters.resistance
    function rhs!(du, u, t)
        force = u[1]^2 / (2 * AREA_M2 * permittivity) + parameters.modulus * AREA_M2 * u[2] / THICKNESS_M
        du[1] = current(u, t)
        du[2] = u[3]
        du[3] = (-STIFFNESS_N_M * u[2] - DAMPING_N_S_M * u[3] - force) / MASS_KG
        return nothing
    end
    state = [capacitance(0.0) * parameters.initial, 0.0, 0.0]
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-20)
    values = zeros(3, length(times_s))
    values[:, 1] = [current(state, 0.0), state[3], state[2]]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[:, k] = [current(state, times_s[k]), state[3], state[2]]
    end
    return values
end

function gap_capacitor_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-30, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
