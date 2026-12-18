# 작업 310h: Winding의 시험 모델 W1~W2와 기준해를 만든다.
#
# 회로: 사인 전압 원천 v_s = sin(2π 50 t) V → 직렬 저항 1 Ω → 권선 (+, −) → 접지. 권선의 자기 포트는 자속 센서와
# 핵 릴럭턴스 ℛ_c 1e6 1/H로 닫힌다. 출력은 [단자 전류 i_t, 핵 자속 φ].
# 기준해: 직렬 사슬 전류 i (누설·핵 공통)에 대해 L_t = N²/ℛ_l + N²/ℛ_c,
#     v_w = (v_s − R i)/(1 + R G_p),   L_t di/dt = v_w − R_w i,   i_t = i + G_p v_w,   φ = N i/ℛ_c
# 를 NuriODE DOPRI5 (rtol 1e-12)로 푼다. 0.06 s, 기록 600점.
# - W1: 기본값 (N 10, R_w 1e-3 Ω, ℛ_l 1e5 1/H, G_p 0).
# - W2: N 20, R_w 0.5 Ω, 누설 없음 (ℛ_l ∞), G_p 0.01 S, 처음 자속 1e-5 Wb.
#       φ₀는 변환기 자속 (권선 안에서 N → S, v = −N dφ/dt)이라서 바깥 핵 자속은 −φ₀이고 i(0) = −ℛ_c φ₀/N이다.
module ElectricalWindingFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export WINDING_CASE_NAMES, WINDING_CASES, winding_case_system, winding_reference_outputs, winding_relative_error

const WINDING_CASE_NAMES = ("W1", "W2")
# 자속이 1e-5 Wb 크기라서 절대 허용 오차를 1e-17로 둔다.
const WINDING_CASES = Dict(name => (stop_s=0.06, steps=600, absolute_tolerance=1e-17) for name in WINDING_CASE_NAMES)

const SERIES_OHM = 1.0
const CORE_RELUCTANCE = 1e6

function case_parameters(name)
    if name == "W1"
        return (N=10.0, Rw=1e-3, leakage=1e5, G=0.0, flux0=0.0)
    end
    return (N=20.0, Rw=0.5, leakage=Inf, G=0.01, flux0=1e-5)
end

function winding_case_system(name)
    p = case_parameters(name)
    network = PhysicalNetwork()
    add_component!(network, "source", ControlledVoltageSource(), "s", "ground")
    add_component!(network, "current", CurrentSensor(), "s", "x")
    add_component!(network, "series", Resistor(; resistance_Ohm=SERIES_OHM), "x", "p")
    add_component!(network, "winding", Winding(; turns=p.N, resistance_Ohm=p.Rw, leakage_reluctance_1_H=p.leakage,
        parallel_conductance_S=p.G, initial_flux_Wb=p.flux0), "p", "ground", "north", "ground")
    add_component!(network, "flux", FluxSensor(), "north", "m")
    add_component!(network, "core", FundamentalReluctance(; reluctance_1_H=CORE_RELUCTANCE), "m", "ground")
    system = BlockSystem()
    add_block!(system, "source", SineWave(; amplitude=1, frequency_Hz=50))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("source", 1), ("net", 1))
    return system
end

function winding_reference_outputs(name, times_s)
    p = case_parameters(name)
    leakage_H = p.leakage == Inf ? 0.0 : p.N^2 / p.leakage
    total_H = leakage_H + p.N^2 / CORE_RELUCTANCE
    winding_voltage(i, t) = (sin(100pi * t) - SERIES_OHM * i) / (1 + SERIES_OHM * p.G)
    function rhs!(dx, x, t)
        dx[1] = (winding_voltage(x[1], t) - p.Rw * x[1]) / total_H
        return nothing
    end
    output(i, t) = [i + p.G * winding_voltage(i, t), p.N * i / CORE_RELUCTANCE]
    state = [-CORE_RELUCTANCE * p.flux0 / p.N]
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-16)
    values = reduce(hcat, [output(state[1], times_s[1])])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state[1], times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function winding_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
