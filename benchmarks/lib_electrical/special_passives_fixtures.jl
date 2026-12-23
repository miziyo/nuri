# 작업 307a: Crystal, Supercapacitor, Diffusion Resistor의 시험 모델과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 식이다.
# - X1 Crystal (직렬 공진 1 kHz, C₁ 1 µF, Q 50, C₀ 4.7 µF), X2 (병렬 공진 1.1 kHz, C_L 2 µF, R₁ 5 Ω):
#   원천 2 sin(2π 1 kHz t) V가 50 Ω을 거쳐 구동한다. 기준해는 선형 회로 (C₀ 직렬 저항 1e-6 Ω 포함)와 사인 원천을
#   묶은 상태 방정식의 행렬 지수 함수다. 전류와 단자 전압을 비교한다.
# - S1 Supercapacitor (N_s 2, N_p 3, R_d 500 Ω): 전류원 2 sin(2π 0.5 t) A, 2 s. S2: 처음 전압 4 V, 5 Ω 부하로 방전.
#   기준해는 손으로 쓴 셀 식 (단자 전압은 KCL의 닫힌 식)을 NuriODE DOPRI5 rtol 1e-12로 적분한 값이다.
# - D1 Diffusion Resistor (R₀ 100 Ω, 단순 매개변수화 v_crit 4, v_co 2), D2 (계수 p₂ 0.1, θ₂ 0.5, p₃ 0.3, θ₃ 0.2,
#   공차 :max 5 %): 원천 12 sin(2π 50 t) V를 바로 건다. 전류의 닫힌 식과 비교한다.
module ElectricalSpecialPassivesFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export SPECIAL_PASSIVE_CASE_NAMES, SPECIAL_PASSIVE_CASES, special_passive_case_system,
       special_passive_reference_outputs, special_passive_relative_error

const SPECIAL_PASSIVE_CASE_NAMES = ("X1", "X2", "S1", "S2", "D1", "D2")
# bdf_limit: Crystal은 Q 50의 약한 감쇠 진동 5주기라 BDF (rtol 1e-10)의 위상 오차가 쌓여 1.2e-8에 이른다
# (DOPRI5는 1e-10). 그래서 X1, X2의 BDF 한계만 5e-8로 둔다.
const SPECIAL_PASSIVE_CASES = Dict(
    "X1" => (stop_s=5e-3, steps=500, bdf_limit=5e-8), "X2" => (stop_s=5e-3, steps=500, bdf_limit=5e-8),
    "S1" => (stop_s=2.0, steps=400, bdf_limit=1e-8), "S2" => (stop_s=2.0, steps=400, bdf_limit=1e-8),
    "D1" => (stop_s=0.04, steps=400, bdf_limit=1e-8), "D2" => (stop_s=0.04, steps=400, bdf_limit=1e-8))

const SOURCE_OHM = 50.0
const SHUNT_SERIES_OHM = 1e-6

function crystal(name)
    if name == "X1"
        return Crystal(; series_frequency_Hz=1e3, motional_capacitance_F=1e-6, resistance_parameterization=:quality_factor,
            quality_factor=50, shunt_capacitance_F=4.7e-6)
    end
    return Crystal(; parameterization=:parallel, parallel_frequency_Hz=1.1e3, motional_capacitance_F=1e-6,
        load_capacitance_F=2e-6, series_resistance_Ohm=5, shunt_capacitance_F=4.7e-6)
end

supercapacitor(name) = name == "S1" ? Supercapacitor(; series_cells=2, parallel_cells=3,
    self_discharge_resistance_Ohm=500) : Supercapacitor(; series_cells=2, parallel_cells=3,
    self_discharge_resistance_Ohm=500, initial_voltage_V=4)

diffusion(name) = name == "D1" ? DiffusionResistor(; resistance_Ohm=100) : DiffusionResistor(; resistance_Ohm=100,
    parameterization=:coefficients, quadratic_coefficient=0.1, quadratic_inverse_V=0.5, linear_coefficient=0.3,
    linear_inverse_V=0.2, tolerance_application=:max)

function special_passive_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if startswith(name, "X")
        add_component!(network, "source", ControlledVoltageSource(), "s", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=SOURCE_OHM), "s", "a")
        add_component!(network, "current", CurrentSensor(), "a", "b")
        add_component!(network, "crystal", crystal(name), "b", "ground")
        add_component!(network, "voltage", VoltageSensor(), "b", "ground")
        add_block!(system, "source", SineWave(; amplitude=2, frequency_Hz=1e3))
    elseif startswith(name, "S")
        add_component!(network, "supercapacitor", supercapacitor(name), "p", "ground")
        add_component!(network, "voltage", VoltageSensor(), "p", "ground")
        if name == "S1"
            add_component!(network, "source", ControlledCurrentSource(), "p", "ground")
            add_block!(system, "source", SineWave(; amplitude=2, frequency_Hz=0.5))
        else
            add_component!(network, "load", Resistor(; resistance_Ohm=5), "p", "ground")
        end
    else
        add_component!(network, "source", ControlledVoltageSource(), "s", "ground")
        add_component!(network, "current", CurrentSensor(), "s", "p")
        add_component!(network, "resistor", diffusion(name), "p", "ground")
        add_block!(system, "source", SineWave(; amplitude=12, frequency_Hz=50))
    end
    add_block!(system, "net", NetworkBlock(network))
    if name != "S2"
        connect!(system, ("source", 1), ("net", 1))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# Crystal 회로 값 (L₁, R₁, C₁, C₀).
function crystal_values(name)
    C1 = 1e-6
    C0 = 4.7e-6
    if name == "X1"
        L1 = 1 / ((2pi * 1e3)^2 * C1)
        R1 = 2pi * 1e3 * L1 / 50
    else
        outer = C0 + 2e-6
        L1 = (C1 + outer) / ((2pi * 1.1e3)^2 * C1 * outer)
        R1 = 5.0
    end
    return L1, R1, C1, C0
end

# 상태 [v_C0, i_L, v_C1, sin ωt, cos ωt]의 선형 계수와 단자 전압·전류의 출력 계수.
function crystal_matrices(name)
    L1, R1, C1, C0 = crystal_values(name)
    omega = 2pi * 1e3
    amplitude = 2.0
    r0 = SHUNT_SERIES_OHM
    # C₀ 가지 전류 i₀ = (V − v_C0 − R_s i_L)/(R_s + r₀), 단자 전압 v = v_C0 + r₀ i₀ (V = A sin ωt).
    # (v − v_C0)/r₀ 꼴은 빼기 소거로 1e-8 오차가 생기므로 i₀를 바로 쓴다.
    i0_row = [-1.0, -SOURCE_OHM, 0.0, amplitude, 0.0] ./ (SOURCE_OHM + r0)
    v_row = [1.0, 0, 0, 0, 0] .+ r0 .* i0_row
    A = zeros(5, 5)
    A[1, :] = i0_row ./ C0
    A[2, :] = (v_row .- [0.0, R1, 1.0, 0, 0]) ./ L1
    A[3, 2] = 1 / C1
    A[4, 5] = omega
    A[5, 4] = -omega
    # 전류 = (V − v)/R_s.
    current_row = ([0.0, 0, 0, amplitude, 0] .- v_row) ./ SOURCE_OHM
    return A, current_row, v_row
end

function crystal_reference(name, times_s)
    A, current_row, v_row = crystal_matrices(name)
    x0 = [0.0, 0.0, 0.0, 0.0, 1.0]
    values = zeros(2, length(times_s))
    for (column, t) in enumerate(times_s)
        x = exp(A * t) * x0
        values[1, column] = dot(current_row, x)
        values[2, column] = dot(v_row, x)
    end
    return values
end

# Supercapacitor 셀 식: 단자 전압 v와 상태 미분.
function supercapacitor_voltage(name, x, t)
    R = (0.2, 90.0, 1000.0)
    series = 2.0
    parallel = 3.0
    # 자가 방전 저항 하나가 직렬 셀 줄 전체의 양단에 있다 (docs/problems/173 8번).
    discharge = series / 500
    source = name == "S1" ? 2 * sin(2pi * 0.5 * t) : 0.0
    load = name == "S1" ? 0.0 : 1 / 5
    # source = v load + N_p (Σ (v/N_s − V_n)/R_n + (v/N_s)/R_d).
    sum_states = sum(x[n] / R[n] for n in 1:3)
    sum_conductance = sum(1 / R[n] for n in 1:3) + discharge
    return (source + parallel * sum_states) / (load + parallel * sum_conductance / series)
end

function supercapacitor_rhs!(dx, x, t, name)
    R = (0.2, 90.0, 1000.0)
    C = (2.5, 1.5, 4.0)
    cell = supercapacitor_voltage(name, x, t) / 2
    for n in 1:3
        capacitance = C[n]
        if n == 1 && x[1] > 0
            capacitance += 0.95 * x[1]
        end
        dx[n] = (cell - x[n]) / R[n] / capacitance
    end
    return nothing
end

function supercapacitor_reference(name, times_s)
    x = fill(name == "S1" ? 0.0 : 2.0, 3)
    values = zeros(1, length(times_s))
    values[1, 1] = supercapacitor_voltage(name, x, times_s[1])
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    for k in 2:length(times_s)
        problem = ODEProblem((dx, state, t) -> supercapacitor_rhs!(dx, state, t, name), x, (times_s[k - 1], times_s[k]))
        x = solve_ode(problem, method).x[:, end]
        values[1, k] = supercapacitor_voltage(name, x, times_s[k])
    end
    return values
end

function diffusion_current(name, v)
    if name == "D1"
        R0 = 100.0
        p2 = p3 = 2 / (2 * 4)
        theta2 = theta3 = 1 / 2    # θ = 1/v_co (docs/problems/173 9번)
    else
        R0 = 100.0 * 1.05
        p2, theta2, p3, theta3 = 0.1, 0.5, 0.3, 0.2
    end
    R = R0 * (1 - p2 - p3 + p2 * sqrt(1 + (theta2 * v)^2) + p3 * cbrt(1 + abs(theta3 * v)^3))
    return v / R
end

function special_passive_reference_outputs(name, times_s)
    if startswith(name, "X")
        return crystal_reference(name, times_s)
    elseif startswith(name, "S")
        return supercapacitor_reference(name, times_s)
    end
    return reshape([diffusion_current(name, 12 * sin(2pi * 50 * t)) for t in times_s], 1, :)
end

# 행마다 그 행의 최대 크기로 나눈 오차의 최댓값.
function special_passive_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
