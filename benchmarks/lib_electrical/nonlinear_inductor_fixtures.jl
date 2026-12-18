# 작업 310g: Nonlinear Inductor의 시험 모델 N1~N4와 기준해를 만든다.
#
# 회로: 사인 전압 원천 v_s = V sin(2π 50 t) → 직렬 저항 R 1 Ω → 인덕터 → 접지. 출력은 [단자 전류 i].
# 기준해는 블록과 따로 쓴 Φ(i_L) 정방향 식 (원점 대칭 표)을 이분법으로 거꾸로 풀고, 자속 식
#     dΦ/dt = v/N_w,   v = (v_s − R i_L)/(1 + R G_p)
# 를 NuriODE DOPRI5 (rtol 1e-12)로 푼다. V는 포화 영역을 지나도록 고른다. 0.06 s (3주기), 기록 600점.
# - N1: :linear, L 2e-4 H, N_w 10, V 0.5 V.
# - N2: :saturation_point (기본값: L 2e-4, L_sat 1e-4, Φ_sat 1.3e-5 Wb, N_w 10), V 0.2 V.
# - N3: :flux_current 기본 표, V 0.15 V, 처음 전류 0.5 A.
# - N4: :bh 기본 표 (l_e 0.032 m, A_e 1.6e-5 m², N_w 10), V 0.15 V.
module ElectricalNonlinearInductorFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export INDUCTOR_CASE_NAMES, INDUCTOR_CASES, inductor_case_system, inductor_reference_outputs, inductor_relative_error

const INDUCTOR_CASE_NAMES = ("N1", "N2", "N3", "N4")
# 자속 상태가 1e-5 Wb 크기라서 절대 허용 오차를 1e-17로 둔다 (1e-12이면 상대 1e-7 수준이 된다).
const INDUCTOR_CASES = Dict(name => (stop_s=0.06, steps=600, absolute_tolerance=1e-17)
    for name in INDUCTOR_CASE_NAMES)

const SERIES_OHM = 1.0
const PARASITIC_S = 1e-9
const TURNS = 10.0
const AMPLITUDES = Dict("N1" => 0.5, "N2" => 0.2, "N3" => 0.15, "N4" => 0.15)

const TABLE_I = [0, 0.64, 1.28, 1.92, 2.56, 3.2]
const TABLE_PHI = [0, 1.29, 2, 2.27, 2.36, 2.39] .* 1e-5
const TABLE_H = [0, 200, 400, 600, 800, 1000]
const TABLE_B = [0, 0.81, 1.25, 1.42, 1.48, 1.49]

function inductor_component(name)
    if name == "N1"
        return NonlinearInductor(; parameterization=:linear)
    elseif name == "N2"
        return NonlinearInductor()
    elseif name == "N3"
        return NonlinearInductor(; parameterization=:flux_current, initial_current_A=0.5)
    end
    return NonlinearInductor(; parameterization=:bh)
end

function inductor_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "source", ControlledVoltageSource(), "s", "ground")
    add_component!(network, "current", CurrentSensor(), "s", "x")
    add_component!(network, "series", Resistor(; resistance_Ohm=SERIES_OHM), "x", "p")
    add_component!(network, "inductor", inductor_component(name), "p", "ground")
    system = BlockSystem()
    add_block!(system, "source", SineWave(; amplitude=AMPLITUDES[name], frequency_Hz=50))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("source", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

# 양수 표에서 정방향 값 (원점 대칭, 끝 구간 기울기 외삽).
function odd_table(x_table, y_table, x)
    magnitude = abs(x)
    k = 1
    while k < length(x_table) - 1 && magnitude > x_table[k + 1]
        k += 1
    end
    value = y_table[k] + (y_table[k + 1] - y_table[k]) / (x_table[k + 1] - x_table[k]) * (magnitude - x_table[k])
    return sign(x) * value
end

# 정방향 Φ(i_L).
function forward_flux(name, current)
    if name == "N1"
        return 2e-4 / TURNS * current
    elseif name == "N2"
        saturation_current = 1.3e-5 * TURNS / 2e-4
        if abs(current) <= saturation_current
            return 2e-4 / TURNS * current
        end
        return 1e-4 / TURNS * current + sign(current) * 1.3e-5 * (1 - 1e-4 / 2e-4)
    elseif name == "N3"
        return odd_table(TABLE_I, TABLE_PHI, current)
    end
    return 1.6e-5 * odd_table(TABLE_H, TABLE_B, TURNS * current / 0.032)
end

# 이분법으로 Φ(i_L) = flux를 푼다.
function coil_current(name, flux)
    low = -1e3
    high = 1e3
    for _ in 1:200
        middle = (low + high) / 2
        if forward_flux(name, middle) < flux
            low = middle
        else
            high = middle
        end
    end
    return (low + high) / 2
end

function inductor_reference_outputs(name, times_s)
    amplitude = AMPLITUDES[name]
    function terminal(flux, t)
        coil = coil_current(name, flux)
        voltage = (amplitude * sin(100pi * t) - SERIES_OHM * coil) / (1 + SERIES_OHM * PARASITIC_S)
        return coil + PARASITIC_S * voltage, voltage
    end
    function rhs!(dx, x, t)
        _, voltage = terminal(x[1], t)
        dx[1] = voltage / TURNS
        return nothing
    end
    state = [name == "N3" ? forward_flux(name, 0.5) : 0.0]
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-18)
    values = reduce(hcat, [[terminal(state[1], times_s[1])[1]]])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, [terminal(state[1], times_s[k])[1]])
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function inductor_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
