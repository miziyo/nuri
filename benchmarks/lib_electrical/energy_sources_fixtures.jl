# 작업 302b: Solar Cell과 Battery의 시험 모델 S1, S2, B1, B2와 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 식이다. 태양 전지는 접합 전압의 단조 방정식을 이분법으로, 배터리는 DOPRI5 (rtol 1e-12)로 푼다.
# - S1: Solar Cell 기본값 (I_sc 7.34 A, V_oc 0.6 V, N 1.5), 부하 0.05 Ω, Ir = 500 + 500 sin(2π t) W/m². 출력 전압. 2 s.
# - S2: 8매개변수 (I_s 1e-8, I_s2 1e-6, N 1.3, N₂ 2, R_s 0.01, R_p 50, I_ph0 6), 직렬 36셀·병렬 2줄, T 320 K
#       (TIPH1 1e-3, TRS1 0.5, TRP1 −0.5), 부하 3 Ω, Ir = 800 + 200 sin(2π t). 출력 전압. 2 s.
# - B1: Battery 무한 용량, R₀ 0.1, 자가 방전 2000 Ω (내부 전원 양단), RC 두 구간 (0.05 Ω·10 s, 0.02 Ω·100 s), 부하 10 Ω,
#       충전 전류 0.5 sin(2π t/20) A. 출력 전압. 200 s.
# - B2: Battery 유한 용량 (기본 50 Ah, V₁ 11.5 V at 25 Ah), 방향별 저항 (충전 0.05, 방전 0.08 Ω), RC 한 구간
#       (0.01 Ω·60 s), 처음 30 Ah, 전하 출력, 충전 전류 20 sin(2π t/1800) A. 출력 [q, v]. 3600 s.
module ElectricalEnergySourcesFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export ENERGY_CASE_NAMES, ENERGY_CASES, energy_case_system, energy_reference_outputs, energy_relative_error

const ENERGY_CASE_NAMES = ("S1", "S2", "B1", "B2")
const ENERGY_CASES = Dict("S1" => (stop_s=2.0, steps=400), "S2" => (stop_s=2.0, steps=400),
    "B1" => (stop_s=200.0, steps=400), "B2" => (stop_s=3600.0, steps=400))

const CHARGE_C = 1.602176e-19
const BOLTZMANN_J_K = 1.3806503e-23
thermal_voltage(temperature_K) = BOLTZMANN_J_K * temperature_K / CHARGE_C

const S2 = (Is=1e-8, Is2=1e-6, N=1.3, N2=2.0, Rs=0.01, Rp=50.0, Iph0=6.0, series=36, parallel=2, T=320.0,
    TIPH1=1e-3, TRS1=0.5, TRP1=-0.5, load_Ohm=3.0)
const B1 = (R0=0.1, self_Ohm=2000.0, R=(0.05, 0.02), tau=(10.0, 100.0), load_Ohm=10.0, amplitude_A=0.5,
    period_s=20.0)
const B2 = (R_charge=0.05, R_discharge=0.08, R=0.01, tau=60.0, initial_Ah=30.0, amplitude_A=20.0, period_s=1800.0)

function energy_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "S1" || name == "S2"
        if name == "S1"
            cell = SolarCell()
            load_Ohm = 0.05
            add_block!(system, "irradiance", SineWave(; amplitude=500, bias=500, frequency_Hz=1.0))
        else
            cell = SolarCell(; parameterization=:eight_parameter, saturation_current_A=S2.Is,
                second_saturation_current_A=S2.Is2, emission_coefficient=S2.N, second_emission_coefficient=S2.N2,
                series_resistance_Ohm=S2.Rs, parallel_resistance_Ohm=S2.Rp, photo_current_A=S2.Iph0,
                series_cells=S2.series, parallel_strings=S2.parallel, simulation_temperature_K=S2.T, TIPH1=S2.TIPH1,
                TRS1=S2.TRS1, TRP1=S2.TRP1)
            load_Ohm = S2.load_Ohm
            add_block!(system, "irradiance", SineWave(; amplitude=200, bias=800, frequency_Hz=1.0))
        end
        add_component!(network, "cell", cell, "p", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=load_Ohm), "p", "ground")
        add_component!(network, "voltage", VoltageSensor(), "p", "ground")
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("irradiance", 1), ("net", 1))
        return system
    end
    if name == "B1"
        battery = EEBattery(; internal_resistance_Ohm=B1.R0, self_discharge=true,
            self_discharge_resistance_Ohm=B1.self_Ohm, rc_resistances_Ohm=collect(B1.R),
            rc_time_constants_s=collect(B1.tau))
        add_component!(network, "battery", battery, "p", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=B1.load_Ohm), "p", "ground")
        add_block!(system, "charger", SineWave(; amplitude=B1.amplitude_A, frequency_Hz=1 / B1.period_s))
    else
        battery = EEBattery(; capacity=:finite, directional=true, charge_resistance_Ohm=B2.R_charge,
            discharge_resistance_Ohm=B2.R_discharge, rc_resistances_Ohm=[B2.R], rc_time_constants_s=[B2.tau],
            expose_charge=true, initial_charge_Ah=B2.initial_Ah)
        add_component!(network, "battery", battery, "p", "ground")
        add_block!(system, "charger", SineWave(; amplitude=B2.amplitude_A, frequency_Hz=1 / B2.period_s))
    end
    add_component!(network, "charger", ControlledCurrentSource(), "p", "ground")
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("charger", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

function bisect(f, low, high)
    for _ in 1:300
        middle = (low + high) / 2
        if f(middle) > 0
            high = middle
        else
            low = middle
        end
        if high - low <= 1e-15 * max(1.0, abs(middle))
            break
        end
    end
    return (low + high) / 2
end

# 셀 하나의 (I_ph0, I_s, I_s2, N U_T, N₂ U_T, R_s, G_p)과 직렬·병렬 수.
function cell_parameters(name)
    if name == "S1"
        Vt = thermal_voltage(298.15)
        Is = 7.34 / (exp(0.6 / (1.5 * Vt)) - 1)
        return (Iph0=7.34, Is=Is, Is2=0.0, nVt=1.5 * Vt, n2Vt=2 * Vt, Rs=0.0, Gp=0.0, series=1, parallel=1,
            load=0.05)
    end
    Vt = thermal_voltage(S2.T)
    ratio = S2.T / 298.15
    Iph0 = S2.Iph0 * (1 + S2.TIPH1 * (S2.T - 298.15))
    Is = S2.Is * ratio^(3 / S2.N) * exp(1.11 * (ratio - 1) / (S2.N * Vt))
    Is2 = S2.Is2 * ratio^(3 / S2.N2) * exp(1.11 * (ratio - 1) / (S2.N2 * Vt))
    return (Iph0=Iph0, Is=Is, Is2=Is2, nVt=S2.N * Vt, n2Vt=S2.N2 * Vt, Rs=S2.Rs * ratio^S2.TRS1,
        Gp=1 / (S2.Rp * ratio^S2.TRP1), series=S2.series, parallel=S2.parallel, load=S2.load_Ohm)
end

function solar_reference(name, times_s)
    cell = cell_parameters(name)
    values = zeros(1, length(times_s))
    for (k, t) in enumerate(times_s)
        irradiance = name == "S1" ? 500 + 500 * sin(2pi * t) : 800 + 200 * sin(2pi * t)
        photo_A = cell.Iph0 * irradiance / 1000
        cell_current(vd) = photo_A - cell.Is * (exp(vd / cell.nVt) - 1) - cell.Is2 * (exp(vd / cell.n2Vt) - 1) -
            cell.Gp * vd
        # 부하: V = R N_p I_c, V = N_s (v_d − R_s I_c). v_d에 대해 증가 함수.
        function balance(vd)
            current = cell_current(vd)
            return cell.series * (vd - cell.Rs * current) - cell.load * cell.parallel * current
        end
        diode_V = bisect(balance, -1.0, 1.0)
        values[1, k] = cell.load * cell.parallel * cell_current(diode_V)
    end
    return values
end

function battery_reference(name, times_s)
    if name == "B1"
        # 자가 방전 저항은 내부 전원 양단에 있어 단자 식에 없다 (docs/problems/172 1번, 이 사례는 무한 용량).
        conductance = 1 / B1.load_Ohm
        capacities = collect(B1.tau) ./ collect(B1.R)
        # 방전 전류 i = G v − u, v = (V₀ + R₀ u − Σv_k)/(1 + R₀ G).
        function terminal_b1(x, t)
            charger = B1.amplitude_A * sin(2pi * t / B1.period_s)
            voltage = (12 + B1.R0 * charger - x[1] - x[2]) / (1 + B1.R0 * conductance)
            return voltage, conductance * voltage - charger
        end
        function b1!(dx, x, t)
            _, current = terminal_b1(x, t)
            for k in 1:2
                dx[k] = (current - x[k] / B1.R[k]) / capacities[k]
            end
            return nothing
        end
        state = zeros(2)
        rhs! = b1!
        output = (x, t) -> [terminal_b1(x, t)[1]]
    else
        capacity_C = 50 * 3600
        s1 = 25 / 50
        beta = (1 - 12 * s1 / 11.5) / (1 - s1)
        capacitance = B2.tau / B2.R
        function terminal_b2(x, t)
            current = -B2.amplitude_A * sin(2pi * t / B2.period_s)
            soc = x[1] / capacity_C
            open_V = 12 * soc / (1 - beta * (1 - soc))
            resistance = current > 0 ? B2.R_discharge : B2.R_charge
            return open_V - resistance * current - x[2], current
        end
        function b2!(dx, x, t)
            _, current = terminal_b2(x, t)
            dx[1] = -current
            dx[2] = (current - x[2] / B2.R) / capacitance
            return nothing
        end
        state = [B2.initial_Ah * 3600, 0.0]
        rhs! = b2!
        output = (x, t) -> [x[1], terminal_b2(x, t)[1]]
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = reduce(hcat, [output(state, times_s[1])])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state, times_s[k]))
    end
    return values
end

function energy_reference_outputs(name, times_s)
    if name in ("S1", "S2")
        return solar_reference(name, times_s)
    elseif name in ("B1", "B2")
        return battery_reference(name, times_s)
    end
    throw(ArgumentError("unknown case $name"))
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값 (B2의 전하 [C]와 전압 [V]은 크기가 다르다).
function energy_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
