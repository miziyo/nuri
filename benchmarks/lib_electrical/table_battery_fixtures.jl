# 작업 310j: Battery (Table-Based)의 시험 모델 T1~T3과 기준해를 만든다.
#
# 표 값은 Simscape 문서 기본값이다 (SOC 점 [0, .1, .25, .5, .75, .9, 1], V₀, R₀, R1, τ1, AH 27).
# - T1: SOC 표, RC 2개 (R2 = 1.5 R1, τ2 = 10 τ1, 가정 값), 가까운 값 보외, 처음 SOC 0.95.
#       방전 전류 i(t) = 20 + 15 sin(2π t/600) A (ControlledCurrentSource 입력 u = −i), 3600 s.
#       SOC가 0.95에서 약 0.2까지 내려가 표 꺾인 점을 여럿 지난다. 출력 [단자 전압].
# - T2: 온도 표 (T 점 [278, 293, 313] K, 모의 온도 300 K), 방향 R₀ (충전 표 = 1.2 R₀, 방전 표 = R₀),
#       자가 방전 R_SD 0.5 Ω (일부러 크게 해 SOC에 보이게 함), 선형 보외, RC 1개, SOC 출력, 처음 SOC 0.99.
#       충방전 전류 i(t) = −30 sin(2π t/400) A (충전 먼저), 1200 s. SOC가 1을 넘는 구간이 있어 선형 보외를 지난다.
#       출력 [SOC, 단자 전압].
# - T3: 0.05 Ω 저항 부하에 방전, RC 1개, 처음 SOC 0.6, 1800 s. 출력 [단자 전압].
# 기준해는 블록 코드와 따로 쓴 상태 식을 NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼 것이다.
# 모두 1000점 기록.
module ElectricalTableBatteryFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export TABLE_BATTERY_CASE_NAMES, TABLE_BATTERY_CASES, table_battery_case_system, table_battery_reference_outputs,
    table_battery_relative_error

const TABLE_BATTERY_CASE_NAMES = ("T1", "T2", "T3")
const TABLE_BATTERY_CASES = Dict(
    "T1" => (stop_s=3600.0, steps=1000),
    "T2" => (stop_s=1200.0, steps=1000),
    "T3" => (stop_s=1800.0, steps=1000))

const SOC_POINTS = [0, 0.1, 0.25, 0.5, 0.75, 0.9, 1]
const V0 = [3.5057, 3.566, 3.6337, 3.7127, 3.9259, 4.0777, 4.1928]
const R0 = [0.0085, 0.0085, 0.0087, 0.0082, 0.0083, 0.0085, 0.0085]
const R1 = [0.0029, 0.0024, 0.0026, 0.0016, 0.0023, 0.0018, 0.0017]
const TAU1 = [36.0, 45, 105, 29, 77, 33, 39]
const CAPACITY_C = 27 * 3600.0
const TEMPERATURES_K = [278.0, 293, 313]
const SIMULATION_K = 300.0
# 온도 표: 낮은 온도일수록 V₀ 조금 낮고 저항 크다 (가정 값).
const V0_T = hcat(V0 .- 0.02, V0, V0 .+ 0.01)
const R0_T = hcat(2.0 .* R0, R0, 0.7 .* R0)
const R1_T = hcat(1.5 .* R1, R1, 0.8 .* R1)
const TAU1_T = hcat(TAU1, TAU1, TAU1)
const LEAK_OHM = 0.5
const LOAD_OHM = 0.05

t1_current(t) = 20 + 15 * sin(2pi * t / 600)
t2_current(t) = -30 * sin(2pi * t / 400)

function table_battery_component(name)
    if name == "T1"
        return TableBattery(; rc_resistances_Ohm=[R1, 1.5 .* R1], rc_time_constants_s=[TAU1, 10 .* TAU1],
            initial_soc=0.95)
    elseif name == "T2"
        return TableBattery(; temperatures_K=TEMPERATURES_K, temperature_K=SIMULATION_K, open_circuit_voltages_V=V0_T,
            series_resistances_Ohm=R0_T, directional=true, charge_resistances_Ohm=1.2 .* R0_T,
            discharge_resistances_Ohm=R0_T, rc_resistances_Ohm=[R1_T], rc_time_constants_s=[TAU1_T],
            self_discharge=true, self_discharge_resistance_Ohm=LEAK_OHM, extrapolation=:linear, expose_soc=true,
            initial_soc=0.99)
    end
    return TableBattery(; rc_resistances_Ohm=[R1], rc_time_constants_s=[TAU1], initial_soc=0.6)
end

function table_battery_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "battery", table_battery_component(name), "p", "ground")
    if name == "T3"
        add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "p", "ground")
    else
        add_component!(network, "load", ControlledCurrentSource(), "p", "ground")
        # 전류 원천은 u를 + 단자로 보내므로 방전 전류 i는 u = −i다.
        if name == "T1"
            add_block!(system, "current", SineWave(; amplitude=-15, bias=-20, frequency_Hz=1 / 600))
        else
            add_block!(system, "current", SineWave(; amplitude=30, frequency_Hz=1 / 400))
        end
    end
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    add_block!(system, "net", NetworkBlock(network))
    if name != "T3"
        connect!(system, ("current", 1), ("net", 1))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 표 보간을 따로 쓴다.

# 선형 보간. clamp_ends면 범위 밖은 끝 값, 아니면 끝 구간 직선.
function interpolate(points, values, x, clamp_ends)
    if clamp_ends
        if x <= points[1]
            return values[1]
        elseif x >= points[end]
            return values[end]
        end
    end
    k = clamp(searchsortedlast(points, x), 1, length(points) - 1)
    return values[k] + (values[k + 1] - values[k]) * (x - points[k]) / (points[k + 1] - points[k])
end

# 온도 표를 모의 온도에서 SOC 열 하나로 줄인다 (온도 방향 선형).
column_at(table) = [interpolate(TEMPERATURES_K, table[row, :], SIMULATION_K, false) for row in axes(table, 1)]

function case_tables(name)
    if name == "T1"
        return (v0=V0, r0_discharge=R0, r0_charge=R0, rc_r=[R1, 1.5 .* R1], rc_tau=[TAU1, 10 .* TAU1],
            clamp_ends=true, soc0=0.95, leak_S=0.0)
    elseif name == "T2"
        return (v0=column_at(V0_T), r0_discharge=column_at(R0_T), r0_charge=column_at(1.2 .* R0_T),
            rc_r=[column_at(R1_T)], rc_tau=[column_at(TAU1_T)], clamp_ends=false, soc0=0.99, leak_S=1 / LEAK_OHM)
    end
    return (v0=V0, r0_discharge=R0, r0_charge=R0, rc_r=[R1], rc_tau=[TAU1], clamp_ends=true, soc0=0.6, leak_S=0.0)
end

function table_battery_reference_outputs(name, times_s)
    tables = case_tables(name)
    look(values, soc) = interpolate(SOC_POINTS, values, soc, tables.clamp_ends)
    # 방전 전류와 단자 전압. T3은 i = (V₀ − Σ v_k)/(R₀ + R_L).
    function current_and_voltage(x, t)
        soc = x[1] / CAPACITY_C
        open_V = look(tables.v0, soc) - sum(x[2:end])
        if name == "T3"
            current = open_V / (look(tables.r0_discharge, soc) + LOAD_OHM)
        elseif name == "T1"
            current = t1_current(t)
        else
            current = t2_current(t)
        end
        resistance = current > 0 ? look(tables.r0_discharge, soc) : look(tables.r0_charge, soc)
        return current, open_V - resistance * current
    end
    function rhs!(dx, x, t)
        soc = x[1] / CAPACITY_C
        current, _ = current_and_voltage(x, t)
        dx[1] = -current - tables.leak_S * look(tables.v0, soc)
        for k in eachindex(tables.rc_r)
            dx[1 + k] = (look(tables.rc_r[k], soc) * current - x[1 + k]) / look(tables.rc_tau[k], soc)
        end
        return nothing
    end
    function output(x, t)
        _, voltage = current_and_voltage(x, t)
        if name == "T2"
            return [x[1] / CAPACITY_C, voltage]
        end
        return [voltage]
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = vcat(tables.soc0 * CAPACITY_C, zeros(length(tables.rc_r)))
    values = reduce(hcat, [output(state, times_s[1])])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state, times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function table_battery_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
