# 작업 303b: 전기-열 변환기와 Strain Gauge의 시험 모델 T1~T5와 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 문서 식을 다시 쓴 것이다. 상태가 있으면 NuriODE DOPRI5 (rtol 1e-12)로 적분한다.
# - T1: 5 mA 전류원 → NTC Thermistor. 열 포트는 1/K_d 열저항으로 298.15 K 주변에 묶는다. 출력 v, T.
# - T2: 10 V → PTC (Switching), 1 V → PTC (RTD). 열저항 1/K_d로 주변 (각 298.15 K, 250 K)에 묶는다.
#   PTC는 스스로 데워져 T_c (약 394.9 K)를 지나고, RTD는 0 °C 아래 (C 항)에서 움직인다. 출력 i 두 개.
# - T3: 열유량 0.01 W → Type K Thermocouple (C = 1e-3 J/K), 전기 쪽은 1 kΩ 부하. 출력 v. T = 298.15 + 10 t.
# - T4: 2 A 전류원 → Peltier Device. A는 열 질량 0.05 J/K (300 K에서 시작), B는 300 K 온도원. 출력 v, T_A.
# - T5: 5 V → 100 Ω → Strain Gauge (100 Ω, K = 2) → 접지. ε = 1e-3 sin(2π t). 출력 게이지 전압.
module ElectricalElectrothermalFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export ELECTROTHERMAL_CASE_NAMES, ELECTROTHERMAL_CASES, electrothermal_case_system,
       electrothermal_reference_outputs, electrothermal_relative_error

const ELECTROTHERMAL_CASE_NAMES = ("T1", "T2", "T3", "T4", "T5")
const ELECTROTHERMAL_CASES = Dict("T1" => (stop_s=20.0, steps=200), "T2" => (stop_s=40.0, steps=200),
    "T3" => (stop_s=20.0, steps=200), "T4" => (stop_s=60.0, steps=200), "T5" => (stop_s=2.0, steps=200))

const T1 = (current_A=5e-3, R0_Ohm=1000.0, B_K=3500.0, T0_K=298.15, time_constant_s=5.0, dissipation_W_K=0.75e-3,
    ambient_K=298.15)
const T2 = (ptc_voltage_V=10.0, rtd_voltage_V=1.0, R0_Ohm=1000.0, alpha0_1_K=-0.01, T0_K=298.15, R1_Ohm=10000.0,
    alpha1_1_K=1.0, T1_K=398.15, rtd_R0_Ohm=100.0, A=3.9083e-3, B=-5.775e-7, C=-4.183e-12, time_constant_s=5.0,
    dissipation_W_K=0.75e-3, ptc_ambient_K=298.15, rtd_ambient_K=250.0)
# NIST ITS-90 Type K (0~1372 °C) 계수 [mV].
const TYPE_K_COEFFICIENTS_MV = (-0.176004136860e-1, 0.389212049750e-1, 0.185587700320e-4, -0.994575928740e-7,
    0.318409457190e-9, -0.560728448890e-12, 0.560750590590e-15, -0.320207200030e-18, 0.971511471520e-22,
    -0.121047212750e-25)
const TYPE_K_EXPONENTIAL_MV = (0.118597600000, -0.118343200000e-3, 0.126968600000e3)
const T3 = (heat_W=0.01, time_constant_s=1.0, dissipation_W_K=1e-3, initial_K=298.15, reference_K=273.15,
    load_Ohm=1000.0)
const T4 = (current_A=2.0, seebeck_V_K=220e-6, resistance_Ohm=0.02, conductance_W_K=1.5e-3, mass_J_K=0.05,
    hot_K=300.0)
const T5 = (supply_V=5.0, series_Ohm=100.0, gauge_Ohm=100.0, gauge_factor=2.0, strain_amplitude=1e-3,
    frequency_Hz=1.0)

function add_ambient!(network, name, thermal_node, resistance_K_W, temperature_K)
    add_component!(network, "$(name)_ambient", TemperatureSource(; temperature_K), "$(name)_air")
    add_component!(network, "$(name)_loss", ThermalResistance(; resistance_K_W), thermal_node, "$(name)_air")
    return network
end

"""
    electrothermal_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function electrothermal_case_system(name)
    system = BlockSystem()
    network = PhysicalNetwork()
    if name == "T1"
        thermistor = Thermistor(; nominal_resistance_Ohm=T1.R0_Ohm, B_K=T1.B_K, reference_temperature_K=T1.T0_K,
            time_constant_s=T1.time_constant_s, dissipation_factor_W_K=T1.dissipation_W_K,
            initial_temperature_K=T1.ambient_K)
        add_component!(network, "source", DCCurrentSource(; current_A=T1.current_A), "p", "ground")
        add_component!(network, "thermistor", thermistor, "p", "ground", "h")
        add_ambient!(network, "t", "h", 1 / T1.dissipation_W_K, T1.ambient_K)
        add_component!(network, "voltage", VoltageSensor(), "p", "ground")
        add_component!(network, "temperature", TemperatureSensor(), "h", "ground")
    elseif name == "T2"
        ptc = PTCThermistor(; parameterization=:switching, nominal_resistance_Ohm=T2.R0_Ohm, alpha0_1_K=T2.alpha0_1_K,
            reference_temperature_K=T2.T0_K, R1_Ohm=T2.R1_Ohm, alpha1_1_K=T2.alpha1_1_K, T1_K=T2.T1_K,
            time_constant_s=T2.time_constant_s, dissipation_factor_W_K=T2.dissipation_W_K,
            initial_temperature_K=T2.ptc_ambient_K)
        rtd = PTCThermistor(; parameterization=:rtd, nominal_resistance_Ohm=T2.rtd_R0_Ohm, A_1_degC=T2.A,
            B_1_degC2=T2.B, C_1_degC4=T2.C, time_constant_s=T2.time_constant_s,
            dissipation_factor_W_K=T2.dissipation_W_K, initial_temperature_K=T2.rtd_ambient_K)
        add_component!(network, "ptc_source", DCVoltageSource(; voltage_V=T2.ptc_voltage_V), "s1", "ground")
        add_component!(network, "ptc_current", CurrentSensor(), "s1", "p1")
        add_component!(network, "ptc", ptc, "p1", "ground", "h1")
        add_ambient!(network, "a1", "h1", 1 / T2.dissipation_W_K, T2.ptc_ambient_K)
        add_component!(network, "rtd_source", DCVoltageSource(; voltage_V=T2.rtd_voltage_V), "s2", "ground")
        add_component!(network, "rtd_current", CurrentSensor(), "s2", "p2")
        add_component!(network, "rtd", rtd, "p2", "ground", "h2")
        add_ambient!(network, "a2", "h2", 1 / T2.dissipation_W_K, T2.rtd_ambient_K)
    elseif name == "T3"
        thermocouple = Thermocouple(; coefficients_mV=collect(TYPE_K_COEFFICIENTS_MV),
            exponential_mV=TYPE_K_EXPONENTIAL_MV, reference_temperature_K=T3.reference_K,
            time_constant_s=T3.time_constant_s, dissipation_factor_W_K=T3.dissipation_W_K,
            initial_temperature_K=T3.initial_K)
        add_component!(network, "heater", HeatFlowRateSource(; heat_flow_W=T3.heat_W), "ground", "h")
        add_component!(network, "thermocouple", thermocouple, "p", "ground", "h")
        add_component!(network, "load", Resistor(; resistance_Ohm=T3.load_Ohm), "p", "ground")
        add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    elseif name == "T4"
        peltier = PeltierDevice(; seebeck_V_K=T4.seebeck_V_K, resistance_Ohm=T4.resistance_Ohm,
            thermal_conductance_W_K=T4.conductance_W_K)
        add_component!(network, "source", DCCurrentSource(; current_A=T4.current_A), "p", "ground")
        add_component!(network, "peltier", peltier, "p", "ground", "cold", "hot")
        add_component!(network, "mass", ThermalMass(; mass_kg=T4.mass_J_K, specific_heat_J_kg_K=1,
            initial_temperature_K=T4.hot_K), "cold")
        add_component!(network, "sink", TemperatureSource(; temperature_K=T4.hot_K), "hot")
        add_component!(network, "voltage", VoltageSensor(), "p", "ground")
        add_component!(network, "temperature", TemperatureSensor(), "cold", "ground")
    elseif name == "T5"
        add_component!(network, "supply", DCVoltageSource(; voltage_V=T5.supply_V), "s", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=T5.series_Ohm), "s", "g")
        add_component!(network, "gauge", StrainGauge(; resistance_Ohm=T5.gauge_Ohm, gauge_factor=T5.gauge_factor),
            "g", "ground")
        add_component!(network, "voltage", VoltageSensor(), "g", "ground")
        add_block!(system, "strain", SineWave(; amplitude=T5.strain_amplitude, frequency_Hz=T5.frequency_Hz))
    else
        throw(ArgumentError("unknown case $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    if name == "T5"
        connect!(system, ("strain", 1), ("net", 1))
    end
    return system
end

# rhs!로 정한 상태를 기록 시각마다 DOPRI5 (rtol 1e-12)로 적분한다. 열은 시각, 행은 상태다.
function integrate_reference(rhs!, initial, times_s)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    states = zeros(length(initial), length(times_s))
    states[:, 1] = initial
    current = collect(Float64, initial)
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, current, (times_s[k - 1], times_s[k]))
        current = solve_ode(problem, method).x[:, end]
        states[:, k] = current
    end
    return states
end

ntc_resistance(T) = T1.R0_Ohm * exp(T1.B_K * (1 / T - 1 / T1.T0_K))

function ptc_resistance(T)
    curie_K = (log(T2.R1_Ohm) - log(T2.R0_Ohm) + T2.alpha0_1_K * T2.T0_K - T2.alpha1_1_K * T2.T1_K) /
        (T2.alpha0_1_K - T2.alpha1_1_K)
    if T <= curie_K
        return T2.R0_Ohm * exp(T2.alpha0_1_K * (T - T2.T0_K))
    end
    return T2.R1_Ohm * exp(T2.alpha1_1_K * (T - T2.T1_K))
end

function rtd_resistance(T)
    celsius = T - 273.15
    if celsius <= 0
        return T2.rtd_R0_Ohm * (1 + T2.A * celsius + T2.B * celsius^2 + T2.C * (celsius - 100) * celsius^3)
    end
    return T2.rtd_R0_Ohm * (1 + T2.A * celsius + T2.B * celsius^2)
end

function type_k_voltage_V(T)
    t = T - T3.reference_K
    value_mV = sum(TYPE_K_COEFFICIENTS_MV[n + 1] * t^n for n in 0:9)
    a0, a1, a2 = TYPE_K_EXPONENTIAL_MV
    value_mV += a0 * exp(a1 * (t - a2)^2)
    return value_mV / 1000
end

function t1_reference(times_s)
    capacity_J_K = T1.time_constant_s * T1.dissipation_W_K
    function rhs!(dx, x, t)
        heating_W = T1.current_A^2 * ntc_resistance(x[1])
        loss_W = T1.dissipation_W_K * (x[1] - T1.ambient_K)
        dx[1] = (heating_W - loss_W) / capacity_J_K
        return nothing
    end
    temperatures_K = integrate_reference(rhs!, [T1.ambient_K], times_s)[1, :]
    return [T1.current_A .* ntc_resistance.(temperatures_K), temperatures_K]
end

function t2_reference(times_s)
    capacity_J_K = T2.time_constant_s * T2.dissipation_W_K
    function rhs!(dx, x, t)
        dx[1] = (T2.ptc_voltage_V^2 / ptc_resistance(x[1]) - T2.dissipation_W_K * (x[1] - T2.ptc_ambient_K)) /
            capacity_J_K
        dx[2] = (T2.rtd_voltage_V^2 / rtd_resistance(x[2]) - T2.dissipation_W_K * (x[2] - T2.rtd_ambient_K)) /
            capacity_J_K
        return nothing
    end
    states = integrate_reference(rhs!, [T2.ptc_ambient_K, T2.rtd_ambient_K], times_s)
    return [T2.ptc_voltage_V ./ ptc_resistance.(states[1, :]), T2.rtd_voltage_V ./ rtd_resistance.(states[2, :])]
end

function t3_reference(times_s)
    capacity_J_K = T3.time_constant_s * T3.dissipation_W_K
    temperatures_K = T3.initial_K .+ T3.heat_W / capacity_J_K .* times_s
    return [type_k_voltage_V.(temperatures_K)]
end

# 열 질량 절점의 보존식: C dT_A/dt + Q_A = 0, Q_A = α T_A I − I² R/2 + K (T_A − T_B).
function t4_reference(times_s)
    I = T4.current_A
    function rhs!(dx, x, t)
        heat_into_device_W = T4.seebeck_V_K * x[1] * I - I^2 * T4.resistance_Ohm / 2 +
            T4.conductance_W_K * (x[1] - T4.hot_K)
        dx[1] = -heat_into_device_W / T4.mass_J_K
        return nothing
    end
    temperatures_K = integrate_reference(rhs!, [T4.hot_K], times_s)[1, :]
    voltages_V = T4.seebeck_V_K .* (T4.hot_K .- temperatures_K) .+ I * T4.resistance_Ohm
    return [voltages_V, temperatures_K]
end

function t5_reference(times_s)
    values = map(times_s) do t
        strain = T5.strain_amplitude * sin(2pi * T5.frequency_Hz * t)
        gauge_Ohm = T5.gauge_Ohm * (1 + T5.gauge_factor * strain)
        T5.supply_V * gauge_Ohm / (T5.series_Ohm + gauge_Ohm)
    end
    return [values]
end

"""
    electrothermal_reference_outputs(name, times_s)

기준 출력 행렬 (행 = 센서, 열 = 시각)을 돌려준다.
"""
function electrothermal_reference_outputs(name, times_s)
    if name == "T1"
        rows = t1_reference(times_s)
    elseif name == "T2"
        rows = t2_reference(times_s)
    elseif name == "T3"
        rows = t3_reference(times_s)
    elseif name == "T4"
        rows = t4_reference(times_s)
    elseif name == "T5"
        rows = t5_reference(times_s)
    else
        throw(ArgumentError("unknown case $name"))
    end
    return permutedims(reduce(hcat, rows))
end

function electrothermal_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
