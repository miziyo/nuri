# 작업 303c: 광전 소자와 Pressure Transducer의 시험 모델 O1~O3와 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 문서 식을 다시 쓴 것이다. 다이오드 회로는 접합 전압 v_j에 대한 단조 함수의
# 근을 이분법 (폭 1e-15 V)으로 구한다. 필터 상태는 NuriODE DOPRI5 (rtol 1e-12)로 적분한다.
# - O1: 3 sin(2π 50 t) V → 100 Ω → LED (기본 I-V 두 점) → 접지. 출력 광 출력 W, LED 전압.
# - O2: 광속 밀도 Φ = 5 + 5 sin(2π 10 t) W/m²를 받는 Photodiode 두 개 (기본 매개변수).
#   역바이어스: 음극 5 V, 양극 → 10 kΩ → 접지. 광기전: 양극 → 1 MΩ → 접지, 음극 접지. 출력 두 저항 전압.
# - O3: 등온 액체 저장조 압력 p = 6e5 + 5e5 sin(2π t) Pa에 Pressure Transducer 두 개.
#   계기압 (범위 8e5 Pa, R_out 200 Ω, 부하 10 kΩ)과 밀폐 계기압 (기준 2e5 Pa, 대역폭 2 Hz, R_out 0, 부하 10 kΩ).
module ElectricalOptoelectronicsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export OPTO_CASE_NAMES, OPTO_CASES, opto_case_system, opto_reference_outputs, opto_relative_error

const OPTO_CASE_NAMES = ("O1", "O2", "O3")
const OPTO_CASES = Dict("O1" => (stop_s=0.04, steps=400), "O2" => (stop_s=0.2, steps=200),
    "O3" => (stop_s=2.0, steps=200))

const CHARGE_C = 1.602176e-19
const BOLTZMANN_J_K = 1.3806503e-23
const THERMAL_VOLTAGE_V = BOLTZMANN_J_K * 298.15 / CHARGE_C

const O1 = (amplitude_V=3.0, frequency_Hz=50.0, series_Ohm=100.0, currents_A=(0.0017, 0.003), voltages_V=(0.9, 1.05),
    diode_series_Ohm=0.1, optical_W_A=0.005)
const O2 = (flux_bias=5.0, flux_amplitude=5.0, flux_frequency_Hz=10.0, bias_V=5.0, reverse_load_Ohm=1e4,
    photovoltaic_load_Ohm=1e6, sensitivity=25e-6 / 5, dark_A=5e-9, forward_A=0.1, forward_V=1.3, diode_series_Ohm=0.1)
const O3 = (mean_Pa=6e5, amplitude_Pa=5e5, frequency_Hz=1.0, gauge_range_Pa=8e5, atmosphere_Pa=101325.0,
    sealed_reference_Pa=2e5, bandwidth_Hz=2.0, full_scale_V=5.0, output_Ohm=200.0, load_Ohm=1e4)

function led_parameters()
    first_current_A, second_current_A = O1.currents_A
    # 두 점의 전압은 단자 전압이다 (Simscape, docs/problems/171 11번): R_S 강하를 뺀다.
    first_voltage_V = O1.voltages_V[1] - first_current_A * O1.diode_series_Ohm
    second_voltage_V = O1.voltages_V[2] - second_current_A * O1.diode_series_Ohm
    emission = ((first_voltage_V - second_voltage_V) / THERMAL_VOLTAGE_V) / (log(first_current_A) - log(second_current_A))
    emission_voltage_V = emission * THERMAL_VOLTAGE_V
    saturation_A = (first_current_A / (exp(first_voltage_V / emission_voltage_V) - 1) +
        second_current_A / (exp(second_voltage_V / emission_voltage_V) - 1)) / 2
    return saturation_A, emission_voltage_V
end

function photodiode_emission_voltage_V()
    # 순방향 점도 단자 전압이다 (docs/problems/171 12번).
    emission = (O2.forward_V - O2.forward_A * O2.diode_series_Ohm) / (THERMAL_VOLTAGE_V * log(O2.forward_A / O2.dark_A + 1))
    return emission * THERMAL_VOLTAGE_V
end

o2_flux(t) = O2.flux_bias + O2.flux_amplitude * sin(2pi * O2.flux_frequency_Hz * t)
o3_pressure(t) = O3.mean_Pa + O3.amplitude_Pa * sin(2pi * O3.frequency_Hz * t)

"""
    opto_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function opto_case_system(name)
    system = BlockSystem()
    network = PhysicalNetwork()
    if name == "O1"
        led = LightEmittingDiode(; currents_A=O1.currents_A, voltages_V=O1.voltages_V,
            series_resistance_Ohm=O1.diode_series_Ohm, optical_power_W_A=O1.optical_W_A)
        add_component!(network, "source", ACVoltageSource(; amplitude_V=O1.amplitude_V, frequency_Hz=O1.frequency_Hz),
            "s", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=O1.series_Ohm), "s", "a")
        add_component!(network, "led", led, "a", "ground")
        add_component!(network, "voltage", VoltageSensor(), "a", "ground")
    elseif name == "O2"
        reverse = Photodiode()
        photovoltaic = Photodiode()
        add_component!(network, "bias", DCVoltageSource(; voltage_V=O2.bias_V), "k", "ground")
        add_component!(network, "reverse", reverse, "a1", "k")
        add_component!(network, "reverse_load", Resistor(; resistance_Ohm=O2.reverse_load_Ohm), "a1", "ground")
        add_component!(network, "photovoltaic", photovoltaic, "a2", "ground")
        add_component!(network, "photovoltaic_load", Resistor(; resistance_Ohm=O2.photovoltaic_load_Ohm), "a2", "ground")
        add_component!(network, "reverse_voltage", VoltageSensor(), "a1", "ground")
        add_component!(network, "photovoltaic_voltage", VoltageSensor(), "a2", "ground")
        add_block!(system, "flux", SineWave(; amplitude=O2.flux_amplitude, bias=O2.flux_bias,
            frequency_Hz=O2.flux_frequency_Hz))
    elseif name == "O3"
        gauge = PressureTransducer(; fluid=:isothermal_liquid, pressure_range_Pa=O3.gauge_range_Pa,
            operation_mode=:gauge, atmospheric_pressure_Pa=O3.atmosphere_Pa, output_resistance_Ohm=O3.output_Ohm)
        sealed = PressureTransducer(; fluid=:isothermal_liquid, operation_mode=:sealed_gauge,
            reference_pressure_Pa=O3.sealed_reference_Pa, output_resistance_Ohm=0, dynamics=true,
            bandwidth_Hz=O3.bandwidth_Hz, initial_pressure_Pa=O3.mean_Pa - O3.sealed_reference_Pa)
        add_component!(network, "reservoir", ReservoirIL(; pressure_input=true), "p")
        add_component!(network, "gauge", gauge, "p", "v1", "ground")
        add_component!(network, "gauge_load", Resistor(; resistance_Ohm=O3.load_Ohm), "v1", "ground")
        add_component!(network, "sealed", sealed, "p", "v2", "ground")
        add_component!(network, "sealed_load", Resistor(; resistance_Ohm=O3.load_Ohm), "v2", "ground")
        add_component!(network, "gauge_voltage", VoltageSensor(), "v1", "ground")
        add_component!(network, "sealed_voltage", VoltageSensor(), "v2", "ground")
        add_block!(system, "pressure", SineWave(; amplitude=O3.amplitude_Pa, bias=O3.mean_Pa,
            frequency_Hz=O3.frequency_Hz))
    else
        throw(ArgumentError("unknown case $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    if name == "O2"
        connect!(system, ("flux", 1), ("net", 1))
        connect!(system, ("flux", 1), ("net", 2))
    elseif name == "O3"
        connect!(system, ("pressure", 1), ("net", 1))
    end
    return system
end

# 단조 함수 f의 근을 [low, high]에서 이분법으로 구한다.
function bisect_root(f, low, high)
    low_value = f(low)
    for _ in 1:200
        middle = (low + high) / 2
        middle_value = f(middle)
        if sign(middle_value) == sign(low_value)
            low = middle
            low_value = middle_value
        else
            high = middle
        end
        if high - low <= 1e-15
            break
        end
    end
    return (low + high) / 2
end

function o1_reference(times_s)
    saturation_A, emission_voltage_V = led_parameters()
    led_current(junction_V) = saturation_A * (exp(junction_V / emission_voltage_V) - 1)
    voltages_V = Float64[]
    optical_W = Float64[]
    for t in times_s
        source_V = O1.amplitude_V * sin(2pi * O1.frequency_Hz * t)
        # 원천 전압 = v_j + (R + R_S) i(v_j). v_j에 대해 증가한다.
        residual(junction_V) = junction_V + (O1.series_Ohm + O1.diode_series_Ohm) * led_current(junction_V) - source_V
        junction_V = bisect_root(residual, -10.0, 10.0)
        current_A = led_current(junction_V)
        push!(voltages_V, junction_V + O1.diode_series_Ohm * current_A)
        push!(optical_W, O1.optical_W_A * max(current_A, 0.0))
    end
    # 회로망 출력은 부품 순서다: LED 광 출력이 전압 센서보다 먼저다.
    return [optical_W, voltages_V]
end

function o2_reference(times_s)
    emission_voltage_V = photodiode_emission_voltage_V()
    reverse_V = Float64[]
    photovoltaic_V = Float64[]
    for t in times_s
        photocurrent_A = O2.sensitivity * o2_flux(t)
        current(junction_V) = O2.dark_A * (exp(junction_V / emission_voltage_V) - 1) - photocurrent_A
        # 역바이어스: v_a = −R i, v_a − 5 = v_j + R_S i.
        reverse_residual(junction_V) = junction_V + (O2.reverse_load_Ohm + O2.diode_series_Ohm) * current(junction_V) +
            O2.bias_V
        junction_V = bisect_root(reverse_residual, -10.0, 2.0)
        push!(reverse_V, -O2.reverse_load_Ohm * current(junction_V))
        # 광기전: v_b = v_j + R_S i = −R i.
        photovoltaic_residual(junction_V) = junction_V + (O2.photovoltaic_load_Ohm + O2.diode_series_Ohm) *
            current(junction_V)
        junction_V = bisect_root(photovoltaic_residual, -10.0, 2.0)
        push!(photovoltaic_V, -O2.photovoltaic_load_Ohm * current(junction_V))
    end
    return [reverse_V, photovoltaic_V]
end

function transducer_output(pressure_Pa, range_Pa)
    return O3.full_scale_V * clamp(pressure_Pa / range_Pa, 0.0, 1.0)
end

function o3_reference(times_s)
    gauge_V = [transducer_output(o3_pressure(t) - O3.atmosphere_Pa, O3.gauge_range_Pa) for t in times_s] .*
        (O3.load_Ohm / (O3.load_Ohm + O3.output_Ohm))
    function rhs!(dx, x, t)
        # 음의 압력은 필터 앞에서 0으로 자른다 (docs/problems/171 13번).
        dx[1] = 2pi * O3.bandwidth_Hz * (max(o3_pressure(t) - O3.sealed_reference_Pa, 0.0) - x[1])
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-9)
    filtered_Pa = zeros(length(times_s))
    filtered_Pa[1] = O3.mean_Pa - O3.sealed_reference_Pa
    state = [filtered_Pa[1]]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        filtered_Pa[k] = state[1]
    end
    sealed_V = [transducer_output(p, 1e6) for p in filtered_Pa]
    return [gauge_V, sealed_V]
end

"""
    opto_reference_outputs(name, times_s)

기준 출력 행렬 (행 = 출력, 열 = 시각)을 돌려준다.
"""
function opto_reference_outputs(name, times_s)
    if name == "O1"
        rows = o1_reference(times_s)
    elseif name == "O2"
        rows = o2_reference(times_s)
    elseif name == "O3"
        rows = o3_reference(times_s)
    else
        throw(ArgumentError("unknown case $name"))
    end
    return permutedims(reduce(hcat, rows))
end

function opto_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
