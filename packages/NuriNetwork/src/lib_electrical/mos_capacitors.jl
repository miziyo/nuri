# 작업 304e: Simscape Electrical NMOS Capacitor, PMOS Capacitor (기본 비선형 식).
# 식 출처: MathWorks NMOS Capacitor 문서. PMOS는 극성을 뒤집은 같은 식으로 가정했다.

"""
    MOSCapacitor(; polarity=:n, oxide_capacitance_F=345.31e-9, band_gap_eV=1.12, threshold_voltage_V=1.1471,
                 surface_potential_V=0.9338, body_factor_V05=1.1798, high_frequency=false,
                 measurement_temperature_K=298.15, simulation_temperature_K=nothing, initial_voltage_V=0)

MOS 용량이다. 포트 (G, B). 극성 전압 V = p (e_G − e_B) (NMOS p = +1, PMOS −1)로 게이트 전하 Q_G = −(Q_acc + Q_dep + Q_inv):

    V < V_fb:            Q_acc = −C_ox (V − V_fb)
    V_fb ≤ V < V_th:     Q_dep = (C_ox γ²/2)(1 − √(1 + 4(V − V_fb)/γ²))
    V ≥ V_th:            Q_dep = Q_dep(V_th) (− C_th (V − V_th) 고주파), Q_inv = −C_ox (V − V_th) (고주파면 0)

V_fb = V_th − φ − γ√φ, C_th = C_ox/√(1 + 4(V_th − V_fb)/γ²) (V_th에서의 전체 용량, 이미 C_ox와 공핍층의 직렬)이다.
C_ox와 한 번 더 합성하지 않는다 (Simscape, PC 측정 docs/problems/171 5번). 상태는 극성 전압 V,
내부 변수는 G로 들어가는 전류 i이고 C(V) dV/dt = p i, C = dQ_G/dV다.
`simulation_temperature_K`를 주면 φ(T) = U_T ln((T_m/T)³) + (T/T_m) φ(T_m) + EG (1 − T/T_m)이고
V_th(T) = V_fb + φ(T) + γ√φ(T)다 (V_fb는 측정 온도 값, 가정).
"""
struct MOSCapacitor <: Component
    polarity::Float64
    oxide_capacitance_F::Float64
    flat_band_voltage_V::Float64
    threshold_voltage_V::Float64
    body_factor_V05::Float64
    high_frequency::Bool
    threshold_capacitance_F::Float64
    initial_voltage_V::Float64
end

function MOSCapacitor(; polarity=:n, oxide_capacitance_F=345.31e-9, band_gap_eV=1.12, threshold_voltage_V=1.1471,
                      surface_potential_V=0.9338, body_factor_V05=1.1798, high_frequency=false,
                      measurement_temperature_K=298.15, simulation_temperature_K=nothing, initial_voltage_V=0)
    p = ee_polarity_sign(polarity)
    oxide_F = positive_electrical_parameter(oxide_capacitance_F, :oxide_capacitance_F)
    threshold_V = p * finite_electrical_parameter(threshold_voltage_V, :threshold_voltage_V)
    potential_V = positive_electrical_parameter(surface_potential_V, :surface_potential_V)
    gamma = positive_electrical_parameter(body_factor_V05, :body_factor_V05)
    flat_band_V = threshold_V - potential_V - gamma * sqrt(potential_V)
    if simulation_temperature_K !== nothing
        measurement_K = positive_electrical_parameter(measurement_temperature_K, :measurement_temperature_K)
        temperature_K = positive_electrical_parameter(simulation_temperature_K, :simulation_temperature_K)
        ratio = temperature_K / measurement_K
        potential_V = ee_thermal_voltage_V(temperature_K) * log((1 / ratio)^3) + ratio * potential_V +
            finite_electrical_parameter(band_gap_eV, :band_gap_eV) * (1 - ratio)
        if potential_V <= 0
            throw(ArgumentError("surface potential at the simulation temperature must stay positive"))
        end
        threshold_V = flat_band_V + potential_V + gamma * sqrt(potential_V)
    end
    # V_th에서의 전체 용량 (공핍 구간 끝 dQ/dV).
    threshold_F = oxide_F / sqrt(1 + 4 * (threshold_V - flat_band_V) / gamma^2)
    return MOSCapacitor(p, oxide_F, flat_band_V, threshold_V, gamma, high_frequency, threshold_F,
        finite_electrical_parameter(initial_voltage_V, :initial_voltage_V))
end

"""
    NMOSCapacitor(; kwargs...)

Simscape NMOS Capacitor (P형 기판)다. `MOSCapacitor(; polarity=:n, kwargs...)`와 같다.
"""
NMOSCapacitor(; kwargs...) = MOSCapacitor(; polarity=:n, kwargs...)

"""
    PMOSCapacitor(; threshold_voltage_V=-1.1471, kwargs...)

Simscape PMOS Capacitor (N형 기판)다. NMOS 식의 극성을 뒤집은 것으로 가정했고 문턱 기본값은 −1.1471 V다.
"""
PMOSCapacitor(; threshold_voltage_V=-1.1471, kwargs...) = MOSCapacitor(; polarity=:p, threshold_voltage_V, kwargs...)

port_domains(::MOSCapacitor) = (Electrical, Electrical)
component_states(::MOSCapacitor) = 1
component_internals(::MOSCapacitor) = 1
has_state_dependent_coefficients(::MOSCapacitor) = true
initial_states(component::MOSCapacitor) = [component.polarity * component.initial_voltage_V]

"""
    mos_gate_charge_C(component, voltage_V)

극성 게이트-기판 전압 V에서 게이트 전하 Q_G [C]와 용량 dQ_G/dV [F]를 돌려준다 (식은 `MOSCapacitor` 설명).
"""
function mos_gate_charge_C(component::MOSCapacitor, voltage_V)
    oxide_F = component.oxide_capacitance_F
    gamma2 = component.body_factor_V05^2
    flat_band_V = component.flat_band_voltage_V
    threshold_V = component.threshold_voltage_V
    if voltage_V < flat_band_V
        # 축적: Q_G = C_ox (V − V_fb).
        return oxide_F * (voltage_V - flat_band_V), oxide_F
    elseif voltage_V < threshold_V
        root = sqrt(1 + 4 * (voltage_V - flat_band_V) / gamma2)
        return -oxide_F * gamma2 / 2 * (1 - root), oxide_F / root
    end
    threshold_root = sqrt(1 + 4 * (threshold_V - flat_band_V) / gamma2)
    depletion_C = -oxide_F * gamma2 / 2 * (1 - threshold_root)
    if component.high_frequency
        return depletion_C + component.threshold_capacitance_F * (voltage_V - threshold_V), component.threshold_capacitance_F
    end
    return depletion_C + oxide_F * (voltage_V - threshold_V), oxide_F
end

@inline function evaluate!(residual, jacobian, component::MOSCapacitor, view, point, mode)
    # 상태가 극성 전압이므로 e_G − e_B = p V이고 전류는 내부 변수 i (G로 들어감)다.
    evaluate_through_source!(residual, view, internal(point, view, 1))
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_equation!(residual, view, 1, across_difference(point, view) - component.polarity * state(point, view, 1))
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    return nothing
end

@inline function state_derivatives!(dx, component::MOSCapacitor, view, point, mode)
    _, capacitance_F = mos_gate_charge_C(component, state(point, view, 1))
    dx[view.states[1]] = component.polarity * internal(point, view, 1) / capacitance_F
    return nothing
end
