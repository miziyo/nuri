# 작업 312d: Fully Differential Op-Amp (Integrated Circuits).
#
# 식 출처: MathWorks 문서 (fullydifferentialopamp, 매개변수와 글 설명)와 PC Simscape 측정
# (docs/problems/311y-pc-probe.md 6절, 스크립트 lib_electrical_311y_probe.m G 사례). 문서에는 식이 없다.

"""
    EEFullyDifferentialStage(; gain, bandwidth_Hz, output_resistance_Ohm, minimum_output_V, maximum_output_V,
        differential_slew_rate_V_s, initial_differential_output_V)

완전 차동 연산 증폭기의 출력 단이다. 포트 (−, cm, +, 출력 +, 출력 −). 상태 s₊, s₋ (출력마다 하나):

    v_in = v₊ − v₋,   목표 u± = ±A v_in/2,   ds±/dt = clamp(2π f (u± − s±), −V̇/2, V̇/2)
    출력 ± (내부) = v_cm + s±,   그 뒤 직렬 R_out

출력 제한은 출력마다 접지 기준 절대 전압으로 한다: 내부 출력이 V_max 이상이고 s가 커지려 하면 s를 멈춘다 (모드
"위 멈춤"). V_min 이하이고 작아지려 하면 멈춘다 ("아래 멈춤"). 멈춘 출력은 2π f (u − s)의 부호가 바뀌거나 내부 출력이
경계를 다시 넘으면 풀린다. 공통 모드 (cm 단자 전압)는 제한하지 않는다 (PC 측정 G2c, G3).

모드 비트: 1 = 출력 + 위 멈춤, 2 = 출력 + 아래 멈춤, 4 = 출력 − 위 멈춤, 8 = 출력 − 아래 멈춤.
감시 함수 (출력마다 3개, 양쪽 교차): 내부 출력 − V_max, 내부 출력 − V_min, 변화율 r = 2π f (u − s)에 부호를 붙인 값
(`guards!` 주석).
"""
struct EEFullyDifferentialStage <: Component
    gain::Float64
    angular_bandwidth_rad_s::Float64
    output_conductance_S::Float64
    minimum_output_V::Float64
    maximum_output_V::Float64
    half_slew_rate_V_s::Float64
    initial_differential_output_V::Float64
end

port_domains(::EEFullyDifferentialStage) = ntuple(_ -> Electrical, 5)
component_states(::EEFullyDifferentialStage) = 2
initial_states(stage::EEFullyDifferentialStage) = [stage.initial_differential_output_V / 2,
    -stage.initial_differential_output_V / 2]
has_state_dependent_coefficients(::EEFullyDifferentialStage) = true
component_guards(::EEFullyDifferentialStage) = 6
guard_directions(::EEFullyDifferentialStage) = (0, 0, 0, 0, 0, 0)

# 출력 k (1 = +, 2 = −)의 멈추지 않은 변화율 2π f (u − s) [V/s].
@inline function ee_fd_free_rate(stage::EEFullyDifferentialStage, view, point, k)
    sign_value = k == 1 ? 1.0 : -1.0
    target_V = sign_value * stage.gain * (across(point, view, 3) - across(point, view, 1)) / 2
    return stage.angular_bandwidth_rad_s * (target_V - state(point, view, k))
end

@inline ee_fd_internal_output(view, point, k) = across(point, view, 2) + state(point, view, k)

@inline function evaluate!(residual, jacobian, stage::EEFullyDifferentialStage, view, point, mode)
    conductance_S = stage.output_conductance_S
    for k in 1:2
        port = 3 + k
        add_flow!(residual, view, port, conductance_S * (across(point, view, port) - ee_fd_internal_output(view, point, k)))
        add_jacobian!(jacobian, port_node(view, port), port_node(view, port), conductance_S)
        add_jacobian!(jacobian, port_node(view, port), port_node(view, 2), -conductance_S)
    end
    return nothing
end

@inline function state_derivatives!(dx, stage::EEFullyDifferentialStage, view, point, mode)
    for k in 1:2
        held = (mode >> (2 * (k - 1))) & 3
        rate = ee_fd_free_rate(stage, view, point, k)
        dx[view.states[k]] = held == 0 ? clamp(rate, -stage.half_slew_rate_V_s, stage.half_slew_rate_V_s) : 0.0
    end
    return nothing
end

@inline function guards!(values, stage::EEFullyDifferentialStage, view, point, mode)
    for k in 1:2
        output_V = ee_fd_internal_output(view, point, k)
        values[view.guards[3k - 2]] = output_V - stage.maximum_output_V
        values[view.guards[3k - 1]] = output_V - stage.minimum_output_V
        # 변화율 감시는 모드가 바뀔 때 부호가 뛰지 않게 고른다 (모드가 그대로인 동안 양수):
        # 위 멈춤 r, 아래 멈춤 −r, 풀림·경계 위 −r, 풀림·경계 아래 r, 풀림·경계 안 상수 1 (대칭 회로에서 r이 반올림
        # 잡음으로 0 둘레를 오가면 사건이 끝없이 생기므로).
        held = (mode >> (2 * (k - 1))) & 3
        rate = ee_fd_free_rate(stage, view, point, k)
        if held == 1
            value = rate
        elseif held == 2
            value = -rate
        elseif output_V >= stage.maximum_output_V
            value = -rate
        elseif output_V <= stage.minimum_output_V
            value = rate
        else
            value = 1.0
        end
        values[view.guards[3k]] = value
    end
    return nothing
end

# 출력 k의 멈춤 상태 (0 풀림, 1 위, 2 아래)를 그 점의 값으로 정한다. 변화율이 정확히 0이면 (시작 점 등) 지금
# 상태를 둔다. 이미 멈춘 출력은 변화율이 같은 쪽인 동안 멈춤을 유지한다 (사건 점은 경계 바로 앞일 수 있어서,
# 경계 비교만 쓰면 두 출력이 함께 닿을 때 모드 정리가 탐침 점과 사건 점 사이를 오간다).
function ee_fd_hold(stage::EEFullyDifferentialStage, view, point, k, mode)
    held = (mode >> (2 * (k - 1))) & 3
    rate = ee_fd_free_rate(stage, view, point, k)
    if rate == 0
        return held
    end
    output_V = ee_fd_internal_output(view, point, k)
    tolerance_V = 1e-6 * max(1.0, abs(output_V))
    if rate > 0 && (held == 1 || output_V >= stage.maximum_output_V - tolerance_V)
        return 1
    elseif rate < 0 && (held == 2 || output_V <= stage.minimum_output_V + tolerance_V)
        return 2
    end
    return 0
end

function next_mode(stage::EEFullyDifferentialStage, mode, guard, view, point)
    k = (guard - 1) ÷ 3 + 1
    shift = 2 * (k - 1)
    held = (mode >> shift) & 3
    kind = guard - 3 * (k - 1)
    output_V = ee_fd_internal_output(view, point, k)
    # 멈춘 출력은 변화율 부호가 바뀌면 (감시 3) 풀고, 경계 안으로 돌아왔으면 (cm 단자 전압이 움직인 때) 푼다.
    # 감시 3은 풀린 출력이 경계를 넘을 때도 부호가 뛴다. 그래서 변화율이 정말 0 근처이거나 반대쪽일 때만 푼다.
    rate = ee_fd_free_rate(stage, view, point, k)
    small = 1e-9 * stage.angular_bandwidth_rad_s * max(1.0, abs(stage.maximum_output_V), abs(stage.minimum_output_V))
    if (held == 1 && kind == 3 && rate <= small) || (held == 2 && kind == 3 && rate >= -small) || (held == 1 && kind == 1 && output_V < stage.maximum_output_V) ||
            (held == 2 && kind == 2 && output_V > stage.minimum_output_V)
        return mode & ~(3 << shift)
    end
    return (mode & ~(3 << shift)) | (ee_fd_hold(stage, view, point, k, mode) << shift)
end

settled_mode(stage::EEFullyDifferentialStage, view, point, mode) =
    ee_fd_hold(stage, view, point, 1, mode) | (ee_fd_hold(stage, view, point, 2, mode) << 2)

"""
    FullyDifferentialOpAmp(; gain=1e3, bandwidth_Hz=1.5e9, differential_input_resistance_Ohm=1.3e6,
        differential_input_capacitance_F=1.8e-12, common_input_resistance_Ohm=1e6, common_input_capacitance_F=2.3e-12,
        output_resistance_Ohm=1, minimum_output_V=-1.4, maximum_output_V=1.4, differential_slew_rate_V_s=5e9,
        common_port_resistance_Ohm=23e3, negative_supply_V=-5, positive_supply_V=5, initial_differential_output_V=0)

Simscape Electrical Fully Differential Op-Amp다. 포트 (−, cm, +, 출력 +, 출력 −). 기본값은 문서 값이다.

- 입력 (PC 측정): 각 입력 – R_diff/2 – 중간점, 중간점 – (R_com − R_diff/2) – 접지. 용량은 같은 꼴로 입력마다 2 C_diff,
  중간점 – 접지 1/(1/C_com − 1/(2 C_diff)). 그래서 R_com, C_com은 다른 입력을 열었을 때 한 입력에서 본 값이다.
- cm 단자: R_ocm을 거쳐 두 공급 전압의 중간 (V₊ₛ + V₋ₛ)/2에 이어진다.
- 출력 단: [`EEFullyDifferentialStage`](@ref) (f는 열린 루프 극점, V̇는 차동 출력 기준 슬루).

공급 전압은 매개변수다 (전원 포트 없음). 잡음, 열 포트는 없다.
"""
struct FullyDifferentialOpAmp <: CompositeComponent
    stage::EEFullyDifferentialStage
    half_differential_resistance_Ohm::Float64
    middle_resistance_Ohm::Float64
    input_capacitance_F::Float64
    middle_capacitance_F::Float64
    common_port_resistance_Ohm::Float64
    common_port_voltage_V::Float64
end

function FullyDifferentialOpAmp(; gain=1e3, bandwidth_Hz=1.5e9, differential_input_resistance_Ohm=1.3e6,
        differential_input_capacitance_F=1.8e-12, common_input_resistance_Ohm=1e6, common_input_capacitance_F=2.3e-12,
        output_resistance_Ohm=1, minimum_output_V=-1.4, maximum_output_V=1.4, differential_slew_rate_V_s=5e9,
        common_port_resistance_Ohm=23e3, negative_supply_V=-5, positive_supply_V=5, initial_differential_output_V=0)
    minimum_V, maximum_V = ee_check_output_range(minimum_output_V, maximum_output_V)
    half_Ohm = ee_positive_parameter(differential_input_resistance_Ohm, :differential_input_resistance_Ohm) / 2
    middle_Ohm = ee_positive_parameter(common_input_resistance_Ohm, :common_input_resistance_Ohm) - half_Ohm
    if middle_Ohm <= 0
        throw(ArgumentError("common_input_resistance_Ohm must exceed differential_input_resistance_Ohm/2"))
    end
    double_F = 2 * ee_positive_parameter(differential_input_capacitance_F, :differential_input_capacitance_F)
    inverse = 1 / ee_positive_parameter(common_input_capacitance_F, :common_input_capacitance_F) - 1 / double_F
    if inverse <= 0
        throw(ArgumentError("common_input_capacitance_F must be less than 2 differential_input_capacitance_F"))
    end
    stage = EEFullyDifferentialStage(ee_positive_parameter(gain, :gain),
        2pi * ee_positive_parameter(bandwidth_Hz, :bandwidth_Hz),
        1 / ee_positive_parameter(output_resistance_Ohm, :output_resistance_Ohm), minimum_V, maximum_V,
        ee_positive_parameter(differential_slew_rate_V_s, :differential_slew_rate_V_s) / 2,
        finite_electrical_parameter(initial_differential_output_V, :initial_differential_output_V))
    common_V = (finite_electrical_parameter(negative_supply_V, :negative_supply_V) +
        finite_electrical_parameter(positive_supply_V, :positive_supply_V)) / 2
    return FullyDifferentialOpAmp(stage, half_Ohm, middle_Ohm, double_F, 1 / inverse,
        ee_positive_parameter(common_port_resistance_Ohm, :common_port_resistance_Ohm), common_V)
end

composite_port_domains(::FullyDifferentialOpAmp) = ntuple(_ -> Electrical, 5)

function composite_parts(amplifier::FullyDifferentialOpAmp)
    parts = Tuple{String, Component, Tuple}[]
    push!(parts, ("stage", amplifier.stage, (1, 2, 3, 4, 5)))
    for (name, port) in (("negative", 1), ("positive", 3))
        push!(parts, ("$(name)_resistor", Resistor(; resistance_Ohm=amplifier.half_differential_resistance_Ohm),
            (port, "m")))
        push!(parts, ("$(name)_capacitor", Capacitor(; capacitance_F=amplifier.input_capacitance_F,
            series_resistance_Ohm=0), (port, "m")))
    end
    push!(parts, ("middle_resistor", Resistor(; resistance_Ohm=amplifier.middle_resistance_Ohm), ("m", "g")))
    push!(parts, ("middle_capacitor", Capacitor(; capacitance_F=amplifier.middle_capacitance_F,
        series_resistance_Ohm=0), ("m", "g")))
    push!(parts, ("common_resistor", Resistor(; resistance_Ohm=amplifier.common_port_resistance_Ohm), (2, "c")))
    push!(parts, ("common_source", DCVoltageSource(; voltage_V=amplifier.common_port_voltage_V), ("c", "g")))
    push!(parts, ("ground", ElectricalReference(), ("g",)))
    return parts
end
