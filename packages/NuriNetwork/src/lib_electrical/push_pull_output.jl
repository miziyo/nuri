# 작업 311k: Push-Pull Output (Integrated Circuits), 선형 출력 모델.
#
# 식 출처는 MathWorks 문서 (pushpulloutput)다. 문서는 V_g = k (X + c)만 식으로 주고 나머지는 글로 설명한다:
# 제어 전압원 + 직렬 출력 저항 + 병렬 용량 (RC 시간 상수 = 전파 지연), 원천 입력은 전원 레일 사이로 제한하고 전원
# 전압에서 빼서 뒤집는다, 출력과 레일 사이 구분 선형 보호 다이오드. Quadratic 출력 모델은 없다.

"""
    PushPullDrive(; input_scaling_V=1, input_offset=0, negative_rail_V=0, positive_rail_V=5)

Push-Pull Output의 내부 제어 전압원이다. 포트 (s, g)와 입력 X 하나.

    V_g = k (X + c),   v_s − v_g = V₊ + V₋ − clamp(V_g, V₋, V₊)

가정: "전원 전압에서 빼서 뒤집는다"를 V₊ + V₋ − clamp(V_g)로 읽었다 (V₋ = 0이면 V₊ − V_g).
"""
struct PushPullDrive <: Component
    input_scaling_V::Float64
    input_offset::Float64
    negative_rail_V::Float64
    positive_rail_V::Float64
end

function PushPullDrive(; input_scaling_V=1, input_offset=0, negative_rail_V=0, positive_rail_V=5)
    negative_V = finite_electrical_parameter(negative_rail_V, :negative_rail_V)
    positive_V = finite_electrical_parameter(positive_rail_V, :positive_rail_V)
    if negative_V >= positive_V
        throw(ArgumentError("negative_rail_V must be less than positive_rail_V"))
    end
    return PushPullDrive(finite_electrical_parameter(input_scaling_V, :input_scaling_V),
        finite_electrical_parameter(input_offset, :input_offset), negative_V, positive_V)
end

port_domains(::PushPullDrive) = (Electrical, Electrical)
component_internals(::PushPullDrive) = 1
component_inputs(::PushPullDrive) = 1

"""
    push_pull_source_voltage(drive, input_signal)

제어 전압원의 전압 V₊ + V₋ − clamp(k (X + c), V₋, V₊) [V]이다.
"""
function push_pull_source_voltage(drive::PushPullDrive, input_signal)
    gate_V = drive.input_scaling_V * (input_signal + drive.input_offset)
    limited_V = clamp(gate_V, drive.negative_rail_V, drive.positive_rail_V)
    return drive.positive_rail_V + drive.negative_rail_V - limited_V
end

@inline function evaluate!(residual, jacobian, component::PushPullDrive, view, point, mode)
    source_V = push_pull_source_voltage(component, input(point, view, 1))
    return evaluate_across_source!(residual, jacobian, view, point, source_V)
end

"""
    PushPullOutput(; input_scaling_V=1, input_offset=0, output_resistance_Ohm=25, propagation_delay_s=25e-9,
        diode_on_resistance_Ohm=5, diode_forward_voltage_V=0.6, diode_off_conductance_S=1e-8,
        negative_rail_V=0, positive_rail_V=5, initial_output_V=0)

Push-Pull Output (선형 출력)이다. 포트 J 하나 (전압은 전기 기준점에 대해)와 입력 X 하나.

    원천 s: v_s = V₊ + V₋ − clamp(k (X + c), V₋, V₊)   ([`PushPullDrive`](@ref))
    s → J: 출력 저항 R_out,   J → 기준: 용량 C_out = t_pd/R_out (t_pd > 0일 때, 시작 전압 v₀)
    보호 다이오드: J → V₊ 레일, V₋ 레일 → J (구분 선형 V_f, R_on, G_off)

가정: 다이오드 꺼짐 컨덕턴스는 Simscape 구분 선형 다이오드 기본값 1e-8 S로 둔다 (문서에 매개변수 없음).
"""
struct PushPullOutput <: CompositeComponent
    drive::PushPullDrive
    output_resistance_Ohm::Float64
    output_capacitance_F::Float64
    diode::PiecewiseLinearDiode
    initial_output_V::Float64
end

function PushPullOutput(; input_scaling_V=1, input_offset=0, output_resistance_Ohm=25, propagation_delay_s=25e-9,
        diode_on_resistance_Ohm=5, diode_forward_voltage_V=0.6, diode_off_conductance_S=1e-8, negative_rail_V=0,
        positive_rail_V=5, initial_output_V=0)
    drive = PushPullDrive(; input_scaling_V, input_offset, negative_rail_V, positive_rail_V)
    resistance_Ohm = positive_electrical_parameter(output_resistance_Ohm, :output_resistance_Ohm)
    delay_s = ee_nonnegative_parameter(propagation_delay_s, :propagation_delay_s)
    diode = PiecewiseLinearDiode(; forward_voltage_V=diode_forward_voltage_V,
        on_resistance_Ohm=positive_electrical_parameter(diode_on_resistance_Ohm, :diode_on_resistance_Ohm),
        off_conductance_S=diode_off_conductance_S)
    return PushPullOutput(drive, resistance_Ohm, delay_s / resistance_Ohm, diode,
        finite_electrical_parameter(initial_output_V, :initial_output_V))
end

composite_port_domains(::PushPullOutput) = (Electrical,)

function composite_parts(output::PushPullOutput)
    parts = Tuple{String, Component, Tuple}[]
    push!(parts, ("drive", output.drive, ("s", "g")))
    push!(parts, ("output_resistor", Resistor(; resistance_Ohm=output.output_resistance_Ohm), ("s", 1)))
    if output.output_capacitance_F > 0
        push!(parts, ("output_capacitor", Capacitor(; capacitance_F=output.output_capacitance_F,
            series_resistance_Ohm=0, initial_voltage_V=output.initial_output_V), (1, "g")))
    end
    push!(parts, ("positive_rail", DCVoltageSource(; voltage_V=output.drive.positive_rail_V), ("p", "g")))
    push!(parts, ("negative_rail", DCVoltageSource(; voltage_V=output.drive.negative_rail_V), ("n", "g")))
    push!(parts, ("upper_diode", output.diode, (1, "p")))
    push!(parts, ("lower_diode", output.diode, ("n", 1)))
    push!(parts, ("ground", ElectricalReference(), ("g",)))
    return parts
end
