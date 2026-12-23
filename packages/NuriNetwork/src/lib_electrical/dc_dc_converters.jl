# 작업 311d: Buck Converter, Boost Converter, Buck-Boost Converter.
#
# 식 출처는 MathWorks 문서 (buckconverter, boostconverter, buckboostconverter)다. 문서는 회로 그림을 이미지로만 보여 준다.
# 그래서 연결은 교과서의 표준 회로로 둔다 (1−와 2−는 같은 마디, docs/tasks/311d-dc-dc-converters.md).
# 스위칭 소자는 `SwitchingDevice`, 다이오드는 `PiecewiseLinearDiode` (동특성 없음), 필터는 `Inductor`·`Capacitor`다.

const EE_CONVERTER_DEVICES = (:ideal, :mosfet, :igbt, :gto, :thyristor)

"""
    DCDCConverter

Buck·Boost·Buck-Boost Converter의 공통 합성 부품이다. 포트는 (1+, 1−, 2+, 2−)이고 입력은 게이트 신호 [V]다
(비동기형 1개, 동기형 2개, 4스위치형 4개). `BuckConverter`, `BoostConverter`, `BuckBoostConverter`로 만든다.
"""
struct DCDCConverter <: CompositeComponent
    topology::Symbol
    modeling::Symbol
    parts::Vector{Tuple{String, Component, Tuple}}
end

# 3상 브리지 (311f)는 포트 (a, b, c, +, −) 5개, 3준위 변환기 (311g)는 (a, b, c, +, 0, −) 6개, 나머지는
# (1+, 1−, 2+, 2−) 4개다.
function composite_port_domains(converter::DCDCConverter)
    if converter.topology === :three_level_converter
        return ntuple(_ -> Electrical, 6)
    end
    if converter.topology === :converter_three_phase || converter.topology === :rectifier_three_phase
        return (Electrical, Electrical, Electrical, Electrical, Electrical)
    end
    return (Electrical, Electrical, Electrical, Electrical)
end
composite_parts(converter::DCDCConverter) = converter.parts

# 스위칭 소자 하나를 만든다. GTO·사이리스터는 켜는 문턱으로 Vgt를 쓴다.
function ee_converter_device(settings)
    kind = settings.switching_device
    if kind === :ideal || kind === :mosfet
        return SwitchingDevice(; kind=:switch, on_resistance_Ohm=settings.on_resistance_Ohm,
            off_conductance_S=settings.off_conductance_S, threshold_V=settings.threshold_V)
    elseif kind === :igbt
        return SwitchingDevice(; kind=:igbt, on_resistance_Ohm=settings.on_resistance_Ohm,
            off_conductance_S=settings.off_conductance_S, threshold_V=settings.threshold_V,
            forward_voltage_V=settings.forward_voltage_V)
    end
    return SwitchingDevice(; kind=kind === :gto ? :gto : :thyristor, on_resistance_Ohm=settings.on_resistance_Ohm,
        off_conductance_S=settings.off_conductance_S, threshold_V=settings.gate_trigger_voltage_V,
        turn_off_threshold_V=settings.gate_turn_off_voltage_V, forward_voltage_V=settings.forward_voltage_V,
        holding_current_A=settings.holding_current_A)
end

# 스위치 이름 name을 (+, −) 마디에 넣는다. 다이오드 (애노드 −, 캐소드 +)와 RC 스너버는 선택이다.
function push_converter_switch!(parts, settings, name, positive, negative, with_diode)
    push!(parts, (name, ee_converter_device(settings), (positive, negative)))
    if with_diode
        push!(parts, ("$(name)_diode", settings.diode, (negative, positive)))
    end
    if settings.snubber === :rc
        push!(parts, ("$(name)_snubber", Capacitor(; capacitance_F=settings.snubber_capacitance_F,
            series_resistance_Ohm=settings.snubber_resistance_Ohm), (positive, negative)))
    end
    return parts
end

function converter_filter(settings)
    inductor = Inductor(; inductance_H=settings.inductance_H, series_resistance_Ohm=settings.inductor_resistance_Ohm,
        parallel_conductance_S=0, initial_current_A=settings.initial_inductor_current_A)
    capacitor = Capacitor(; capacitance_F=settings.capacitance_F, series_resistance_Ohm=settings.capacitor_esr_Ohm,
        initial_voltage_V=settings.initial_capacitor_voltage_V)
    return inductor, capacitor
end

function check_converter_settings(settings)
    if settings.switching_device ∉ EE_CONVERTER_DEVICES
        throw(ArgumentError("switching_device must be :ideal, :mosfet, :igbt, :gto or :thyristor"))
    end
    if settings.snubber ∉ (:none, :rc)
        throw(ArgumentError("snubber must be :none or :rc"))
    end
    ee_positive_parameter(settings.on_resistance_Ohm, :on_resistance_Ohm)
    ee_nonnegative_parameter(settings.off_conductance_S, :off_conductance_S)
    if settings.off_conductance_S * settings.on_resistance_Ohm >= 1
        throw(ArgumentError("off_conductance_S must be less than 1/on_resistance_Ohm"))
    end
    ee_positive_parameter(settings.inductance_H, :inductance_H)
    ee_nonnegative_parameter(settings.inductor_resistance_Ohm, :inductor_resistance_Ohm)
    ee_positive_parameter(settings.capacitance_F, :capacitance_F)
    ee_nonnegative_parameter(settings.capacitor_esr_Ohm, :capacitor_esr_Ohm)
    finite_electrical_parameter(settings.initial_inductor_current_A, :initial_inductor_current_A)
    finite_electrical_parameter(settings.initial_capacitor_voltage_V, :initial_capacitor_voltage_V)
    return settings
end

function converter_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V,
                            gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
                            diode_on_resistance_Ohm, diode_off_conductance_S, inductance_H, inductor_resistance_Ohm,
                            capacitance_F, capacitor_esr_Ohm, snubber, snubber_resistance_Ohm, snubber_capacitance_F,
                            initial_inductor_current_A, initial_capacitor_voltage_V)
    diode = PiecewiseLinearDiode(; forward_voltage_V=diode_forward_voltage_V, on_resistance_Ohm=diode_on_resistance_Ohm,
        off_conductance_S=diode_off_conductance_S)
    settings = (; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V,
        gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode, inductance_H, inductor_resistance_Ohm,
        capacitance_F, capacitor_esr_Ohm, snubber, snubber_resistance_Ohm, snubber_capacitance_F,
        initial_inductor_current_A, initial_capacitor_voltage_V)
    return check_converter_settings(settings)
end

"""
    BuckConverter(; modeling=:nonsynchronous, switching_device=:ideal, on_resistance_Ohm=1e-3, off_conductance_S=1e-5,
                  threshold_V=6, forward_voltage_V=0.8, gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1,
                  holding_current_A=1, protection_diode=true, diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
                  diode_off_conductance_S=1e-5, inductance_H=1e-6, inductor_resistance_Ohm=0, capacitance_F=1e-7,
                  capacitor_esr_Ohm=1e-6, snubber=:none, snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7,
                  initial_inductor_current_A=0, initial_capacitor_voltage_V=0)

Buck Converter다. 포트 (1+, 1−, 2+, 2−), 1−와 2−는 같은 마디다.
- `:nonsynchronous`: 스위치 1+ → a, 환류 다이오드 (애노드 1−, 캐소드 a), L a → 2+, C 2+ → 2−. 입력 게이트 1개.
- `:synchronous`: 위 스위치 S1 1+ → a, 아래 스위치 S2 a → 1−. 입력 (S1, S2) 게이트.
`protection_diode`면 모든 스위치에 역병렬 다이오드를 붙인다 (Simscape 단자 측정으로 비동기형에도 있음을 확인).
스위칭 소자는 `:ideal`·`:mosfet` (G > V_th), `:igbt`, `:gto`, `:thyristor` (켜는 문턱 V_gt)다 (`SwitchingDevice`).
"""
function BuckConverter(; modeling=:nonsynchronous, protection_diode=true, switching_device=:ideal,
                       on_resistance_Ohm=1e-3, off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8,
                       gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1, holding_current_A=1,
                       diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5,
                       inductance_H=1e-6, inductor_resistance_Ohm=0, capacitance_F=1e-7, capacitor_esr_Ohm=1e-6,
                       snubber=:none, snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7,
                       initial_inductor_current_A=0, initial_capacitor_voltage_V=0)
    settings = converter_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, inductance_H, inductor_resistance_Ohm, capacitance_F,
        capacitor_esr_Ohm, snubber, snubber_resistance_Ohm, snubber_capacitance_F, initial_inductor_current_A,
        initial_capacitor_voltage_V)
    inductor, capacitor = converter_filter(settings)
    parts = Tuple{String, Component, Tuple}[]
    if modeling === :nonsynchronous
        push_converter_switch!(parts, settings, "switch", 1, "a", protection_diode)
        push!(parts, ("diode", settings.diode, (2, "a")))
    elseif modeling === :synchronous
        push_converter_switch!(parts, settings, "switch_1", 1, "a", protection_diode)
        push_converter_switch!(parts, settings, "switch_2", "a", 2, protection_diode)
    else
        throw(ArgumentError("modeling must be :nonsynchronous or :synchronous"))
    end
    push!(parts, ("inductor", inductor, ("a", 3)))
    push!(parts, ("capacitor", capacitor, (3, 4)))
    push!(parts, ("common", ElectricalShort(), (2, 4)))
    return DCDCConverter(:buck, modeling, parts)
end

"""
    BoostConverter(; modeling=:nonsynchronous, kwargs...)

Boost Converter다. 포트 (1+, 1−, 2+, 2−), 1−와 2−는 같은 마디다. 키워드는 `BuckConverter`와 같다.
- `:nonsynchronous`: L 1+ → a, 스위치 a → 1−, 다이오드 (애노드 a, 캐소드 2+), C 2+ → 2−. 입력 게이트 1개.
- `:synchronous`: 아래 스위치 S1 a → 1−, 위 스위치 S2 2+ → a. 입력 (S1, S2) 게이트.
"""
function BoostConverter(; modeling=:nonsynchronous, protection_diode=true, switching_device=:ideal,
                        on_resistance_Ohm=1e-3, off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8,
                        gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1, holding_current_A=1,
                        diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5,
                        inductance_H=1e-6, inductor_resistance_Ohm=0, capacitance_F=1e-7, capacitor_esr_Ohm=1e-6,
                        snubber=:none, snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7,
                        initial_inductor_current_A=0, initial_capacitor_voltage_V=0)
    settings = converter_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, inductance_H, inductor_resistance_Ohm, capacitance_F,
        capacitor_esr_Ohm, snubber, snubber_resistance_Ohm, snubber_capacitance_F, initial_inductor_current_A,
        initial_capacitor_voltage_V)
    inductor, capacitor = converter_filter(settings)
    parts = Tuple{String, Component, Tuple}[("inductor", inductor, (1, "a"))]
    if modeling === :nonsynchronous
        push_converter_switch!(parts, settings, "switch", "a", 2, protection_diode)
        push!(parts, ("diode", settings.diode, ("a", 3)))
    elseif modeling === :synchronous
        push_converter_switch!(parts, settings, "switch_1", "a", 2, protection_diode)
        push_converter_switch!(parts, settings, "switch_2", 3, "a", protection_diode)
    else
        throw(ArgumentError("modeling must be :nonsynchronous or :synchronous"))
    end
    push!(parts, ("capacitor", capacitor, (3, 4)))
    push!(parts, ("common", ElectricalShort(), (2, 4)))
    return DCDCConverter(:boost, modeling, parts)
end

"""
    BuckBoostConverter(; modeling=:inverting, kwargs...)

Buck-Boost Converter다. 포트 (1+, 1−, 2+, 2−), 1−와 2−는 같은 마디다. 키워드는 `BuckConverter`와 같다.
- `:inverting`: 스위치 1+ → a, L a → 1−, 다이오드 (애노드 2+, 캐소드 a), C 2+ → 2−. 출력 전압 v(2+) − v(2−)는 음수다.
- `:four_switch`: S1 1+ → a, S2 a → 1−, L a → b, S3 b → 1−, S4 2+ → b. 입력 (S1, S2, S3, S4) 게이트, 출력은 양수다.
"""
function BuckBoostConverter(; modeling=:inverting, protection_diode=true, switching_device=:ideal,
                            on_resistance_Ohm=1e-3, off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8,
                            gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1, holding_current_A=1,
                            diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5,
                            inductance_H=1e-6, inductor_resistance_Ohm=0, capacitance_F=1e-7, capacitor_esr_Ohm=1e-6,
                            snubber=:none, snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7,
                            initial_inductor_current_A=0, initial_capacitor_voltage_V=0)
    settings = converter_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, inductance_H, inductor_resistance_Ohm, capacitance_F,
        capacitor_esr_Ohm, snubber, snubber_resistance_Ohm, snubber_capacitance_F, initial_inductor_current_A,
        initial_capacitor_voltage_V)
    inductor, capacitor = converter_filter(settings)
    parts = Tuple{String, Component, Tuple}[]
    if modeling === :inverting
        push_converter_switch!(parts, settings, "switch", 1, "a", protection_diode)
        push!(parts, ("inductor", inductor, ("a", 2)))
        push!(parts, ("diode", settings.diode, (3, "a")))
    elseif modeling === :four_switch
        push_converter_switch!(parts, settings, "switch_1", 1, "a", protection_diode)
        push_converter_switch!(parts, settings, "switch_2", "a", 2, protection_diode)
        push_converter_switch!(parts, settings, "switch_3", "b", 2, protection_diode)
        push_converter_switch!(parts, settings, "switch_4", 3, "b", protection_diode)
        push!(parts, ("inductor", inductor, ("a", "b")))
    else
        throw(ArgumentError("modeling must be :inverting or :four_switch"))
    end
    push!(parts, ("capacitor", capacitor, (3, 4)))
    push!(parts, ("common", ElectricalShort(), (2, 4)))
    return DCDCConverter(:buck_boost, modeling, parts)
end
