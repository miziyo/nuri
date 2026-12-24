# 전기 스위치와 입력으로 저항이 바뀌는 소자의 모드를 조립한다.

function positive_electrical_parameter(value, name)
    parameter = finite_electrical_parameter(value, name)
    if parameter <= 0
        throw(ArgumentError("$name must be positive"))
    end
    return parameter
end

"""
    ElectricalSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)

포트 순서는 (+, −)다. 전압 v = e₊ − e₋ [V]와 + 포트로 들어가는 전류 i [A]를 쓴다.
무차원 입력 v_T가 문턱보다 크면 모드 1로 닫혀 i = v/R_closed가 된다 (R_closed [Ω]).
문턱 이하에서는 모드 0으로 열려 i = G_open v가 된다 (G_open [S]).
초기 모드는 0이다. 감시 함수는 모드 0에서 v_T − threshold, 모드 1에서 threshold − v_T다 (`threshold_guard`).
"""
struct ElectricalSwitch <: Component
    closed_resistance_Ohm::Float64
    open_conductance_S::Float64
    threshold::Float64

    function ElectricalSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)
        closed_resistance_Ohm = positive_electrical_parameter(closed_resistance_Ohm, :closed_resistance_Ohm)
        open_conductance_S = positive_electrical_parameter(open_conductance_S, :open_conductance_S)
        threshold = finite_electrical_parameter(threshold, :threshold)
        return new(closed_resistance_Ohm, open_conductance_S, threshold)
    end
end

port_domains(::ElectricalSwitch) = (Electrical, Electrical)
component_inputs(::ElectricalSwitch) = 1
component_guards(::ElectricalSwitch) = 1
guard_directions(::ElectricalSwitch) = (1,)
crosses_from_rest(::ElectricalSwitch) = true
next_mode(::ElectricalSwitch, mode, guard) = 1 - mode

function settled_mode(component::ElectricalSwitch, view, point, mode)
    return input(point, view, 1) > component.threshold ? 1 : 0
end

@inline function guards!(values, component::ElectricalSwitch, view, point, mode)
    values[view.guards[1]] = threshold_guard(input(point, view, 1) - component.threshold, mode == 1)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ElectricalSwitch, view, point, mode)
    # 모드 안에서는 일정한 컨덕턴스로 전류와 그 편미분을 조립한다.
    conductance_S = mode == 1 ? 1 / component.closed_resistance_Ohm : component.open_conductance_S
    return evaluate_dissipator!(residual, jacobian, view, point, conductance_S)
end

"""
    VariableResistor(; minimum_resistance_Ohm=0)

포트 순서는 (+, −)다. 전압 v = e₊ − e₋ [V]와 + 포트로 들어가는 전류 i [A]에
대해 v − R_eff i = 0을 푼다. 저항 입력 R [Ω]이 최소 저항 R_min [Ω]보다 크면
모드 1에서 R_eff = R, 그 밖에는 모드 0에서 R_eff = R_min이다.
R_eff = 0에서도 이 식을 쓰도록 i를 내부 미지수로 둔다.
초기 모드는 1이고 감시 함수 g = R − R_min은 양쪽 방향의 교차를 검출한다.
"""
struct VariableResistor <: Component
    minimum_resistance_Ohm::Float64

    function VariableResistor(; minimum_resistance_Ohm=0)
        minimum_resistance_Ohm = finite_electrical_parameter(minimum_resistance_Ohm, :minimum_resistance_Ohm)
        if minimum_resistance_Ohm < 0
            throw(ArgumentError("minimum_resistance_Ohm must be nonnegative"))
        end
        return new(minimum_resistance_Ohm)
    end
end

port_domains(::VariableResistor) = (Electrical, Electrical)
component_internals(::VariableResistor) = 1
component_inputs(::VariableResistor) = 1
component_guards(::VariableResistor) = 1
guard_directions(::VariableResistor) = (0,)
initial_mode(::VariableResistor) = 1
next_mode(::VariableResistor, mode, guard) = 1 - mode
is_linear(::VariableResistor) = false

function settled_mode(component::VariableResistor, view, point, mode)
    return input(point, view, 1) > component.minimum_resistance_Ohm ? 1 : 0
end

@inline function guards!(values, component::VariableResistor, view, point, mode)
    values[view.guards[1]] = input(point, view, 1) - component.minimum_resistance_Ohm
    return nothing
end

@inline function evaluate!(residual, jacobian, component::VariableResistor, view, point, mode)
    resistance_Ohm = mode == 1 ? input(point, view, 1) : component.minimum_resistance_Ohm
    stamp_resistive_equation!(residual, jacobian, view, point, resistance_Ohm)
    return nothing
end

# 첫 두 포트와 첫 내부 전류로 v − R i 및 ∂F/∂z를 조립한다.
@inline function stamp_resistive_equation!(residual, jacobian, view, point, resistance_Ohm)
    voltage_drop_V = resistance_Ohm * internal(point, view, 1)
    evaluate_across_source!(residual, jacobian, view, point, voltage_drop_V)
    current_index = view.internals[1]
    add_jacobian!(jacobian, current_index, current_index, -resistance_Ohm)
    return nothing
end
