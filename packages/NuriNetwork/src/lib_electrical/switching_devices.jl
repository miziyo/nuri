# 이상 스위칭 반도체 (Ideal Semiconductor Switch, MOSFET·IGBT (Ideal, Switching), GTO, Thyristor)를 조립한다.

"""
    SwitchingDevice(; kind=:switch, on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=0.5,
                    forward_voltage_V=0, turn_off_threshold_V=0, holding_current_A=0)

포트 (+, −)이고 입력은 게이트 신호 G [V]다. 모드 1 (켜짐)에서 i = (v − V_f)/R_on, 모드 0 (꺼짐)에서
i = G_off v [A]다 (v = e₊ − e₋). 켜짐과 꺼짐 조건은 kind가 정한다.

- `:switch` (Ideal Semiconductor Switch, MOSFET (Ideal, Switching)): G > V_th이면 켜짐. V_f = 0.
- `:igbt` (IGBT (Ideal, Switching)): 꺼짐에서 G > V_th이고 v > V_f이면 켜짐. 켜짐에서 G ≤ V_th이거나 i ≤ 0이면 꺼짐.
- `:gto` (GTO): 꺼짐에서 G > V_th이고 v > V_f이면 켜짐. 켜짐에서 G < V_off이거나 i < I_hold이면 꺼짐.
- `:thyristor` (Thyristor (Piecewise Linear)): 꺼짐에서 G > V_th이고 v > V_f이면 켜짐. 켜짐에서 i < I_hold이면 꺼짐.

켜짐 상태의 사이리스터와 GTO는 G > V_th인 동안 i > 0이면 켜짐을 유지한다 (게이트가 없을 때만 I_hold가 필요하다).
감시 함수는 하나다: 전환 요구 g (`switching_demand`)가 0을 위로 지나면 모드를 바꾼다.
"""
struct SwitchingDevice <: Component
    kind::Symbol
    on_resistance_Ohm::Float64
    off_conductance_S::Float64
    threshold_V::Float64
    forward_voltage_V::Float64
    turn_off_threshold_V::Float64
    holding_current_A::Float64

    function SwitchingDevice(; kind=:switch, on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=0.5,
                             forward_voltage_V=0, turn_off_threshold_V=0, holding_current_A=0)
        if kind ∉ (:switch, :igbt, :gto, :thyristor)
            throw(ArgumentError("kind must be :switch, :igbt, :gto or :thyristor"))
        end
        on_resistance_Ohm = positive_electrical_parameter(on_resistance_Ohm, :on_resistance_Ohm)
        off_conductance_S = ee_nonnegative_parameter(off_conductance_S, :off_conductance_S)
        threshold_V = finite_electrical_parameter(threshold_V, :threshold_V)
        forward_voltage_V = ee_nonnegative_parameter(forward_voltage_V, :forward_voltage_V)
        turn_off_threshold_V = finite_electrical_parameter(turn_off_threshold_V, :turn_off_threshold_V)
        holding_current_A = ee_nonnegative_parameter(holding_current_A, :holding_current_A)
        if kind === :switch && forward_voltage_V != 0
            throw(ArgumentError("forward_voltage_V must be 0 for kind :switch"))
        end
        return new(kind, on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V,
            turn_off_threshold_V, holding_current_A)
    end
end

port_domains(::SwitchingDevice) = (Electrical, Electrical)
component_inputs(::SwitchingDevice) = 1
component_guards(::SwitchingDevice) = 1
guard_directions(::SwitchingDevice) = (1,)
crosses_from_rest(::SwitchingDevice) = true
next_mode(::SwitchingDevice, mode, guard) = 1 - mode

# 켜짐 모드의 전류 i = (v − V_f)/R_on [A].
@inline function device_on_current_A(component::SwitchingDevice, voltage_V)
    return (voltage_V - component.forward_voltage_V) / component.on_resistance_Ohm
end

# 전환 요구 함수 g다. g > 0이면 지금 모드를 바꿔야 한다.
# 꺼짐: g = min(G − V_th, v − V_f) (:switch는 G − V_th). 켜짐: g = 꺼짐 조건들의 최댓값이다.
function switching_demand(component::SwitchingDevice, gate_V, voltage_V, mode)
    if component.kind === :switch
        return mode == 1 ? component.threshold_V - gate_V : gate_V - component.threshold_V
    end
    if mode == 0
        return min(gate_V - component.threshold_V, voltage_V - component.forward_voltage_V)
    end
    current_A = device_on_current_A(component, voltage_V)
    if component.kind === :igbt
        return max(component.threshold_V - gate_V, -current_A)
    end
    # 게이트 신호가 있으면 순방향 전류가 있는 동안 켜져 있다. 게이트가 없으면 유지 전류가 필요하다.
    latch_A = gate_V > component.threshold_V ? 0.0 : component.holding_current_A
    demand = latch_A - current_A
    if component.kind === :gto
        demand = max(demand, component.turn_off_threshold_V - gate_V)
    end
    return demand
end

@inline function guards!(values, component::SwitchingDevice, view, point, mode)
    values[view.guards[1]] = switching_demand(component, input(point, view, 1), across_difference(point, view), mode)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::SwitchingDevice, view, point, mode)
    if mode == 1
        on_conductance_S = 1 / component.on_resistance_Ohm
        offset_A = -component.forward_voltage_V * on_conductance_S
        return evaluate_dissipator!(residual, jacobian, view, point, on_conductance_S, offset_A)
    end
    return evaluate_dissipator!(residual, jacobian, view, point, component.off_conductance_S)
end

"""
    DeviceWithDiode(device; forward_voltage_V=0.8, on_resistance_Ohm=1e-3, off_conductance_S=1e-8)

스위칭 소자 (+, −)에 역병렬 다이오드 (애노드 −, 캐소드 +)를 붙인 합성 부품이다. 포트는 (+, −)이고 입력은 소자의 게이트다.
다이오드는 Foundation `PiecewiseLinearDiode`다 (Simscape의 내장 다이오드 "Protection diode with no dynamics").
"""
struct DeviceWithDiode <: CompositeComponent
    device::SwitchingDevice
    diode::PiecewiseLinearDiode
end

function DeviceWithDiode(device::SwitchingDevice; forward_voltage_V=0.8, on_resistance_Ohm=1e-3, off_conductance_S=1e-8)
    diode = PiecewiseLinearDiode(; forward_voltage_V, on_resistance_Ohm, off_conductance_S)
    return DeviceWithDiode(device, diode)
end

composite_port_domains(::DeviceWithDiode) = (Electrical, Electrical)

function composite_parts(composite::DeviceWithDiode)
    return [("switch", composite.device, (1, 2)), ("diode", composite.diode, (2, 1))]
end

"""
    HalfBridge(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=0.5, diode_forward_voltage_V=0.8,
               diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-8)

Half-Bridge (Ideal, Switching)다. 포트 (+, −, ~)이고 입력은 (위 게이트, 아래 게이트) [V]다.
위 스위치는 + → ~, 아래 스위치는 ~ → −이고 각각 역병렬 다이오드를 가진다 (`DeviceWithDiode`, kind `:switch`).
"""
struct HalfBridge <: CompositeComponent
    upper::DeviceWithDiode
    lower::DeviceWithDiode
end

function HalfBridge(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=0.5, diode_forward_voltage_V=0.8,
                    diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-8)
    device = SwitchingDevice(; kind=:switch, on_resistance_Ohm, off_conductance_S, threshold_V)
    leg = DeviceWithDiode(device; forward_voltage_V=diode_forward_voltage_V, on_resistance_Ohm=diode_on_resistance_Ohm,
        off_conductance_S=diode_off_conductance_S)
    return HalfBridge(leg, leg)
end

composite_port_domains(::HalfBridge) = (Electrical, Electrical, Electrical)

function composite_parts(composite::HalfBridge)
    upper = composite.upper
    lower = composite.lower
    return [("upper_switch", upper.device, (1, 3)), ("upper_diode", upper.diode, (3, 1)),
        ("lower_switch", lower.device, (3, 2)), ("lower_diode", lower.diode, (2, 3))]
end

"""
    IdealSemiconductorSwitch(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=0.5)

Ideal Semiconductor Switch다 (`SwitchingDevice`, kind `:switch`).
"""
function IdealSemiconductorSwitch(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=0.5)
    return SwitchingDevice(; kind=:switch, on_resistance_Ohm, off_conductance_S, threshold_V)
end

"""
    IdealMOSFET(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=6)

MOSFET (Ideal, Switching)다. 포트 (D, S), 입력 게이트 전압이다 (`SwitchingDevice`, kind `:switch`).
"""
function IdealMOSFET(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=6)
    return SwitchingDevice(; kind=:switch, on_resistance_Ohm, off_conductance_S, threshold_V)
end

"""
    IdealIGBT(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=6, forward_voltage_V=0.8)

IGBT (Ideal, Switching)다. 포트 (C, E), 입력 게이트 전압이다 (`SwitchingDevice`, kind `:igbt`).
"""
function IdealIGBT(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=6, forward_voltage_V=0.8)
    return SwitchingDevice(; kind=:igbt, on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V)
end

"""
    GTO(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=1, turn_off_threshold_V=-1,
        forward_voltage_V=0.8, holding_current_A=1)

GTO다. 포트 (A, K), 입력 게이트 전압이다 (`SwitchingDevice`, kind `:gto`).
"""
function GTO(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=1, turn_off_threshold_V=-1,
             forward_voltage_V=0.8, holding_current_A=1)
    return SwitchingDevice(; kind=:gto, on_resistance_Ohm, off_conductance_S, threshold_V, turn_off_threshold_V,
        forward_voltage_V, holding_current_A)
end

"""
    PiecewiseLinearThyristor(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=1,
                             forward_voltage_V=0.8, holding_current_A=1)

Thyristor (Piecewise Linear)다. 포트 (A, K), 입력 게이트 전압이다 (`SwitchingDevice`, kind `:thyristor`).
"""
function PiecewiseLinearThyristor(; on_resistance_Ohm=1e-3, off_conductance_S=1e-6, threshold_V=1,
                                  forward_voltage_V=0.8, holding_current_A=1)
    return SwitchingDevice(; kind=:thyristor, on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V,
        holding_current_A)
end
