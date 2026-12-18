# 작업 320c: Simscape Battery HIL (Active Interface, Passive Interface, Passive Balancing Interface).
#
# 식 출처: PC의 batt_lib 원본을 제 말로 옮긴 수학 명세 (원본 코드는 저장소에 넣지 않는다).
# i는 p → 블록 → n 방향이 양 (i > 0이면 p에 이은 전지 방전)이다. 상태는 없다.

"""
    BatteryHILInterface(; active=true, csc_resistance_Ohm=1e-6, current_port=true, soc_port=false,
                        thermal_port=false)

Simscape Battery Active Interface (`active=true`)와 Passive Interface (`active=false`)다.
포트 (p, n[, H]). 입력 [V_csc,charge (능동만), I_csc,discharge, (SOC_in)].
출력 능동 [V_bat, I_csc, IsCharging, (SOC_out), (T)], 수동 [V_bat, (I_csc), (SOC_out), (T)].

    V_bat = v_p − v_n,   I_csc = i,   SOC_out = SOC_in,   T = T_H (열 흐름 0, 재기만)
    수동: i = I_csc,discharge
    능동: V_csc,charge < V_bat이면 IsCharging = 0, i = I_csc,discharge,
          아니면 IsCharging = 1, V_csc,charge = V_bat − i R_csc  (i = (V_bat − V_csc)/R_csc ≤ 0)

능동 조건은 양방향 감시 함수 V_bat − V_csc,charge의 모드 (1 방전, 0 충전)로 둔다.
"""
struct BatteryHILInterface <: Component
    active::Bool
    csc_resistance_Ohm::Float64
    current_port::Bool
    soc_port::Bool
    thermal_port::Bool

    function BatteryHILInterface(; active=true, csc_resistance_Ohm=1e-6, current_port=true, soc_port=false,
                                 thermal_port=false)
        resistance_Ohm = ee_positive_parameter(csc_resistance_Ohm, :csc_resistance_Ohm)
        # 능동 블록은 I_csc 출력을 늘 가진다.
        return new(active, resistance_Ohm, active || current_port, soc_port, thermal_port)
    end
end

function port_domains(component::BatteryHILInterface)
    if component.thermal_port
        return (Electrical, Electrical, Thermal)
    end
    return (Electrical, Electrical)
end
component_internals(::BatteryHILInterface) = 1
component_inputs(component::BatteryHILInterface) = Int(component.active) + 1 + Int(component.soc_port)
function component_outputs(component::BatteryHILInterface)
    return 1 + Int(component.current_port) + Int(component.active) + Int(component.soc_port) +
        Int(component.thermal_port)
end
component_guards(component::BatteryHILInterface) = Int(component.active)
guard_directions(component::BatteryHILInterface) = component.active ? (0,) : ()
is_linear(::BatteryHILInterface) = false

# 입력 번호: 능동은 (V_csc, I_csc, SOC), 수동은 (I_csc, SOC).
hil_discharge_input(component::BatteryHILInterface) = component.active ? 2 : 1

function settled_mode(component::BatteryHILInterface, view, point, mode)
    return input(point, view, 1) < across_difference(point, view) ? 1 : 0
end

@inline function guards!(values, component::BatteryHILInterface, view, point, mode)
    if component.active
        values[view.guards[1]] = across_difference(point, view) - input(point, view, 1)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::BatteryHILInterface, view, point, mode)
    current_A = internal(point, view, 1)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    if component.active && mode == 0
        # 충전: V_csc = V_bat − i R_csc.
        add_equation!(residual, view, 1, across_difference(point, view) - current_A * component.csc_resistance_Ohm -
            input(point, view, 1))
        stamp_across_difference!(jacobian, view, 1, 1, 2)
        add_jacobian!(jacobian, view.internals[1], view.internals[1], -component.csc_resistance_Ohm)
    else
        add_equation!(residual, view, 1, current_A - input(point, view, hil_discharge_input(component)))
        add_jacobian!(jacobian, view.internals[1], view.internals[1], 1.0)
    end
    return nothing
end

@inline function component_outputs!(y, component::BatteryHILInterface, view, point, mode)
    index = 1
    y[view.outputs[index]] = across_difference(point, view)
    if component.current_port
        index += 1
        y[view.outputs[index]] = internal(point, view, 1)
    end
    if component.active
        index += 1
        y[view.outputs[index]] = mode == 0 ? 1.0 : 0.0
    end
    if component.soc_port
        index += 1
        y[view.outputs[index]] = input(point, view, hil_discharge_input(component) + 1)
    end
    if component.thermal_port
        index += 1
        y[view.outputs[index]] = across(point, view, 3)
    end
    return nothing
end

"""
    BatteryPassiveBalancingInterface(; circuit_count=1)

Simscape Battery Passive Balancing Interface다. 포트 (PB₁…PB_m, NB₁…NB_m), 입력 i₁…i_m, 출력 v₁…v_m.
회로 k는 PB_k → 블록 → NB_k로 i_k = 입력 k인 이상 전류원이고, 출력 v_k = v(PB_k) − v(NB_k)다.
"""
struct BatteryPassiveBalancingInterface <: Component
    circuit_count::Int

    function BatteryPassiveBalancingInterface(; circuit_count=1)
        if circuit_count < 1 || circuit_count != round(circuit_count)
            throw(ArgumentError("circuit_count must be a positive integer"))
        end
        return new(Int(circuit_count))
    end
end

port_domains(component::BatteryPassiveBalancingInterface) = ntuple(_ -> Electrical, 2 * component.circuit_count)
component_inputs(component::BatteryPassiveBalancingInterface) = component.circuit_count
component_outputs(component::BatteryPassiveBalancingInterface) = component.circuit_count

@inline function evaluate!(residual, jacobian, component::BatteryPassiveBalancingInterface, view, point, mode)
    for k in 1:component.circuit_count
        current_A = input(point, view, k)
        add_flow!(residual, view, k, current_A)
        add_flow!(residual, view, component.circuit_count + k, -current_A)
    end
    return nothing
end

@inline function component_outputs!(y, component::BatteryPassiveBalancingInterface, view, point, mode)
    for k in 1:component.circuit_count
        y[view.outputs[k]] = across(point, view, k) - across(point, view, component.circuit_count + k)
    end
    return nothing
end

"""
    BatteryActiveInterface(; csc_resistance_Ohm=1e-6, soc_port=false, thermal_port=false)

Simscape Battery Active Interface다 (`BatteryHILInterface(; active=true)`).
"""
function BatteryActiveInterface(; csc_resistance_Ohm=1e-6, soc_port=false, thermal_port=false)
    return BatteryHILInterface(; active=true, csc_resistance_Ohm, soc_port, thermal_port)
end

"""
    BatteryPassiveInterface(; current_port=true, soc_port=false, thermal_port=false)

Simscape Battery Passive Interface다 (`BatteryHILInterface(; active=false)`, i = I_csc,discharge).
"""
function BatteryPassiveInterface(; current_port=true, soc_port=false, thermal_port=false)
    return BatteryHILInterface(; active=false, current_port, soc_port, thermal_port)
end
