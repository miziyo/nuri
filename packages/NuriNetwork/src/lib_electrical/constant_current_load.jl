# 작업 310n: Simscape Electrical Constant Current Load (Three-Phase) (Passive).
#
# 식 출처: MathWorks 문서 (www.mathworks.com/help/sps/ref/constantcurrentloadthreephase.html).

"""
    ConstantCurrentLoadThreePhase(; current_rms_A=1, minimum_line_voltage_V=10, fault_time_s=nothing,
                                  open_circuit_conductance_S=1e-4, neutral=:ground)

Simscape Electrical Constant Current Load (Three-Phase)다. 포트 (a, b, c), 중성점 없음.

    v_dc = (v_a + v_b + v_c)/3,   w_k = v_k − v_dc,   V = √(w_a² + w_b² + w_c²)   (평형이면 선간 실효값)
    R_eq = max(V, V_min)/(√3 I_rms),   i_k = v_k / R_eq

이다 (i_k는 상 k 포트로 들어가는 전류). V ≥ V_min이면 R_eq = (v_pk/√2)/I_rms (v_pk = √(2/3) V)라 상 실효
전류가 I_rms이고, V < V_min이면 R_eq = (V_min/√3)/I_rms로 고정된다. Y 결선의 중성점은 Simscape처럼 전기 접지다
(`neutral=:ground`, PC 측정 docs/problems/173 10번): 전류는 접지 기준 상 전압 v_k에 비례한다. `neutral=:floating`이면
예전처럼 떠 있는 중성점 (v_dc) 기준 i_k = w_k/R_eq다.
`fault_time_s`를 주면 그 시각부터 개방 고장으로 i_k = G_oc v_k (떠 있으면 G_oc w_k)다 (시간 고장). 행동 (전력) 고장은 없다.
"""
struct ConstantCurrentLoadThreePhase <: Component
    current_rms_A::Float64
    minimum_line_voltage_V::Float64
    has_fault::Bool
    fault_time_s::Float64
    open_circuit_conductance_S::Float64
    grounded_neutral::Bool
end

function ConstantCurrentLoadThreePhase(; current_rms_A=1, minimum_line_voltage_V=10, fault_time_s=nothing,
                                       open_circuit_conductance_S=1e-4, neutral=:ground)
    if neutral !== :ground && neutral !== :floating
        throw(ArgumentError("neutral must be :ground or :floating"))
    end
    has_fault = fault_time_s !== nothing
    fault_time = has_fault ? finite_electrical_parameter(fault_time_s, :fault_time_s) : Inf
    return ConstantCurrentLoadThreePhase(ee_positive_parameter(current_rms_A, :current_rms_A),
        ee_positive_parameter(minimum_line_voltage_V, :minimum_line_voltage_V), has_fault, fault_time,
        ee_positive_parameter(open_circuit_conductance_S, :open_circuit_conductance_S), neutral === :ground)
end

port_domains(::ConstantCurrentLoadThreePhase) = (Electrical, Electrical, Electrical)
is_linear(::ConstantCurrentLoadThreePhase) = false
component_guards(component::ConstantCurrentLoadThreePhase) = Int(component.has_fault)
guard_directions(component::ConstantCurrentLoadThreePhase) = component.has_fault ? (0,) : ()

# 모드 1은 개방 고장이다.
function settled_mode(component::ConstantCurrentLoadThreePhase, view, point, mode)
    return point.t >= component.fault_time_s ? 1 : 0
end

@inline function guards!(values, component::ConstantCurrentLoadThreePhase, view, point, mode)
    if component.has_fault
        values[view.guards[1]] = point.t - component.fault_time_s
    end
    return nothing
end

"""
    constant_current_load_conductance(component, line_voltage_V)

G = 1/R_eq = √3 I_rms / max(V, V_min) [S]를 돌려준다.
"""
function constant_current_load_conductance(component::ConstantCurrentLoadThreePhase, line_voltage_V)
    return sqrt(3) * component.current_rms_A / max(line_voltage_V, component.minimum_line_voltage_V)
end

@inline function evaluate!(residual, jacobian, component::ConstantCurrentLoadThreePhase, view, point, mode)
    average_V = (across(point, view, 1) + across(point, view, 2) + across(point, view, 3)) / 3
    deviations_V = (across(point, view, 1) - average_V, across(point, view, 2) - average_V,
        across(point, view, 3) - average_V)
    line_voltage_V = sqrt(deviations_V[1]^2 + deviations_V[2]^2 + deviations_V[3]^2)
    if mode == 1
        conductance_S = component.open_circuit_conductance_S
        constant_conductance = true
    else
        conductance_S = constant_current_load_conductance(component, line_voltage_V)
        constant_conductance = line_voltage_V < component.minimum_line_voltage_V
    end
    grounded = component.grounded_neutral
    for k in 1:3
        # 포트 k로 들어가는 전류 i_k = G u_k (u_k = 접지 기준 v_k, 떠 있는 중성점이면 w_k).
        driving_V = grounded ? across(point, view, k) : deviations_V[k]
        add_flow!(residual, view, k, conductance_S * driving_V)
        for j in 1:3
            # ∂i_k/∂v_j = G ∂u_k/∂v_j − G u_k w_j / V² (V ≥ V_min일 때 G가 V에 달린 항).
            derivative = conductance_S * ((k == j ? 1.0 : 0.0) - (grounded ? 0.0 : 1 / 3))
            if !constant_conductance
                derivative -= conductance_S * driving_V * deviations_V[j] / line_voltage_V^2
            end
            add_jacobian!(jacobian, port_node(view, k), port_node(view, j), derivative)
        end
    end
    return nothing
end
