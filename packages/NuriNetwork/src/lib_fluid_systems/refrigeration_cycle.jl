# 513a 냉방 정격 운전점. 두 열 포트는 외부 유체 망의 응축기와 증발기를 대신한다.
"""
    SystemLevelRefrigerationCycle2P(; cooling_W, cooling_cop, condenser_Pa, evaporator_Pa,
        mechanical_efficiency=0.95, subcooling_K=5, superheat_K=10, fluid=TwoPhaseFluid())

정격 냉동사이클의 열부하다. 밸브에서 h₄=h₃, 냉매 유량은 ṁ=Qe/(h₁−h₄),
축동력은 P=Qe/COP, 방열량은 Qc=Qe+ηm P다. 열 포트 순서는 응축기·증발기다.
출력은 정격 Qc, Qe, P [W], ṁ [kg/s]다. 외부 유체의 과도 거동은 포함하지 않는다.
"""
struct SystemLevelRefrigerationCycle2P <: Component
    condenser_W::Float64
    evaporator_W::Float64
    shaft_W::Float64
    mass_flow_kg_s::Float64
    enthalpies_J_kg::NTuple{4,Float64}
    isentropic_efficiency::Float64
    mechanical_efficiency::Float64
end

function cycle_enthalpy(fluid, pressure_Pa, energy_J_kg)
    if !isfinite(energy_J_kg) || energy_J_kg < fluid.minimum_internal_energy_J_kg ||
            energy_J_kg > fluid.maximum_internal_energy_J_kg
        throw(ArgumentError("refrigerant energy lies outside the property table"))
    end
    return energy_J_kg + pressure_Pa * two_phase_state_volume(fluid, energy_J_kg, pressure_Pa)
end

function SystemLevelRefrigerationCycle2P(; cooling_W, cooling_cop, condenser_Pa, evaporator_Pa,
        mechanical_efficiency=0.95, subcooling_K=5, superheat_K=10, fluid=TwoPhaseFluid())
    cooling = positive_liquid_parameter(cooling_W, :cooling_W)
    cop = positive_liquid_parameter(cooling_cop, :cooling_cop)
    mechanical = turbine_efficiency(mechanical_efficiency, :mechanical_efficiency)
    high = positive_liquid_parameter(condenser_Pa, :condenser_Pa)
    low = positive_liquid_parameter(evaporator_Pa, :evaporator_Pa)
    subcooling = positive_liquid_parameter(subcooling_K, :subcooling_K)
    superheat = positive_liquid_parameter(superheat_K, :superheat_K)
    if low >= high || low < fluid.minimum_pressure_Pa || high > fluid.maximum_pressure_Pa ||
            high >= fluid.critical_pressure_Pa
        throw(ArgumentError("expected subcritical condenser pressure above evaporator pressure within the table"))
    end

    # 물성표의 저압 포화 증기와 고압 포화 액체에서 각각 과열·과냉만큼 이동한다.
    vapor = two_phase_initial_energy(fluid, low, :temperature, superheat; subcool_superheat=1)
    liquid = two_phase_initial_energy(fluid, high, :temperature, subcooling; subcool_superheat=-1)
    suction = cycle_enthalpy(fluid, low, vapor)
    condensed = cycle_enthalpy(fluid, high, liquid)
    expanded = condensed
    capacity = suction - expanded
    if capacity <= 0
        throw(ArgumentError("nonpositive refrigerating effect"))
    end

    # 냉방 COP의 분모는 축동력이다. 기계 손실은 응축기 방열량에 포함하지 않는다.
    flow = cooling / capacity
    shaft = cooling / cop
    condenser = cooling + mechanical * shaft
    discharge = suction + mechanical * capacity / cop
    if !all(isfinite, (flow, shaft, condenser, discharge)) || min(flow, shaft) <= 0
        throw(ArgumentError("unrepresentable refrigeration rating"))
    end
    if discharge > cycle_enthalpy(fluid, high, fluid.maximum_internal_energy_J_kg)
        throw(ArgumentError("compressor discharge lies outside the property table"))
    end

    # 등엔트로피 압축의 최소 일과 비교하여 실현 불가능한 COP를 거부한다.
    entropy = two_phase_state_entropy(fluid, vapor, low)
    ideal = compressor_nominal_root(energy -> two_phase_state_entropy(fluid, energy, high) - entropy,
        fluid.minimum_internal_energy_J_kg, fluid.maximum_internal_energy_J_kg)
    minimum_work = cycle_enthalpy(fluid, high, ideal) - suction
    efficiency = turbine_efficiency(minimum_work / (discharge - suction), :isentropic_efficiency)
    return SystemLevelRefrigerationCycle2P(condenser, cooling, shaft, flow,
        (suction, discharge, condensed, expanded), efficiency, mechanical)
end

port_domains(::SystemLevelRefrigerationCycle2P) = (Thermal, Thermal)
component_outputs(::SystemLevelRefrigerationCycle2P) = 4

function evaluate!(residual, jacobian, cycle::SystemLevelRefrigerationCycle2P, view, point, mode)
    # 열유량은 부품으로 들어오는 방향이 양이다. 정격 열량은 절점 온도와 독립이다.
    add_flow!(residual, view, 1, -cycle.condenser_W)
    add_flow!(residual, view, 2, cycle.evaporator_W)
    return nothing
end

function component_outputs!(outputs, cycle::SystemLevelRefrigerationCycle2P, view, point, mode)
    outputs[view.outputs[1]] = cycle.condenser_W
    outputs[view.outputs[2]] = cycle.evaporator_W
    outputs[view.outputs[3]] = cycle.shaft_W
    outputs[view.outputs[4]] = cycle.mass_flow_kg_s
    return nothing
end

register_network_component!("system_level_refrigeration_cycle_2p", SystemLevelRefrigerationCycle2P,
    (Q_evap_nominal=:cooling_W, COP_nominal=:cooling_cop, comp_eta_m=:mechanical_efficiency,
        p_cond_nominal=:condenser_Pa, p_evap_nominal=:evaporator_Pa,
        delta_T_sub_nominal=:subcooling_K, delta_T_sup_nominal=:superheat_K))
