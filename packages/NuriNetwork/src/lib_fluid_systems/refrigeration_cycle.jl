# 513a 냉방 정격 운전점. 두 열 포트는 외부 유체 망의 응축기와 증발기를 대신한다.
"""
    SystemLevelRefrigerationCycle2P(; cooling_W, cooling_cop, condenser_Pa, evaporator_Pa,
        mechanical_efficiency=0.95, subcooling_K=5, superheat_K=10, fluid=TwoPhaseFluid(),
        volumetric_efficiency=0.95, compressor_signals=false)

정격 냉동사이클의 열부하다. 밸브에서 h₄=h₃, 냉매 유량은 ṁ=Qe/(h₁−h₄),
축동력은 P=Qe/COP, 방열량은 Qc=Qe+ηm P다. 열 포트 순서는 응축기·증발기다.
출력은 정격 Qc, Qe, P [W], ṁ [kg/s]다. 외부 유체의 과도 거동은 포함하지 않는다.
`compressor_signals=true`이면 흡입·토출 압력 [Pa], 흡입 비엔탈피 [J/kg], 속도비로
순간 축동력 [W], 냉매 유량 [kg/s], 토출 비엔탈피 [J/kg], 체적 효율을 추가 출력한다.
"""
struct SystemLevelRefrigerationCycle2P <: Component
    condenser_W::Float64
    evaporator_W::Float64
    shaft_W::Float64
    mass_flow_kg_s::Float64
    enthalpies_J_kg::NTuple{4,Float64}
    isentropic_efficiency::Float64
    mechanical_efficiency::Float64
    fluid::TwoPhaseFluid
    suction_m3_kg::Float64
    discharge_m3_kg::Float64
    volumetric_efficiency::Float64
    compressor_signals::Bool
end

function cycle_enthalpy(fluid, pressure_Pa, energy_J_kg)
    if !isfinite(energy_J_kg) || energy_J_kg < fluid.minimum_internal_energy_J_kg ||
            energy_J_kg > fluid.maximum_internal_energy_J_kg
        throw(ArgumentError("refrigerant energy lies outside the property table"))
    end
    return energy_J_kg + pressure_Pa * two_phase_state_volume(fluid, energy_J_kg, pressure_Pa)
end

function SystemLevelRefrigerationCycle2P(; cooling_W, cooling_cop, condenser_Pa, evaporator_Pa,
        mechanical_efficiency=0.95, subcooling_K=5, superheat_K=10, fluid=TwoPhaseFluid(),
        volumetric_efficiency=0.95, compressor_signals=false)
    volumetric = turbine_efficiency(volumetric_efficiency, :volumetric_efficiency)
    signals = liquid_flag(compressor_signals, :compressor_signals)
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
    volume_in = two_phase_state_volume(fluid, vapor, low)
    outlet_energy = two_phase_initial_energy(fluid, high, :enthalpy, discharge)
    volume_out = two_phase_state_volume(fluid, outlet_energy, high)
    return SystemLevelRefrigerationCycle2P(condenser, cooling, shaft, flow,
        (suction, discharge, condensed, expanded), efficiency, mechanical, fluid,
        volume_in, volume_out, volumetric, signals)
end

# 과도 상태의 h→u 역산. 포화 증기와 상한점에서 h를 정규화해 비체적을
# 한 번 예측한 뒤 u = h − pv로 갱신한다. 정격점의 열별 역보간과 구별한다.
function cycle_vapor_limits(fluid, pressure_Pa)
    vapor = last(two_phase_saturation_energies(fluid, pressure_Pa))
    saturation = vapor + pressure_Pa * two_phase_specific_volume(fluid, 1.0, pressure_Pa)
    upper = fluid.maximum_internal_energy_J_kg + pressure_Pa * two_phase_specific_volume(fluid, 2.0, pressure_Pa)
    if !isfinite(upper) || upper <= saturation
        throw(ArgumentError("invalid vapor enthalpy range"))
    end
    return (; saturation, upper)
end

function cycle_vapor_energy(fluid, pressure_Pa, enthalpy_J_kg, limits)
    if enthalpy_J_kg < limits.saturation || enthalpy_J_kg > limits.upper
        throw(DomainError(enthalpy_J_kg, "compressor state must lie in the vapor table"))
    end
    fraction = (enthalpy_J_kg - limits.saturation) / (limits.upper - limits.saturation)
    volume = two_phase_specific_volume(fluid, 1 + fraction, pressure_Pa)
    return enthalpy_J_kg - pressure_Pa * volume
end

"""
    cycle_compressor_point(cycle, inlet_Pa, outlet_Pa, inlet_J_kg, speed_ratio=1)

주어진 냉매 압력·흡입 엔탈피에서 R2026a 방식의 순간 압축기 출력을 구한다.
등엔트로피 토출점은 s₂s=s₁이고 h₂=h₁+(h₂s−h₁)/ηs다. 축동력은 ṁ(h₂−h₁)/ηm [W]다.
유량은 정격 체적 유량에 체적 효율과 속도비를 곱한 뒤 흡입 비체적으로 나눈다.
"""
function cycle_compressor_point(cycle::SystemLevelRefrigerationCycle2P, inlet_Pa, outlet_Pa, inlet_J_kg, speed_ratio=1)
    fluid = cycle.fluid
    low = positive_liquid_parameter(inlet_Pa, :inlet_Pa)
    high = positive_liquid_parameter(outlet_Pa, :outlet_Pa)
    suction = positive_liquid_parameter(inlet_J_kg, :inlet_J_kg)
    speed = nonnegative_valve_parameter(speed_ratio, :speed_ratio)
    if low >= high || low < fluid.minimum_pressure_Pa || high > fluid.maximum_pressure_Pa ||
            high >= fluid.critical_pressure_Pa
        throw(ArgumentError("compressor pressures must increase within the subcritical table"))
    end

    low_limits = cycle_vapor_limits(fluid, low)
    high_limits = cycle_vapor_limits(fluid, high)
    inlet_energy = cycle_vapor_energy(fluid, low, suction, low_limits)
    entropy = two_phase_state_entropy(fluid, inlet_energy, low)
    function entropy_difference(enthalpy)
        energy = cycle_vapor_energy(fluid, high, enthalpy, high_limits)
        return two_phase_state_entropy(fluid, energy, high) - entropy
    end
    ideal = compressor_nominal_root(entropy_difference, high_limits.saturation, high_limits.upper)
    discharge = suction + (ideal - suction) / cycle.isentropic_efficiency
    if discharge <= suction
        throw(DomainError(discharge, "nonpositive compressor work"))
    end
    outlet_energy = cycle_vapor_energy(fluid, high, discharge, high_limits)
    volume_in = two_phase_state_volume(fluid, inlet_energy, low)
    volume_out = two_phase_state_volume(fluid, outlet_energy, high)

    # 정격 비체적비에서 체적 효율을 맞춘다. 비체적비가 1인 퇴화점은 피한다.
    nominal_difference = cycle.suction_m3_kg / cycle.discharge_m3_kg - 1
    if abs(nominal_difference) <= eps(Float64)
        throw(DomainError(nominal_difference, "degenerate nominal volume ratio"))
    end
    coefficient = (1 - cycle.volumetric_efficiency) / nominal_difference
    efficiency = 1 + coefficient * (1 - volume_in / volume_out)
    if !isfinite(efficiency) || efficiency <= 0 || efficiency > 1
        throw(DomainError(efficiency, "invalid compressor volumetric efficiency"))
    end
    swept = cycle.mass_flow_kg_s * cycle.suction_m3_kg / cycle.volumetric_efficiency
    flow = speed * efficiency * swept / volume_in
    power = flow * (discharge - suction) / cycle.mechanical_efficiency
    if !isfinite(power) || !isfinite(flow)
        throw(DomainError(speed, "unrepresentable compressor state"))
    end
    return (shaft_W=power, mass_flow_kg_s=flow, outlet_J_kg=discharge, volumetric_efficiency=efficiency)
end

port_domains(::SystemLevelRefrigerationCycle2P) = (Thermal, Thermal)
component_inputs(cycle::SystemLevelRefrigerationCycle2P) = cycle.compressor_signals ? 4 : 0
component_outputs(cycle::SystemLevelRefrigerationCycle2P) = cycle.compressor_signals ? 8 : 4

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
    if cycle.compressor_signals
        signals = ntuple(i -> input(point, view, i), 4)
        compressor = cycle_compressor_point(cycle, signals...)
        outputs[view.outputs[5]] = compressor.shaft_W
        outputs[view.outputs[6]] = compressor.mass_flow_kg_s
        outputs[view.outputs[7]] = compressor.outlet_J_kg
        outputs[view.outputs[8]] = compressor.volumetric_efficiency
    end
    return nothing
end

register_network_component!("system_level_refrigeration_cycle_2p", SystemLevelRefrigerationCycle2P,
    (Q_evap_nominal=:cooling_W, COP_nominal=:cooling_cop, comp_eta_m=:mechanical_efficiency,
        p_cond_nominal=:condenser_Pa, p_evap_nominal=:evaporator_Pa,
        delta_T_sub_nominal=:subcooling_K, delta_T_sup_nominal=:superheat_K,
        comp_eta_v_nominal=:volumetric_efficiency, compressor_signals=:compressor_signals))

include("refrigeration_cycle_thermal.jl")
