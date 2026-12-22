# 513a 압력과 구간별 냉매 보유 질량을 정격점에 고정한 냉동사이클의 과도 모델.
# 각 열교환기는 냉매 입구 1개, 출구 3개, 향류 기체 온도 3개를 상태로 갖는다.
struct CycleExchanger
    pressure_Pa::Float64
    reference_area_m2::Float64
    gas_capacity_rate_W_K::Float64
    gas_conductance_W_K::Float64
    refrigerant_scale_m::Float64
    mass_kg::NTuple{4,Float64}
    capacity_J_K::NTuple{3,Float64}
    initial_J_kg::NTuple{4,Float64}
    initial_K::NTuple{3,Float64}
end

"""
    ThermalRefrigerationCycle2P(; cooling_W, cooling_cop, condenser_Pa, evaporator_Pa, ...)

고정 압력에서 냉매와 기체의 구간별 에너지 방정식 M dh/dt = ṁ(h입−h출)−Q,
C dT/dt = ṁg cp(T입−T출)+Q를 적분한다. 열 포트는 응축기와 증발기의 기체 입구다.
입력은 압축기 속도비다. 출력은 냉매 방열량·흡열량 [W], 축동력 [W], 냉매 유량 [kg/s],
외부로 공급하는 난방·냉방 열량 [W] 순서다. 축열 때문에 두 쌍의 열량은 다를 수 있다.
"""
struct ThermalRefrigerationCycle2P <: Component
    rating::SystemLevelRefrigerationCycle2P
    condenser::CycleExchanger
    evaporator::CycleExchanger
end

# 포화선에서는 엔탈피로 건도를 계산한다. 단상 과도 상태는 압축기와 같은 h→u 보정을 쓴다.
function cycle_thermal_state(fluid, pressure, enthalpy, nominal)
    liquid, vapor = two_phase_saturation_energies(fluid, pressure)
    liquid_h = liquid + pressure * two_phase_specific_volume(fluid, 0.0, pressure)
    vapor_h = vapor + pressure * two_phase_specific_volume(fluid, 1.0, pressure)
    minimum_h = cycle_enthalpy(fluid, pressure, fluid.minimum_internal_energy_J_kg)
    maximum_h = cycle_enthalpy(fluid, pressure, fluid.maximum_internal_energy_J_kg)
    if !isfinite(enthalpy) || enthalpy < minimum_h || enthalpy > maximum_h
        throw(DomainError(enthalpy, "refrigerant enthalpy outside the thermal cycle table"))
    end
    if nominal
        energy = two_phase_initial_energy(fluid, pressure, :enthalpy, enthalpy)
    else
        if enthalpy < liquid_h
            estimate = (enthalpy - liquid_h) / (liquid_h - minimum_h)
        elseif enthalpy > vapor_h
            estimate = 1 + (enthalpy - vapor_h) / (maximum_h - vapor_h)
        else
            estimate = (enthalpy - liquid_h) / (vapor_h - liquid_h)
        end
        energy = enthalpy - pressure * two_phase_specific_volume(fluid, estimate, pressure)
    end
    normalized = first(two_phase_normalized_energy(fluid, energy, pressure))
    return cycle_phase_point(fluid, pressure, enthalpy, normalized)
end

function cycle_phase_point(fluid, pressure, enthalpy, normalized)
    prop(table) = two_phase_bilinear(fluid.unorm, fluid.pressures_Pa, table, normalized, pressure)
    return (; enthalpy, normalized, temperature=prop(fluid.temperature_K),
        volume=prop(fluid.specific_volume_m3_kg), viscosity=zone_viscosity(fluid, normalized, pressure),
        conductivity=prop(fluid.conductivity_W_mK), prandtl=prop(fluid.prandtl))
end

# 관경과 유로 면적은 정격 열량으로 기하 계수를 역산하는 데 쓰는 기준값이다.
function cycle_film(first_point, last_point, flow, area, factor, quality_factor)
    viscosity = (first_point.viscosity + last_point.viscosity) / 2
    conductivity = (first_point.conductivity + last_point.conductivity) / 2
    prandtl = (first_point.prandtl + last_point.prandtl) / 2
    reynolds = flow * sqrt(4 / (π * area)) / viscosity
    prefactor = factor * quality_factor * prandtl^0.33
    # 층류 한계 Nu=3.66과 난류식을 유량에 대해 매끄럽게 연결한다.
    transition = (3.66 / prefactor)^(1 / 0.8)
    return conductivity * prefactor * hypot(reynolds, transition)^0.8
end

function cycle_segment(fluid, pressure, first_point, last_point, flow, area)
    liquid_u, vapor_u = two_phase_saturation_energies(fluid, pressure)
    liquid = cycle_phase_point(fluid, pressure, cycle_enthalpy(fluid, pressure, liquid_u), 0.0)
    vapor = cycle_phase_point(fluid, pressure, cycle_enthalpy(fluid, pressure, vapor_u), 1.0)
    low, high = first_point.enthalpy <= last_point.enthalpy ? (first_point, last_point) : (last_point, first_point)
    left_liquid = low.enthalpy < liquid.enthalpy ? low : liquid
    right_liquid = high.enthalpy < liquid.enthalpy ? high : liquid
    left_vapor = low.enthalpy > vapor.enthalpy ? low : vapor
    right_vapor = high.enthalpy > vapor.enthalpy ? high : vapor
    first_quality = clamp(low.normalized, 0.0, 1.0)
    last_quality = clamp(high.normalized, 0.0, 1.0)
    factor = zone_quality_factor(vapor.volume / liquid.volume, first_quality, last_quality)
    liquid_film = cycle_film(left_liquid, right_liquid, flow, area, 0.023, 1.0)
    mixture_film = cycle_film(liquid, liquid, flow, area, 0.05, factor)
    vapor_film = cycle_film(left_vapor, right_vapor, flow, area, 0.023, 1.0)
    span = high.enthalpy - low.enthalpy
    if span == 0
        cold = Float64(low.enthalpy < liquid.enthalpy)
        hot = Float64(low.enthalpy > vapor.enthalpy)
    else
        cold = (right_liquid.enthalpy - left_liquid.enthalpy) / span
        hot = (right_vapor.enthalpy - left_vapor.enthalpy) / span
    end
    mixed = max(0.0, 1 - cold - hot)

    # 상별 길이는 Δh/막전도도에 비례한다. 온도는 엔탈피 변화량으로 가중한다.
    film = 1 / (cold / liquid_film + mixed / mixture_film + hot / vapor_film)
    temperature = cold * (left_liquid.temperature + right_liquid.temperature) / 2 +
        mixed * liquid.temperature + hot * (left_vapor.temperature + right_vapor.temperature) / 2
    return (; film, temperature)
end

# 입출구 엔탈피의 정격 조건을 만족하는 향류 열량 분배와 공통 면적 계수를 구한다.
function cycle_design(rating, pressure, inlet, power, gas_inlet, gas_rate, gas_volume, refrigerant_volume)
    fluid = rating.fluid
    flow = rating.mass_flow_kg_s
    area = flow * rating.suction_m3_kg / 10
    gas_capacity = gas_rate * 1000.0
    start = cycle_thermal_state(fluid, pressure, inlet, true)
    finish = cycle_thermal_state(fluid, pressure, inlet - power / flow, true)
    base = cycle_segment(fluid, pressure, start, finish, flow, area).film
    powers = fill(power / 3, 3)
    for iteration in 1:400
        enthalpies = ntuple(i -> inlet - sum(@view powers[1:i-1]) / flow, 4)
        # 기체 입구는 냉매 출구 쪽이다.
        temperatures = ntuple(i -> gas_inlet + sum(@view powers[i:3]) / gas_capacity, 4)
        states = ntuple(i -> cycle_thermal_state(fluid, pressure, enthalpies[i], true), 4)
        differences = ntuple(3) do i
            segment = cycle_segment(fluid, pressure, states[i], states[i+1], flow, area)
            gas_mean = (temperatures[i] + temperatures[i+1]) / 2
            return (segment.temperature - gas_mean) / (1 + base / segment.film)
        end
        common = power / sum(differences)
        if !isfinite(common) || common <= 0 || minimum(temperatures) <= 0
            throw(ArgumentError("infeasible cycle design temperatures"))
        end
        mismatch = ntuple(i -> common * differences[i] - powers[i], 3)
        if maximum(abs, mismatch) < 1e-11 * abs(power)
            if any(value -> value * power <= 0, differences)
                throw(ArgumentError("cycle design contains a reversed heat flow"))
            end
            # 냉매 네 절점에 구간 양 끝의 반 체적씩 배정한다. 기체는 구간 평균 밀도다.
            masses = ntuple(i -> refrigerant_volume / (i == 1 || i == 4 ? 6 : 3) / states[i].volume, 4)
            capacities = ntuple(3) do i
                gas_mean = (temperatures[i] + temperatures[i+1]) / 2
                return 1000 * gas_volume / 3 * 100825 / (287 * gas_mean)
            end
            return CycleExchanger(pressure, area, gas_capacity, common, common / base,
                masses, capacities, enthalpies, ntuple(i -> temperatures[i], 3))
        end
        for i in 1:3
            powers[i] += 0.2 * mismatch[i]
        end
    end
    throw(ArgumentError("cycle exchanger sizing did not converge"))
end

function ThermalRefrigerationCycle2P(; cooling_W, cooling_cop, condenser_Pa, evaporator_Pa,
        mechanical_efficiency=0.95, subcooling_K=5, superheat_K=10, fluid=TwoPhaseFluid(),
        volumetric_efficiency=0.95, condenser_in_K=293.15, evaporator_in_K=420,
        condenser_gas_kg_s=0.1, evaporator_gas_kg_s=0.1, gas_volume_m3=0.1, refrigerant_volume_m3=0.001)
    rating = SystemLevelRefrigerationCycle2P(; cooling_W, cooling_cop, condenser_Pa, evaporator_Pa,
        mechanical_efficiency, subcooling_K, superheat_K, fluid, volumetric_efficiency)
    cold = positive_liquid_parameter(condenser_in_K, :condenser_in_K)
    hot = positive_liquid_parameter(evaporator_in_K, :evaporator_in_K)
    condenser_flow = positive_liquid_parameter(condenser_gas_kg_s, :condenser_gas_kg_s)
    evaporator_flow = positive_liquid_parameter(evaporator_gas_kg_s, :evaporator_gas_kg_s)
    gas_volume = positive_liquid_parameter(gas_volume_m3, :gas_volume_m3)
    refrigerant_volume = positive_liquid_parameter(refrigerant_volume_m3, :refrigerant_volume_m3)
    condenser = cycle_design(rating, Float64(condenser_Pa), rating.enthalpies_J_kg[2], rating.condenser_W,
        cold, condenser_flow, gas_volume, refrigerant_volume)
    evaporator = cycle_design(rating, Float64(evaporator_Pa), rating.enthalpies_J_kg[4], -rating.evaporator_W,
        hot, evaporator_flow, gas_volume, refrigerant_volume)
    return ThermalRefrigerationCycle2P(rating, condenser, evaporator)
end

port_domains(::ThermalRefrigerationCycle2P) = (Thermal, Thermal)
component_inputs(::ThermalRefrigerationCycle2P) = 1
component_outputs(::ThermalRefrigerationCycle2P) = 6
component_states(::ThermalRefrigerationCycle2P) = 14

function initial_states(cycle::ThermalRefrigerationCycle2P)
    condenser = cycle.condenser
    evaporator = cycle.evaporator
    return [condenser.initial_J_kg..., condenser.initial_K..., evaporator.initial_J_kg..., evaporator.initial_K...]
end

function cycle_gas_exchange(stream, view, point, port)
    index = port == 1 ? 5 : 12
    inlet = across(point, view, port)
    if !isfinite(inlet) || inlet <= 0
        throw(DomainError(inlet, "gas inlet temperature must be positive"))
    end
    return stream.gas_capacity_rate_W_K * (inlet - state(point, view, index))
end

function evaluate!(residual, jacobian, cycle::ThermalRefrigerationCycle2P, view, point, mode)
    for i in 1:2
        stream = i == 1 ? cycle.condenser : cycle.evaporator
        # 망의 열 포트에는 기체가 얻은 열의 반대 부호를 전달한다.
        net = stream.gas_capacity_rate_W_K * (across(point, view, i) - state(point, view, i == 1 ? 5 : 12))
        add_flow!(residual, view, i, net)
        node = port_node(view, i)
        add_jacobian!(jacobian, node, node, stream.gas_capacity_rate_W_K)
    end
    return nothing
end

function cycle_heat_rates(cycle, stream, port, view, point, flow)
    fluid = cycle.rating.fluid
    offset = port == 1 ? 0 : 7
    inlet = across(point, view, port)
    states = ntuple(4) do i
        return cycle_thermal_state(fluid, stream.pressure_Pa, state(point, view, offset+i), false)
    end
    return ntuple(3) do i
        segment = cycle_segment(fluid, stream.pressure_Pa, states[i], states[i+1], flow, stream.reference_area_m2)
        gas_in = i == 3 ? inlet : state(point, view, offset+5+i)
        gas_out = state(point, view, offset+4+i)
        if !isfinite(gas_in) || gas_in <= 0 || !isfinite(gas_out) || gas_out <= 0
            throw(DomainError((gas_in, gas_out), "invalid cycle gas temperature"))
        end
        resistance = 1 / stream.gas_conductance_W_K + 1 / (stream.refrigerant_scale_m * segment.film)
        return (segment.temperature - (gas_in + gas_out) / 2) / resistance
    end
end

function cycle_operating_point(cycle, view, point)
    # 저압 증발기 마지막 구간에서 압축기로 돌아간다. 팽창은 h를 바꾸지 않는다.
    stage = cycle_compressor_point(cycle.rating, cycle.evaporator.pressure_Pa, cycle.condenser.pressure_Pa,
        state(point, view, 11), input(point, view, 1))
    condensing = cycle_heat_rates(cycle, cycle.condenser, 1, view, point, stage.mass_flow_kg_s)
    evaporating = cycle_heat_rates(cycle, cycle.evaporator, 2, view, point, stage.mass_flow_kg_s)
    return (; stage, condensing, evaporating)
end

function cycle_stream_rates!(dx, stream, port, view, point, flow, supply, powers)
    offset = port == 1 ? 0 : 7
    dx[view.states[offset+1]] = flow * (supply - state(point, view, offset+1)) / stream.mass_kg[1]
    for i in 1:3
        upstream = state(point, view, offset+i)
        downstream = state(point, view, offset+i+1)
        transported = flow * (upstream - downstream)
        dx[view.states[offset+i+1]] = (transported - powers[i]) / stream.mass_kg[i+1]
        # 기체와 냉매에서 같은 열량을 반대 부호로 쓴다.
        gas_in = i == 3 ? across(point, view, port) : state(point, view, offset+5+i)
        gas_out = state(point, view, offset+4+i)
        convected = stream.gas_capacity_rate_W_K * (gas_in - gas_out)
        dx[view.states[offset+4+i]] = (convected + powers[i]) / stream.capacity_J_K[i]
    end
    return nothing
end

function state_derivatives!(dx, cycle::ThermalRefrigerationCycle2P, view, point, mode)
    operating = cycle_operating_point(cycle, view, point)
    flow = operating.stage.mass_flow_kg_s
    cycle_stream_rates!(dx, cycle.condenser, 1, view, point, flow, operating.stage.outlet_J_kg, operating.condensing)
    cycle_stream_rates!(dx, cycle.evaporator, 2, view, point, flow, state(point, view, 4), operating.evaporating)
    return nothing
end

function component_outputs!(outputs, cycle::ThermalRefrigerationCycle2P, view, point, mode)
    operating = cycle_operating_point(cycle, view, point)
    outputs[view.outputs[1]] = sum(operating.condensing)
    outputs[view.outputs[2]] = -sum(operating.evaporating)
    outputs[view.outputs[3]] = operating.stage.shaft_W
    outputs[view.outputs[4]] = operating.stage.mass_flow_kg_s
    outputs[view.outputs[5]] = -cycle_gas_exchange(cycle.condenser, view, point, 1)
    outputs[view.outputs[6]] = cycle_gas_exchange(cycle.evaporator, view, point, 2)
    return nothing
end

register_network_component!("thermal_refrigeration_cycle_2p", ThermalRefrigerationCycle2P,
    (Q_evap_nominal=:cooling_W, COP_nominal=:cooling_cop, comp_eta_m=:mechanical_efficiency,
        p_cond_nominal=:condenser_Pa, p_evap_nominal=:evaporator_Pa,
        delta_T_sub_nominal=:subcooling_K, delta_T_sup_nominal=:superheat_K,
        comp_eta_v_nominal=:volumetric_efficiency, cond_T_in_nominal=:condenser_in_K,
        evap_T_in_nominal=:evaporator_in_K, cond_mdot_nominal=:condenser_gas_kg_s,
        evap_mdot_nominal=:evaporator_gas_kg_s, gas_volume_m3=:gas_volume_m3,
        refrigerant_volume_m3=:refrigerant_volume_m3))
