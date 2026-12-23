# 작업 505: 유체 망 인터페이스. 서로 다른 유체 분야의 두 망을 잇는다.
# 식은 Simscape Fluids R2026a의 평문 원본 (+fluids/+interfaces)을 PC에서 읽고 요약한 것을 따른다.

"""
    InterfaceTLIL(; interface_domain=:IL, temperature_spec=:constant, interface_temperature_K=293.15,
        area_m2=0.01)

열액체 포트 TL과 등온 액체 포트 IL (또는 유압 포트 H)을 잇는다. 포트 순서는 (TL 질량, TL 에너지, IL 또는 H)다.

- 질량: ṁ_TL + ṁ_IL = 0 (IL), ṁ_TL + ρ_H q_H = 0 (H). ṁ_TL은 TL 망에서 인터페이스로 들어가는 방향이 양이다.
- 압력: p_TL = p_IL (절대압), H이면 p_TL = p_H + p_atm (p_atm은 열액체 물성의 대기압).
- 계면 온도 T_I: `:constant`면 interface_temperature_K, `:controlled`면 입력 1 [K]을 [T_min, T_max]로 자른 값.
- 에너지: TL 포트 대류 (`evaluate_port_convection!`, 단면적 area_m2)가 정한다. 부품 안 내부 에너지는
  u_I = u(T_I, p_TL)다. 그래서 TL로 나가는 액체는 T_I를 갖고, TL에서 오는 액체는 TL 망의 온도를 갖는다.
  IL, H 쪽에는 에너지 식이 없다.

내부 미지수: (1) ṁ_TL, (2) Φ_TL, (3) 풍상 온도 T_c, (4) u_I, H이면 (5) q_H.
검사: 계면 온도, 면적 > 0. 상수 계면 온도는 물성의 [T_min, T_max] 안이어야 한다 (`with_domain_parameters`에서 검사).
"""
struct InterfaceTLIL <: Component
    hydraulic::Bool
    controlled::Bool
    interface_temperature_K::Float64
    area_m2::Float64
    fluid::ThermalLiquidFluid
    hydraulic_fluid::HydraulicFluid
end

function InterfaceTLIL(; interface_domain=:IL, temperature_spec=:constant, interface_temperature_K=293.15,
        area_m2=0.01)
    interface_domain = liquid_choice(interface_domain, :interface_domain, (:IL, :H))
    temperature_spec = liquid_choice(temperature_spec, :temperature_spec, (:constant, :controlled))
    interface_temperature_K = positive_liquid_parameter(interface_temperature_K, :interface_temperature_K)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    return InterfaceTLIL(interface_domain === :H, temperature_spec === :controlled, interface_temperature_K, area_m2,
        DEFAULT_THERMAL_LIQUID, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::InterfaceTLIL, port_parameters)
    fluid = port_parameters[1]
    if !component.controlled
        temperature_K = component.interface_temperature_K
        if temperature_K < fluid.minimum_temperature_K || temperature_K > fluid.maximum_temperature_K
            throw(ArgumentError("interface_temperature_K must be within the thermal liquid temperature range"))
        end
    end
    hydraulic_fluid = component.hydraulic ? port_parameters[3] : component.hydraulic_fluid
    return InterfaceTLIL(component.hydraulic, component.controlled, component.interface_temperature_K,
        component.area_m2, fluid, hydraulic_fluid)
end

function port_domains(component::InterfaceTLIL)
    if component.hydraulic
        return (ThermalLiquid, ThermalLiquidEnergy, Hydraulic)
    end
    return (ThermalLiquid, ThermalLiquidEnergy, IsothermalLiquid)
end

port_node_suffixes(::InterfaceTLIL) = (TL_PORT_SUFFIXES..., "")
component_internals(component::InterfaceTLIL) = component.hydraulic ? 5 : 4
component_inputs(component::InterfaceTLIL) = component.controlled ? 1 : 0
is_linear(::InterfaceTLIL) = false

function initial_internals(component::InterfaceTLIL)
    fluid = component.fluid
    values = [0.0, 0.0, fluid.atmospheric_temperature_K, tl_atmospheric_energy(fluid)]
    if component.hydraulic
        push!(values, 0.0)
    end
    return values
end

function limit_newton_step!(::InterfaceTLIL, view, p, step)
    clip_port_temperature_steps!(step, view, 1)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

"""
    interface_temperature(component, view, point)

계면 온도 T_I [K]다. 입력이면 열액체 물성의 [T_min, T_max]로 자른다.
"""
function interface_temperature(component::InterfaceTLIL, view, point)
    if !component.controlled
        return component.interface_temperature_K
    end
    fluid = component.fluid
    return clamp(input(point, view, 1), fluid.minimum_temperature_K, fluid.maximum_temperature_K)
end

@inline function evaluate!(residual, jacobian, component::InterfaceTLIL, view, point, mode)
    fluid = component.fluid
    columns = view.internals
    mass_flow_kg_s = internal(point, view, 1)
    energy_flow_W = internal(point, view, 2)
    inner_energy_J_kg = internal(point, view, 4)
    pressure_tl_Pa = across(point, view, 1)

    # 절점 보존: TL 망으로 ṁ, Φ가 들어간다.
    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 2, energy_flow_W)
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 2), columns[2], 1.0)

    # 식 1: 압력. IL은 p_TL − p_IL = 0, H는 p_TL − p_H − p_atm = 0.
    row = columns[1]
    if component.hydraulic
        residual[row] += pressure_tl_Pa - across(point, view, 3) - fluid.atmospheric_pressure_Pa
    else
        residual[row] += pressure_tl_Pa - across(point, view, 3)
    end
    add_jacobian!(jacobian, row, port_node(view, 1), 1.0)
    add_jacobian!(jacobian, row, port_node(view, 3), -1.0)

    # 반대쪽 질량: IL은 −ṁ_TL이 들어간다. H는 부피 유량 q_H (내부 미지수 5)와 ρ_H q_H + ṁ_TL = 0.
    if component.hydraulic
        flow_m3_s = internal(point, view, 5)
        density_kg_m3 = component.hydraulic_fluid.density_kg_m3
        add_flow!(residual, view, 3, flow_m3_s)
        add_jacobian!(jacobian, port_node(view, 3), columns[5], 1.0)
        residual[columns[5]] += density_kg_m3 * flow_m3_s + mass_flow_kg_s
        add_jacobian!(jacobian, columns[5], columns[5], density_kg_m3)
        add_jacobian!(jacobian, columns[5], columns[1], 1.0)
    else
        add_flow!(residual, view, 3, -mass_flow_kg_s)
        add_jacobian!(jacobian, port_node(view, 3), columns[1], -1.0)
    end

    # 식 4: u_I − u(T_I, p_TL) = 0.
    temperature_K = interface_temperature(component, view, point)
    inner = tl_internal_energy(fluid, temperature_K, pressure_tl_Pa)
    residual[columns[4]] += inner_energy_J_kg - inner.value
    add_jacobian!(jacobian, columns[4], columns[4], 1.0)
    add_jacobian!(jacobian, columns[4], port_node(view, 1), -inner.slope_p)

    # 식 2, 3: TL 포트 대류.
    convection = ConvectionColumns(columns[1], columns[2], columns[3], columns[4])
    evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, component.area_m2), view, point,
        convection, 1.0, mass_flow_kg_s, energy_flow_W, internal(point, view, 3), inner_energy_J_kg,
        columns[2], columns[3], 1, 2)
    return nothing
end

# ---------------------------------------------------------------------------------------------------------------
# 두 압축성 망을 잇는 인터페이스 (2P-TL, 2P-G, G-MA, 2P-MA)의 공통 식.
#
# 왼쪽 포트 L과 오른쪽 포트 R의 절점 상태로 다음 세 식을 세운다 (풍상 처리 없음).
# - 질량: ṁ_L + ṁ_R = 0. ṁ = ṁ_L은 왼쪽 망에서 인터페이스로 들어가는 방향이 양이다.
# - 압력: p_L = p_R, 온도: T_L = T_R (절점 온도).
# - 에너지: Φ_L + Φ_R = ṁ (ht_L − ht_R). 전엔탈피 ht = h + v|v| (ṁ/S)²/2는 각 쪽 절점 상태의 h와 v를 쓴다.
# 내부 미지수: (1) ṁ, (2) Φ_L, (3) Φ_R, 습공기 쪽이 있으면 (4) ṁ_w (습공기 망에서 들어가는 수증기 유량).
# ---------------------------------------------------------------------------------------------------------------

"""
    tl_property_dual(property, T, p)

열액체 물성 값 (`PropertyValue`)을 이중수 T, p의 연쇄 법칙으로 이중수로 바꾼다.
"""
@inline function tl_property_dual(property, T::LocalDual{N}, p::LocalDual{N}) where {N}
    partials = ntuple(j -> property.slope_T * T.partials[j] + property.slope_p * p.partials[j], Val(N))
    return LocalDual{N}(property.value, partials)
end

"""
    interface_kinetic_term(v, mass_flow, area_m2)

포트 운동 에너지 항 v|v| (ṁ/S)²/2 [J/kg]이다.
"""
@inline interface_kinetic_term(v, mass_flow, area_m2) = v * abs(v) * (mass_flow / area_m2)^2 / 2

"""
    thermal_liquid_side_state(fluid, p, T) -> (T, h, v)

열액체 절점의 온도, 비엔탈피 h = u + p/ρ, 비체적 v = 1/ρ다.
"""
@inline function thermal_liquid_side_state(fluid::ThermalLiquidFluid, p, T)
    density = tl_property_dual(tl_density(fluid, T.value, p.value), T, p)
    energy = tl_property_dual(tl_internal_energy(fluid, T.value, p.value), T, p)
    volume = 1 / density
    return T, energy + p * volume, volume
end

"""
    gas_side_state(gas, p, T) -> (T, h, v)

기체 절점의 온도, 비엔탈피 h(T), 비체적 v = 1/ρ(T, p)다.
"""
@inline gas_side_state(gas::GasProperties, p, T) = (T, gas_enthalpy(gas, T), 1 / gas_density(gas, T, p))

"""
    moist_air_side_state(air, p, T, x_w) -> (T, h, v)

습공기 절점의 온도, 비엔탈피 h(T, x_w), 비체적 v = R(x_w) T/p다.
"""
@inline moist_air_side_state(air::MoistAirProperties, p, T, x_w) =
    (T, moist_air_enthalpy(air, T, x_w), moist_air_gas_constant(air, x_w) * T / p)

"""
    two_phase_side_state(fluid, p, u; vapor_table=false) -> (T, h, v)

2상 절점의 온도 T(ũ, p), 비엔탈피 h = u + p v, 비체적 v(ũ, p)다.
`vapor_table`이면 증기 표 행만 쓴다 (선형 외삽): T는 증기 꼴 정규화 ũ_v = (u − u_max)/(u_max − u_sat,v) + 2로,
v는 절점의 ũ로 읽는다 (Simscape Interface (2P-MA)와 같다. 증기 영역에서는 두 값이 같다).
"""
@inline function two_phase_side_state(fluid::TwoPhaseFluid, p, u; vapor_table=false)
    unorm, _, vapor_energy = two_phase_normalized_energy(fluid, u, p)
    if vapor_table
        first_row = length(fluid.unorm_liquid) + 1
        temperatures = @view fluid.temperature_K[first_row:end, :]
        volumes = @view fluid.specific_volume_m3_kg[first_row:end, :]
        u_max = fluid.maximum_internal_energy_J_kg
        vapor_unorm = (u - u_max) / (u_max - vapor_energy) + 2
        temperature = two_phase_bilinear(fluid.unorm_vapor, fluid.pressures_Pa, temperatures, vapor_unorm, p)
        volume = two_phase_bilinear(fluid.unorm_vapor, fluid.pressures_Pa, volumes, unorm, p)
    else
        temperature = two_phase_temperature(fluid, unorm, p)
        volume = two_phase_specific_volume(fluid, unorm, p)
    end
    return temperature, u + p * volume, volume
end

"""
    stamp_interface_flows!(residual, jacobian, view, point, left_ports, water)

절점 보존식에 왼쪽 (ṁ, Φ_L), 오른쪽 (−ṁ, Φ_R)을 더한다. `water`면 오른쪽 세 번째 절점에 ṁ_w를 더한다.
"""
@inline function stamp_interface_flows!(residual, jacobian, view, point, left_ports, water)
    columns = view.internals
    mass_flow = internal(point, view, 1)
    add_flow!(residual, view, 1, mass_flow)
    add_flow!(residual, view, 2, internal(point, view, 2))
    add_flow!(residual, view, left_ports + 1, -mass_flow)
    add_flow!(residual, view, left_ports + 2, internal(point, view, 3))
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 2), columns[2], 1.0)
    add_jacobian!(jacobian, port_node(view, left_ports + 1), columns[1], -1.0)
    add_jacobian!(jacobian, port_node(view, left_ports + 2), columns[3], 1.0)
    if water
        add_flow!(residual, view, left_ports + 3, internal(point, view, 4))
        add_jacobian!(jacobian, port_node(view, left_ports + 3), columns[4], 1.0)
    end
    return nothing
end

"""
    interface_equations(left, right, p_L, p_R, ṁ, Φ_L, Φ_R, area_m2)

공통 식 셋 (p_L − p_R, T_L − T_R, Φ_L + Φ_R − ṁ (ht_L − ht_R))을 반환한다. left, right는 (T, h, v)다.
"""
@inline function interface_equations(left, right, left_pressure, right_pressure, mass_flow, left_energy_flow,
        right_energy_flow, area_m2)
    left_total = left[2] + interface_kinetic_term(left[3], mass_flow, area_m2)
    right_total = right[2] + interface_kinetic_term(right[3], mass_flow, area_m2)
    return (left_pressure - right_pressure, left[1] - right[1],
        left_energy_flow + right_energy_flow - mass_flow * (left_total - right_total))
end

"""
    Interface2PTL(; area_m2=0.01)

2상 포트 (왼쪽)와 열액체 포트 (오른쪽)를 잇는다. 포트 순서는 (2P 압력, 2P 에너지, TL 압력, TL 온도)다.
식은 위 공통 식이다. 2P 쪽 T는 표의 T(ũ, p), h = u + p v, TL 쪽 h = u(T, p) + p/ρ다.
Simscape는 2P 절점이 과냉 액체 (u ≤ u_sat,l)인지 검사한다 (오류 또는 경고). 여기서는 검사하지 않는다.
내부 미지수: (1) ṁ, (2) Φ_2P, (3) Φ_TL. 검사: area_m2 > 0.
"""
struct Interface2PTL <: Component
    area_m2::Float64
    two_phase::TwoPhaseFluid
    liquid::ThermalLiquidFluid
end

Interface2PTL(; area_m2=0.01) =
    Interface2PTL(positive_liquid_parameter(area_m2, :area_m2), DEFAULT_TWO_PHASE_FLUID, DEFAULT_THERMAL_LIQUID)

with_domain_parameters(component::Interface2PTL, port_parameters) =
    Interface2PTL(component.area_m2, port_parameters[1], port_parameters[3])

port_domains(::Interface2PTL) = (TWO_PHASE_PORT..., TL_PORT...)
port_node_suffixes(::Interface2PTL) = (TWO_PHASE_PORT_SUFFIXES..., TL_PORT_SUFFIXES...)
component_internals(::Interface2PTL) = 3

function limit_newton_step!(::Interface2PTL, view, p, step)
    clip_newton_step!(step, port_node(view, 2), TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    clip_newton_step!(step, port_node(view, 4), TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::Interface2PTL, view, point, mode)
    stamp_interface_flows!(residual, jacobian, view, point, 2, false)
    columns = gas_local_columns(view, Val(4), Val(3))
    pressure_2p, energy_2p, pressure_tl, temperature_tl, mass_flow, flow_2p, flow_tl =
        seed_duals(gas_local_values(point, view, Val(4), Val(3)))
    left = two_phase_side_state(component.two_phase, pressure_2p, energy_2p)
    right = thermal_liquid_side_state(component.liquid, pressure_tl, temperature_tl)
    equations = interface_equations(left, right, pressure_2p, pressure_tl, mass_flow, flow_2p, flow_tl,
        component.area_m2)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return nothing
end

"""
    Interface2PG(; area_m2=0.01)

2상 포트 (왼쪽)와 기체 포트 (오른쪽)를 잇는다. 포트 순서는 (2P 압력, 2P 에너지, G 압력, G 온도)다.
식은 위 공통 식이다. G 쪽 h = h(T), v = 1/ρ(T, p)다.
Simscape는 2P 절점이 과열 증기 (u ≥ u_sat,v)인지 검사한다. 여기서는 검사하지 않는다.
내부 미지수: (1) ṁ, (2) Φ_2P, (3) Φ_G. 검사: area_m2 > 0.
"""
struct Interface2PG <: Component
    area_m2::Float64
    two_phase::TwoPhaseFluid
    gas::GasProperties
end

Interface2PG(; area_m2=0.01) =
    Interface2PG(positive_liquid_parameter(area_m2, :area_m2), DEFAULT_TWO_PHASE_FLUID, DEFAULT_GAS)

with_domain_parameters(component::Interface2PG, port_parameters) =
    Interface2PG(component.area_m2, port_parameters[1], port_parameters[3])

port_domains(::Interface2PG) = (TWO_PHASE_PORT..., GAS_PORT...)
port_node_suffixes(::Interface2PG) = (TWO_PHASE_PORT_SUFFIXES..., GAS_PORT_SUFFIXES...)
component_internals(::Interface2PG) = 3

function limit_newton_step!(::Interface2PG, view, p, step)
    clip_newton_step!(step, port_node(view, 2), TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    clip_newton_step!(step, port_node(view, 4), TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::Interface2PG, view, point, mode)
    stamp_interface_flows!(residual, jacobian, view, point, 2, false)
    columns = gas_local_columns(view, Val(4), Val(3))
    pressure_2p, energy_2p, pressure_g, temperature_g, mass_flow, flow_2p, flow_g =
        seed_duals(gas_local_values(point, view, Val(4), Val(3)))
    left = two_phase_side_state(component.two_phase, pressure_2p, energy_2p)
    right = gas_side_state(component.gas, pressure_g, temperature_g)
    equations = interface_equations(left, right, pressure_2p, pressure_g, mass_flow, flow_2p, flow_g,
        component.area_m2)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return nothing
end

# 습공기 인터페이스의 습도 지정별 기본값 (Simscape 대화 상자 기본값과 같다).
const INTERFACE_HUMIDITY_DEFAULTS = (relative_humidity=0.5, specific_humidity=0.01, mole_fraction=0.01,
    humidity_ratio=0.01, wet_bulb_temperature=287.0)

"""
    InterfaceHumidity

습공기 인터페이스에서 습공기 망으로 들어가는 공기의 습도 지정이다 (지정, 값, 입력 여부, 포화 상대 습도 RH_ws).
"""
struct InterfaceHumidity
    spec::Symbol
    value::Float64
    input::Bool
    saturation_humidity::Float64
end

# 매개변수를 검사해 `InterfaceHumidity`를 만든다. value가 nothing이면 지정별 기본값이다.
function interface_humidity_spec(spec, value, input, saturation_humidity)
    spec = liquid_choice(spec, :humidity_spec, MOIST_AIR_HUMIDITY_SPECS)
    value = moist_air_humidity_value(something(value, getfield(INTERFACE_HUMIDITY_DEFAULTS, spec)), spec)
    saturation_humidity = positive_liquid_parameter(saturation_humidity, :saturation_humidity)
    return InterfaceHumidity(spec, value, Bool(input), saturation_humidity)
end

"""
    interface_humidity(humidity, air, view, point, p, T)

계면 비습도 x_w,I다. 압력과 온도를 습공기 물성 범위로 자른 뒤 `moist_air_specific_humidity`로 계산한다.
값은 입력 1이거나 매개변수다. p, T는 이중수이고 결과도 이중수다.
"""
@inline function interface_humidity(humidity::InterfaceHumidity, air, view, point, p, T)
    value = humidity.input ? input(point, view, 1) : humidity.value
    limited_p = two_phase_clamp(p, air.minimum_pressure_Pa, air.maximum_pressure_Pa)
    limited_T = two_phase_clamp(T, air.minimum_temperature_K, air.maximum_temperature_K)
    specific = moist_air_specific_humidity(air, limited_p, limited_T, humidity.spec, value;
        saturation_humidity=humidity.saturation_humidity)
    return moist_air_fraction(specific + zero(p))
end

"""
    interface_water_equation(air, area_m2, mass_flow_ma, water_flow, x_w, x_w_I)

습공기 쪽 수증기 식 ṁ_w − (M_w + ṁ_MA)/2 · x_w + (M_w − ṁ_MA)/2 · x_w,I = 0이다. ṁ_MA는 습공기 망에서
인터페이스로 들어가는 질량 유량, M_w = √(ṁ_MA² + 4G_w²), G_w = D_w ρ_a,atm S/L, L = √(4S/π)다.
"""
@inline function interface_water_equation(air, area_m2, mass_flow_ma, water_flow, x_w, x_w_I)
    length_scale = sqrt(4 * area_m2 / π)
    conductance = air.vapor_diffusivity_m2_s * air.atmospheric_air_density_kg_m3 * area_m2 / length_scale
    magnitude = sqrt(mass_flow_ma^2 + 4 * conductance^2)
    return water_flow - (magnitude + mass_flow_ma) / 2 * x_w + (magnitude - mass_flow_ma) / 2 * x_w_I
end

"""
    InterfaceGMA(; area_m2=0.01, humidity_spec=:relative_humidity, humidity_value=nothing, humidity_input=false,
        saturation_humidity=1)

기체 포트 (왼쪽)와 습공기 포트 (오른쪽)를 잇는다. 포트 순서는 (G 압력, G 온도, MA 압력, MA 온도, MA 비습도)다.
식은 위 공통 식과 수증기 식 (`interface_water_equation`)이다. MA 쪽 h = h(T, x_w), v = R(x_w) T/p (절점 x_w).
기체에서 습공기로 가는 공기는 계면 비습도 x_w,I (`interface_humidity`)를 갖는다.
습도 지정: `:relative_humidity` (기본 0.5), `:specific_humidity` (0.01), `:mole_fraction` (0.01),
`:humidity_ratio` (0.01), `:wet_bulb_temperature` (287 K). `humidity_input`이면 입력 1이 값이다.
Nuri 습공기 분야에는 미량 기체와 물방울이 없어 그 매개변수가 없다.
내부 미지수: (1) ṁ, (2) Φ_G, (3) Φ_MA, (4) ṁ_w. 검사: area_m2 > 0, 습도 값 ≥ 0 (습구 온도 > 0), RH_ws > 0.
"""
struct InterfaceGMA <: Component
    area_m2::Float64
    humidity::InterfaceHumidity
    gas::GasProperties
    air::MoistAirProperties
end

function InterfaceGMA(; area_m2=0.01, humidity_spec=:relative_humidity, humidity_value=nothing,
        humidity_input=false, saturation_humidity=1)
    humidity = interface_humidity_spec(humidity_spec, humidity_value, humidity_input, saturation_humidity)
    return InterfaceGMA(positive_liquid_parameter(area_m2, :area_m2), humidity, DEFAULT_GAS, DEFAULT_MOIST_AIR)
end

with_domain_parameters(component::InterfaceGMA, port_parameters) =
    InterfaceGMA(component.area_m2, component.humidity, port_parameters[1], port_parameters[3])

port_domains(::InterfaceGMA) = (GAS_PORT..., MOIST_AIR_PORT...)
port_node_suffixes(::InterfaceGMA) = (GAS_PORT_SUFFIXES..., MOIST_AIR_PORT_SUFFIXES...)
component_internals(::InterfaceGMA) = 4
component_inputs(component::InterfaceGMA) = component.humidity.input ? 1 : 0

function limit_newton_step!(::InterfaceGMA, view, p, step)
    clip_newton_step!(step, port_node(view, 2), TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, port_node(view, 4), TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, port_node(view, 5), MOIST_AIR_NEWTON_HUMIDITY_STEP)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::InterfaceGMA, view, point, mode)
    air = component.air
    stamp_interface_flows!(residual, jacobian, view, point, 2, true)
    columns = gas_local_columns(view, Val(5), Val(4))
    pressure_g, temperature_g, pressure_ma, temperature_ma, humidity_ma, mass_flow, flow_g, flow_ma, water_flow =
        seed_duals(gas_local_values(point, view, Val(5), Val(4)))
    left = gas_side_state(component.gas, pressure_g, temperature_g)
    right = moist_air_side_state(air, pressure_ma, temperature_ma, humidity_ma)
    common = interface_equations(left, right, pressure_g, pressure_ma, mass_flow, flow_g, flow_ma, component.area_m2)
    interface_x = interface_humidity(component.humidity, air, view, point, pressure_ma, temperature_ma)
    water = interface_water_equation(air, component.area_m2, -mass_flow, water_flow, humidity_ma, interface_x)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (common..., water))
    return nothing
end

"""
    Interface2PMA(; area_m2=0.01, humidity_spec=:relative_humidity, humidity_value=nothing, humidity_input=false,
        saturation_humidity=1)

2상 포트 (왼쪽)와 습공기 포트 (오른쪽)를 잇는다. 포트 순서는 (2P 압력, 2P 에너지, MA 압력, MA 온도, MA 비습도)다.
`InterfaceGMA`와 같은 식이고 2P 쪽 상태는 증기 표 행으로 읽는다 (`two_phase_side_state`의 `vapor_table`).
Simscape는 2P 절점이 과열 증기 (u ≥ u_sat,v)인지 검사한다. 여기서는 검사하지 않는다.
내부 미지수: (1) ṁ, (2) Φ_2P, (3) Φ_MA, (4) ṁ_w. 검사는 `InterfaceGMA`와 같다.
"""
struct Interface2PMA <: Component
    area_m2::Float64
    humidity::InterfaceHumidity
    two_phase::TwoPhaseFluid
    air::MoistAirProperties
end

function Interface2PMA(; area_m2=0.01, humidity_spec=:relative_humidity, humidity_value=nothing,
        humidity_input=false, saturation_humidity=1)
    humidity = interface_humidity_spec(humidity_spec, humidity_value, humidity_input, saturation_humidity)
    return Interface2PMA(positive_liquid_parameter(area_m2, :area_m2), humidity, DEFAULT_TWO_PHASE_FLUID,
        DEFAULT_MOIST_AIR)
end

with_domain_parameters(component::Interface2PMA, port_parameters) =
    Interface2PMA(component.area_m2, component.humidity, port_parameters[1], port_parameters[3])

port_domains(::Interface2PMA) = (TWO_PHASE_PORT..., MOIST_AIR_PORT...)
port_node_suffixes(::Interface2PMA) = (TWO_PHASE_PORT_SUFFIXES..., MOIST_AIR_PORT_SUFFIXES...)
component_internals(::Interface2PMA) = 4
component_inputs(component::Interface2PMA) = component.humidity.input ? 1 : 0

function limit_newton_step!(::Interface2PMA, view, p, step)
    clip_newton_step!(step, port_node(view, 2), TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    clip_newton_step!(step, port_node(view, 4), TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, port_node(view, 5), MOIST_AIR_NEWTON_HUMIDITY_STEP)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::Interface2PMA, view, point, mode)
    air = component.air
    stamp_interface_flows!(residual, jacobian, view, point, 2, true)
    columns = gas_local_columns(view, Val(5), Val(4))
    pressure_2p, energy_2p, pressure_ma, temperature_ma, humidity_ma, mass_flow, flow_2p, flow_ma, water_flow =
        seed_duals(gas_local_values(point, view, Val(5), Val(4)))
    left = two_phase_side_state(component.two_phase, pressure_2p, energy_2p; vapor_table=true)
    right = moist_air_side_state(air, pressure_ma, temperature_ma, humidity_ma)
    common = interface_equations(left, right, pressure_2p, pressure_ma, mass_flow, flow_2p, flow_ma,
        component.area_m2)
    interface_x = interface_humidity(component.humidity, air, view, point, pressure_ma, temperature_ma)
    water = interface_water_equation(air, component.area_m2, -mass_flow, water_flow, humidity_ma, interface_x)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (common..., water))
    return nothing
end

# 공통: 내부 미지수 시작값은 모두 0이다.
const COMPRESSIBLE_INTERFACES = Union{Interface2PTL, Interface2PG, InterfaceGMA, Interface2PMA}
initial_internals(component::COMPRESSIBLE_INTERFACES) = zeros(component_internals(component))
is_linear(::COMPRESSIBLE_INTERFACES) = false
