# 2상 유체 터보 기계 (Simscape Fluids Compressor (2P), Turbine (2P), Positive-Displacement Compressor (2P))의 공통 물성 도구.
# 등엔트로피 출구 상태는 물성표의 엔트로피 s(ũ, p)로 찾는다: s(ũ_2s, p_B) = s(ũ_A, p_A).

"""
    two_phase_energy_from_normalized(fluid, unorm, p)

정규화 내부 에너지 ũ에서 비내부 에너지 u [J/kg]다 (`two_phase_normalized_energy`의 역함수, 구간마다 선형).
ũ ≤ 0: u = u_min + (ũ + 1)(u_sat,l − u_min), 0 ≤ ũ ≤ 1: u = u_sat,l + ũ (u_sat,v − u_sat,l),
ũ ≥ 1: u = u_sat,v + (ũ − 1)(u_max − u_sat,v)다.
"""
@inline function two_phase_energy_from_normalized(fluid::TwoPhaseFluid, unorm, p)
    liquid_energy, vapor_energy = two_phase_saturation_energies(fluid, p)
    if unorm <= 0
        return fluid.minimum_internal_energy_J_kg + (unorm + 1) * (liquid_energy - fluid.minimum_internal_energy_J_kg)
    elseif unorm <= 1
        return liquid_energy + unorm * (vapor_energy - liquid_energy)
    end
    return vapor_energy + (unorm - 1) * (fluid.maximum_internal_energy_J_kg - vapor_energy)
end

# 표의 엔트로피 s(ũ, p) [J/(kg K)] (쌍선형 보간, 선형 외삽).
@inline two_phase_entropy(fluid::TwoPhaseFluid, unorm, p) =
    two_phase_bilinear(fluid.unorm, fluid.pressures_Pa, fluid.entropy_J_kgK, unorm, p)

"""
    two_phase_isentropic_unorm(fluid, entropy, p)

s(ũ, p) = entropy를 푸는 ũ다 (실수). 표 ũ 범위 안에서 이분법으로 좁힌 뒤 할선법으로 마친다.
"""
function two_phase_isentropic_unorm(fluid::TwoPhaseFluid, entropy::Float64, p::Float64)
    lower = first(fluid.unorm)
    upper = last(fluid.unorm)
    residual_lower = two_phase_entropy(fluid, lower, p) - entropy
    residual_upper = two_phase_entropy(fluid, upper, p) - entropy
    if residual_lower >= 0
        return lower + residual_lower / (residual_lower - (two_phase_entropy(fluid, lower + 1e-3, p) - entropy)) * 1e-3
    end
    if residual_upper <= 0
        return upper - residual_upper / ((two_phase_entropy(fluid, upper, p) - entropy) -
            (two_phase_entropy(fluid, upper - 1e-3, p) - entropy)) * 1e-3
    end
    # s는 ũ에 단조 증가한다. 이분법 60번 (ũ 범위 3에서 3e-18).
    for k in 1:60
        middle = (lower + upper) / 2
        if two_phase_entropy(fluid, middle, p) > entropy
            upper = middle
        else
            lower = middle
        end
    end
    return (lower + upper) / 2
end

"""
    two_phase_isentropic_state(fluid, p_A, u_A, p_B) -> (u_2s, h_2s, ρ_2s)

포트 A 상태 (p_A, u_A)에서 p_B까지 등엔트로피 변화한 상태의 u, h = u + p v, ρ다. 이중수를 받는다.
ũ_2s는 s(ũ_2s, p_B) = s(ũ_A, p_A)의 해이고 미분은 음함수 정리 dũ_2s = (ds_A − ∂s/∂p dp_B)/(∂s/∂ũ)로 준다.
"""
@inline function two_phase_isentropic_state(fluid::TwoPhaseFluid, pressure_a, energy_a, pressure_b)
    unorm_a, _, _ = two_phase_normalized_energy(fluid, energy_a, pressure_a)
    entropy_a = two_phase_entropy(fluid, unorm_a, pressure_a)
    root = two_phase_isentropic_unorm(fluid, dual_value(entropy_a), dual_value(pressure_b))
    unorm_b = isentropic_unorm_dual(fluid, root, entropy_a, pressure_b)
    energy_b = two_phase_energy_from_normalized(fluid, unorm_b, pressure_b)
    volume_b = two_phase_specific_volume(fluid, unorm_b, pressure_b)
    return energy_b, energy_b + pressure_b * volume_b, 1 / volume_b
end

@inline isentropic_unorm_dual(fluid, root::Float64, entropy_a::Float64, pressure_b::Float64) = root

@inline function isentropic_unorm_dual(fluid, root::Float64, entropy_a, pressure_b)
    # 해 ũ*에서 s(ũ, p_B) − s_A를 이중수로 계산하면 Δ = ∂s/∂p dp_B − ds_A다. dũ = −Δ/(∂s/∂ũ).
    step = 1e-6
    slope = (two_phase_entropy(fluid, root + step, dual_value(pressure_b)) -
        two_phase_entropy(fluid, root - step, dual_value(pressure_b))) / (2step)
    mismatch = two_phase_entropy(fluid, root, pressure_b) - entropy_a
    return root - (mismatch - dual_value(mismatch)) / slope
end

"""
    two_phase_isentropic_total_work(fluid, area_a_m2, area_b_m2, pressure_a, energy_a, pressure_b, mass_flow)

A에서 B까지 등엔트로피 전엔탈피 변화 Δh_s [J/kg]다 (PC 탐침, PR 242).
ht = u + p v + (v ṁ / S)² / 2일 때 Δh_s = ht(u_2s, p_B) − ht(u_A, p_A)이고 s(u_2s, p_B) = s(u_A, p_A)다.
출구 속도는 실제 출구가 아니라 등엔트로피 상태의 비체적 v_2s로 계산한다. 압축이면 양수, 팽창이면 음수다.
"""
@inline function two_phase_isentropic_total_work(fluid::TwoPhaseFluid, area_a_m2, area_b_m2, pressure_a, energy_a,
        pressure_b, mass_flow)
    unorm_a, _, _ = two_phase_normalized_energy(fluid, energy_a, pressure_a)
    volume_a = two_phase_specific_volume(fluid, unorm_a, pressure_a)
    _, enthalpy_2s, density_2s = two_phase_isentropic_state(fluid, pressure_a, energy_a, pressure_b)
    inlet_velocity = mass_flow * volume_a / area_a_m2
    outlet_velocity = mass_flow / (density_2s * area_b_m2)
    inlet_total = energy_a + pressure_a * volume_a + inlet_velocity^2 / 2
    return enthalpy_2s + outlet_velocity^2 / 2 - inlet_total
end

# 포트 절점 (p, u)의 온도 [K]. 이중수를 받는다.
@inline function two_phase_port_temperature(fluid::TwoPhaseFluid, p, u)
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    return two_phase_temperature(fluid, unorm, p)
end

# 블록 안 입구 상태 u_in [J/kg]의 시작값 (과열 증기). PC simlog (PR 256): 2P 터보 기계 식은 포트 A 절점 u가 아니라
# 블록 안 입구 상태 u_in을 쓴다. u_in은 ht(u_in, p_A) + w = ht_I로 정해진다 (포트 A 대류 식만 절점 u를 쓴다).
const TWO_PHASE_MACHINE_INLET_ENERGY_START = 2.7e6

"""
    Turbine2P(; nominal_mass_flow_kg_s=0.48, nominal_pressure_ratio=2, efficiency=0.8, mechanical_efficiency=0.9,
              reference_pressure_Pa=101325, reference_temperature_K=373.15, area_A_m2=0.01, area_B_m2=0.01)

Simscape Turbine (2P), 해석 맵과 상수 효율. 포트는 (A 질량, A 에너지, B 질량, B 에너지, R, C)다
(Simscape LConn [A R], RConn [B C]). 식은 PC 탐침 24점 (PR 242)으로 확인했다.

- 입구 상태: 기계 식은 블록 안 입구 상태 u_in을 쓴다 (내부 미지수, ht(u_in, p_A) + w = ht_I, PC simlog PR 256).
- 보정 유량: ṁ_c = ṁ √(T_in / T_ref) / (p_A / p_ref), T_in은 (p_A, u_in)의 온도다.
- 유량 지도: ṁ_c = ṁ_n u / ((u² + ε²)^(1/4) √u_n), u = 1 − r⁻², u_n = 1 − r_n⁻², r = p_A / p_B, ε = 1e-3
  (터빈 (G)와 같은 매끈하게 하기, 탐침 r = 1.02에서 1.7e-4 차이로 확인).
- 일: w = η Δh_s (`two_phase_isentropic_total_work`, 팽창이라 음수). 에너지 Φ_A + Φ_B + ṁ w = 0.
- 축: P_shaft = −η_m ṁ w, R이 받는 토크 τ = −2 P_shaft / (ω + √(ω² + 4 ω₀²)), ω₀ = π/60 rad/s.
- 포트 대류는 2상 공통 식이고 나가는 흐름은 블록 안 전엔탈피 ht_I를 쓴다.
없음: 1-D·2-D 표 지도, 가변 노즐, 증기 검사.
"""
struct Turbine2P <: Component
    nominal_mass_flow_kg_s::Float64
    nominal_flow_factor::Float64
    efficiency::Float64
    mechanical_efficiency::Float64
    reference_pressure_Pa::Float64
    reference_temperature_K::Float64
    area_a_m2::Float64
    area_b_m2::Float64
    fluid::TwoPhaseFluid
end

function Turbine2P(; nominal_mass_flow_kg_s=0.48, nominal_pressure_ratio=2, efficiency=0.8, mechanical_efficiency=0.9,
        reference_pressure_Pa=101325, reference_temperature_K=373.15, area_A_m2=0.01, area_B_m2=0.01)
    nominal_ratio = positive_liquid_parameter(nominal_pressure_ratio, :nominal_pressure_ratio)
    if nominal_ratio <= 1
        throw(ArgumentError("nominal_pressure_ratio must be greater than 1"))
    end
    if efficiency <= 0 || efficiency > 1
        throw(ArgumentError("efficiency must be in (0, 1]"))
    end
    if mechanical_efficiency <= 0 || mechanical_efficiency > 1
        throw(ArgumentError("mechanical_efficiency must be in (0, 1]"))
    end
    flow = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    # ṁ_c = ṁ_n u / ((u² + ε²)^(1/4) √u_n)의 상수 ṁ_n / √u_n.
    nominal_u = 1 - nominal_ratio^-2
    return Turbine2P(flow, flow / sqrt(nominal_u), Float64(efficiency), Float64(mechanical_efficiency),
        positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa),
        positive_liquid_parameter(reference_temperature_K, :reference_temperature_K),
        positive_area_parameter(area_A_m2, :area_A_m2), positive_area_parameter(area_B_m2, :area_B_m2),
        DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::Turbine2P, port_parameters)
    return Turbine2P(component.nominal_mass_flow_kg_s, component.nominal_flow_factor, component.efficiency,
        component.mechanical_efficiency, component.reference_pressure_Pa, component.reference_temperature_K,
        component.area_a_m2, component.area_b_m2, port_parameters[1])
end

port_domains(::Turbine2P) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::Turbine2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::Turbine2P) = 5
is_linear(::Turbine2P) = false

# 시작값: ṁ = 공칭 유량, ht_I는 2상 공통 시작값, u_in은 과열 증기.
function initial_internals(component::Turbine2P)
    start = two_phase_two_port_start(component.fluid)
    start[1] = component.nominal_mass_flow_kg_s
    return [start; TWO_PHASE_MACHINE_INLET_ENERGY_START]
end

# 2상 터보 기계 공통 Newton 걸음 한도: 두 포트 공통 한도에 입구 u_in (내부 미지수 inlet) 한도를 더한다.
@inline function limit_two_phase_machine_step!(step, view, inlet)
    limit_two_phase_two_port_step!(step, view)
    clip_newton_step!(step, view.internals[inlet], TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    return nothing
end

function limit_newton_step!(component::Turbine2P, view, p, step)
    limit_two_phase_machine_step!(step, view, 5)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::Turbine2P, view, point, mode)
    fluid = component.fluid
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), view.internals[1],
        view.internals[2], view.internals[3], view.internals[4], view.internals[5], port_node(view, 5), port_node(view, 6))
    variables = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        across(point, view, 4), internal(point, view, 1), internal(point, view, 2), internal(point, view, 3),
        internal(point, view, 4), internal(point, view, 5), across(point, view, 5), across(point, view, 6)))
    pressure_a = variables[1]
    energy_a = variables[9]
    pressure_b = variables[3]
    mass_flow = variables[5]

    # 식 1: (ṁ_c − ṁ_c(r)) / ṁ_n = 0.
    temperature_a = two_phase_port_temperature(fluid, pressure_a, energy_a)  # (p_A, u_in)
    corrected_flow = mass_flow * sqrt(temperature_a / component.reference_temperature_K) *
        component.reference_pressure_Pa / pressure_a
    u = 1 - (pressure_b / pressure_a)^2
    map_flow = component.nominal_flow_factor * u / sqrt(sqrt(u^2 + TURBINE_FLOW_SMOOTHING^2))
    flow_law = (corrected_flow - map_flow) / component.nominal_mass_flow_kg_s

    # 식 2: Φ_A + Φ_B + ṁ w = 0, w = η Δh_s. 식 3, 4: 포트 대류 (나가는 흐름은 ht_I).
    work = component.efficiency * two_phase_isentropic_total_work(fluid, component.area_a_m2, component.area_b_m2,
        pressure_a, energy_a, pressure_b, mass_flow)
    fluid_power = mass_flow * work
    balance = variables[6] + variables[7] + fluid_power
    energy_port_a = two_phase_port_convection(fluid, component.area_a_m2, pressure_a, variables[2], mass_flow,
        variables[6], variables[8])
    energy_port_b = two_phase_port_convection(fluid, component.area_b_m2, pressure_b, variables[4], -mass_flow,
        variables[7], variables[8])
    # 식 5: 블록 안 입구 상태 ht(u_in, p_A) + w − ht_I = 0.
    inlet_law = two_phase_total_enthalpy(fluid, energy_a, pressure_a, mass_flow, component.area_a_m2) + work - variables[8]
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_law, balance, energy_port_a, energy_port_b, inlet_law))

    # 축: R이 받는 토크 τ (터빈이 축을 돌리면 음수), 케이스 C는 −τ.
    speed = variables[10] - variables[11]
    shaft_power = -component.mechanical_efficiency * fluid_power
    torque = -2 * shaft_power / (speed + sqrt(speed^2 + 4 * TURBINE_TORQUE_SPEED_RAD_S^2))
    for (port, flow) in ((5, torque), (6, -torque))
        row = port_node(view, port)
        if row == 0
            continue
        end
        stamp_dual_rows!(residual, jacobian, (row,), columns, (flow,))
    end
    return nothing
end

"""
    PositiveDisplacementCompressor2P(; displacement_m3_rev=130e-6, polytropic_exponent=1.2,
        nominal_volumetric_efficiency=0.95, nominal_pressure_ratio=5, mechanical_efficiency=0.9,
        area_A_m2=0.01, area_B_m2=0.01)

Simscape Positive-Displacement Compressor (2P), 배제 부피 지정, 해석 체적 효율, 폴리트로픽 모델.
포트는 (A 질량, A 에너지, B 질량, B 에너지, R, C)다 (Simscape LConn [A C], RConn [B R]).
식은 PC 탐침 (PR 242, 배제 부피 ×100, 입구 1 MPa 520 K 과열 증기)으로 확인했다 (유량 2e-5, 출구 온도 0.05 K).

- 입구 상태: 기계 식은 블록 안 입구 상태 u_in을 쓴다 (내부 미지수, ht(u_in, p_A) + w = ht_I, PC simlog PR 256).
  아래 v_A, T_A는 (p_A, u_in)의 값이다.
- 유량: ṁ v_A = η_v V ω / (2π). r = p_B / p_A.
- 체적 효율: η_v = 1 + C − C r^(1/n), C = (1 − η_v,n) / (r_n^(1/n) − 1).
- 출구 상태: T_2 = T_A r^((n−1)/n), u_2는 T(u_2, p_B) = T_2를 푸는 내부 미지수다.
- 일: w = ht(u_2, p_B) − ht(u_in, p_A), ht = u + p v + (v ṁ / S)² / 2. 에너지 Φ_A + Φ_B + ṁ w = 0.
- 축: R이 받는 부하 토크 τ = n / (n − 1) η_v p_A V (r^((n−1)/n) − 1) / (2π η_m) (기체 (G)와 같은 꼴).
없음: 공칭 유량으로 배제 부피 주기, 등엔트로피 모델, 표 효율, 증발·응축 온도 공칭 조건.
"""
struct PositiveDisplacementCompressor2P <: Component
    displacement_m3_rev::Float64
    polytropic_exponent::Float64
    volumetric_coefficient::Float64
    mechanical_efficiency::Float64
    area_a_m2::Float64
    area_b_m2::Float64
    fluid::TwoPhaseFluid
end

function PositiveDisplacementCompressor2P(; displacement_m3_rev=130e-6, polytropic_exponent=1.2,
        nominal_volumetric_efficiency=0.95, nominal_pressure_ratio=5, mechanical_efficiency=0.9,
        area_A_m2=0.01, area_B_m2=0.01)
    exponent = positive_liquid_parameter(polytropic_exponent, :polytropic_exponent)
    if exponent <= 1
        throw(ArgumentError("polytropic_exponent must be greater than 1"))
    end
    nominal_ratio = positive_liquid_parameter(nominal_pressure_ratio, :nominal_pressure_ratio)
    if nominal_ratio <= 1
        throw(ArgumentError("nominal_pressure_ratio must be greater than 1"))
    end
    if any(value -> value <= 0 || value > 1, (nominal_volumetric_efficiency, mechanical_efficiency))
        throw(ArgumentError("efficiencies must be in (0, 1]"))
    end
    coefficient = (1 - nominal_volumetric_efficiency) / (nominal_ratio^(1 / exponent) - 1)
    return PositiveDisplacementCompressor2P(positive_liquid_parameter(displacement_m3_rev, :displacement_m3_rev),
        exponent, coefficient, Float64(mechanical_efficiency), positive_area_parameter(area_A_m2, :area_A_m2),
        positive_area_parameter(area_B_m2, :area_B_m2), DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::PositiveDisplacementCompressor2P, port_parameters)
    return PositiveDisplacementCompressor2P(component.displacement_m3_rev, component.polytropic_exponent,
        component.volumetric_coefficient, component.mechanical_efficiency, component.area_a_m2, component.area_b_m2,
        port_parameters[1])
end

port_domains(::PositiveDisplacementCompressor2P) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::PositiveDisplacementCompressor2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::PositiveDisplacementCompressor2P) = 6
is_linear(::PositiveDisplacementCompressor2P) = false

# 출구 u_2의 시작값 [J/kg] (과열 증기). 2상 영역에서는 T(u, p)가 u에 따라 변하지 않아 온도 식이 특이해진다.
const POSITIVE_DISPLACEMENT_2P_OUTLET_ENERGY_START = 3e6

# 시작값: 2상 공통 (ṁ = 0, ht_I), 출구 u_2는 과열 증기.
function initial_internals(component::PositiveDisplacementCompressor2P)
    start = two_phase_two_port_start(component.fluid)
    return [start; POSITIVE_DISPLACEMENT_2P_OUTLET_ENERGY_START; TWO_PHASE_MACHINE_INLET_ENERGY_START]
end

function limit_newton_step!(component::PositiveDisplacementCompressor2P, view, p, step)
    limit_two_phase_machine_step!(step, view, 6)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PositiveDisplacementCompressor2P, view, point, mode)
    fluid = component.fluid
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), view.internals[1],
        view.internals[2], view.internals[3], view.internals[4], view.internals[5], view.internals[6],
        port_node(view, 5), port_node(view, 6))
    variables = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        across(point, view, 4), internal(point, view, 1), internal(point, view, 2), internal(point, view, 3),
        internal(point, view, 4), internal(point, view, 5), internal(point, view, 6), across(point, view, 5),
        across(point, view, 6)))
    pressure_a = variables[1]
    energy_a = variables[10]
    pressure_b = variables[3]
    mass_flow = variables[5]
    outlet_energy = variables[9]
    speed = variables[11] - variables[12]

    unorm_a, _, _ = two_phase_normalized_energy(fluid, energy_a, pressure_a)
    volume_a = two_phase_specific_volume(fluid, unorm_a, pressure_a)
    temperature_a = two_phase_temperature(fluid, unorm_a, pressure_a)
    exponent = component.polytropic_exponent
    pressure_ratio = pressure_b / pressure_a
    coefficient = component.volumetric_coefficient
    volumetric_efficiency = 1 + coefficient - coefficient * pressure_ratio^(1 / exponent)
    displacement = component.displacement_m3_rev
    # 식 1: (ṁ v_A − η_v V ω / (2π)) / (V × 1 rev/s).
    flow_law = (mass_flow * volume_a - volumetric_efficiency * displacement * speed / (2pi)) / displacement

    # 식 5: 출구 온도 (T(u_2, p_B) − T_2) / T_2.
    compression = pressure_ratio^((exponent - 1) / exponent)
    outlet_temperature = temperature_a * compression
    unorm_2, _, _ = two_phase_normalized_energy(fluid, outlet_energy, pressure_b)
    temperature_law = (two_phase_temperature(fluid, unorm_2, pressure_b) - outlet_temperature) / outlet_temperature
    volume_2 = two_phase_specific_volume(fluid, unorm_2, pressure_b)

    # 식 2–4: 에너지 수지와 포트 대류.
    inlet_total = energy_a + pressure_a * volume_a + (mass_flow * volume_a / component.area_a_m2)^2 / 2
    outlet_total = outlet_energy + pressure_b * volume_2 + (mass_flow * volume_2 / component.area_b_m2)^2 / 2
    fluid_power = mass_flow * (outlet_total - inlet_total)
    balance = variables[6] + variables[7] + fluid_power
    energy_port_a = two_phase_port_convection(fluid, component.area_a_m2, pressure_a, variables[2], mass_flow,
        variables[6], variables[8])
    energy_port_b = two_phase_port_convection(fluid, component.area_b_m2, pressure_b, variables[4], -mass_flow,
        variables[7], variables[8])
    # 식 6: 블록 안 입구 상태 ht(u_in, p_A) + w − ht_I = 0 (w = outlet_total − inlet_total).
    inlet_law = outlet_total - variables[8]
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_law, balance, energy_port_a, energy_port_b, temperature_law, inlet_law))

    # 축: R이 받는 부하 토크, 케이스 C는 반대.
    torque = exponent / (exponent - 1) * volumetric_efficiency * pressure_a * displacement * (compression - 1) /
             (2pi * component.mechanical_efficiency)
    for (port, flow) in ((5, torque), (6, -torque))
        row = port_node(view, port)
        if row == 0
            continue
        end
        stamp_dual_rows!(residual, jacobian, (row,), columns, (flow,))
    end
    return nothing
end

# 2P 압축기 지도의 속도 매끈하게 하기 폭 ε (PC 탐침 PR 256).
const TWO_PHASE_COMPRESSOR_SPEED_SMOOTHING = 0.01

# P(Ñ, n) = Ñ (Ñ² + ε²)^((n − 1)/2): Ñ^n을 Ñ = 0 근처에서 매끈하게 한 것 (PC 탐침 PR 256).
@inline two_phase_compressor_speed_power(speed, exponent) =
    speed * (speed^2 + TWO_PHASE_COMPRESSOR_SPEED_SMOOTHING^2)^((exponent - 1) / 2)

"""
    two_phase_compressor_map_pressure(compressor, normalized_speed, normalized_flow)

2P 압축기 속도선 p̃ = P(Ñ, a b) + 2 Ñ_e k ln z, z = 1 − (m̃ − P(Ñ, b)) / k다.
P(Ñ, n) = Ñ (Ñ² + 0.01²)^((n − 1)/2), 기울기의 Ñ_e = √(Ñ² + 0.01²)다 (PC 탐침 PR 256, 160점 5e-12).
초크 너머 (z < 1e-3)는 기체 압축기처럼 ln z를 접선으로 늘인다.
"""
@inline function two_phase_compressor_map_pressure(compressor::CompressorG, normalized_speed, normalized_flow)
    smoothed_speed = sqrt(normalized_speed^2 + TWO_PHASE_COMPRESSOR_SPEED_SMOOTHING^2)
    spread = compressor.speed_line_spread
    roundness = compressor.speed_line_roundness
    spine = two_phase_compressor_speed_power(normalized_speed, compressor.spine_shape * spread)
    log_argument = 1 - (normalized_flow - two_phase_compressor_speed_power(normalized_speed, spread)) / roundness
    smallest = COMPRESSOR_CHOKE_LOG_FLOOR
    log_value = dual_value(log_argument) > smallest ? log(log_argument) :
                log(smallest) + (log_argument - smallest) / smallest
    return spine + 2 * smoothed_speed * roundness * log_value
end

"""
    two_phase_compressor_efficiency(compressor, normalized_flow, normalized_pressure)

2P 압축기 등엔트로피 효율이다. 해석식 η = η_max (1 − C|X|^c − D|m̃/m̃₀ − 1|^d) ≥ η_min,
X = p̃ / ((m̃ + 0.01) (m̃² + 0.01²)^((e − 2)/2)) − m̃, e = a + Δa (PC 탐침 PR 256, 41점 2e-15).
m̃ ≤ 0이면 η_min이다.
"""
@inline function two_phase_compressor_efficiency(compressor::CompressorG, normalized_flow, normalized_pressure)
    if !compressor.analytical_efficiency
        return one(normalized_flow) * compressor.efficiency
    end
    if dual_value(normalized_flow) <= 0
        return one(normalized_flow) * compressor.minimum_efficiency
    end
    smoothing = TWO_PHASE_COMPRESSOR_SPEED_SMOOTHING
    denominator = (normalized_flow + smoothing) *
                  (normalized_flow^2 + smoothing^2)^((compressor.efficiency_exponent - 2) / 2)
    offset = normalized_pressure / denominator - normalized_flow
    along = normalized_flow / compressor.best_mass_flow - 1
    value = compressor.maximum_efficiency * (1 - compressor.orthogonal_gradient * abs(offset)^compressor.orthogonal_flatness -
                                             compressor.spine_gradient * abs(along)^compressor.spine_flatness)
    if dual_value(value) < compressor.minimum_efficiency
        return one(normalized_flow) * compressor.minimum_efficiency
    end
    return value
end

"""
    Compressor2P(; design_speed_rpm=25000, design_pressure_ratio=2.2, design_mass_flow_kg_s=0.2,
                 efficiency_spec=:analytical, efficiency=0.8, maximum_efficiency=0.887, minimum_efficiency=0.5,
                 maximum_efficiency_mass_flow_kg_s=0.19, maximum_efficiency_pressure_ratio=2.1, spine_shape=1.5,
                 speed_line_spread=5, speed_line_roundness=0.03, orthogonal_flatness=3, spine_flatness=4,
                 orthogonal_gradient=15, spine_gradient=1, reference_pressure_Pa=101325,
                 reference_temperature_K=373.15, mechanical_efficiency=0.9, area_A_m2=0.01, area_B_m2=0.01)

Simscape Compressor (2P), 해석 지도. 포트는 (A 질량, A 에너지, B 질량, B 에너지, R, C)다
(Simscape LConn [A C], RConn [B R]). 매개변수는 [`CompressorG`](@ref)와 같다.
지도와 효율 식은 PC Simscape 탐침 (PR 256)에서 찾은 꼴이다 (`two_phase_compressor_map_pressure`,
`two_phase_compressor_efficiency`: 탐침 160점 유량 잔차 5e-12, 41점 효율 2e-15).

- 입구 상태: 기계 식은 블록 안 입구 상태 u_in을 쓴다 (내부 미지수, ht(u_in, p_A) + w = ht_I, PC simlog PR 256).
- 보정값: T_in은 (p_A, u_in)의 온도, ṁ_c = ṁ √(T_in / T_ref) p_ref / p_A, N_c = N / √(T_in / T_ref).
- 일: w = Δh_s / η (`two_phase_isentropic_total_work`). 에너지 Φ_A + Φ_B + ṁ w = 0.
- 축: τ = ṁ w / (η_m ω), N_c < 0.03 N_D이면 τ = 0.
없음: 표 지도, 서지 검사, 증기 검사.
"""
struct Compressor2P <: Component
    map::CompressorG
    area_a_m2::Float64
    area_b_m2::Float64
    fluid::TwoPhaseFluid
end

function Compressor2P(; design_speed_rpm=25000, design_pressure_ratio=2.2, design_mass_flow_kg_s=0.2,
        efficiency_spec=:analytical, efficiency=0.8, maximum_efficiency=0.887, minimum_efficiency=0.5,
        maximum_efficiency_mass_flow_kg_s=0.19, maximum_efficiency_pressure_ratio=2.1, spine_shape=1.5,
        speed_line_spread=5, speed_line_roundness=0.03, orthogonal_flatness=3, spine_flatness=4,
        orthogonal_gradient=15, spine_gradient=1, reference_pressure_Pa=101325, reference_temperature_K=373.15,
        mechanical_efficiency=0.9, area_A_m2=0.01, area_B_m2=0.01)
    map = CompressorG(; design_speed_rpm, design_pressure_ratio, design_mass_flow_kg_s, efficiency_spec, efficiency,
        maximum_efficiency, minimum_efficiency, maximum_efficiency_mass_flow_kg_s, maximum_efficiency_pressure_ratio,
        spine_shape, speed_line_spread, speed_line_roundness, orthogonal_flatness, spine_flatness, orthogonal_gradient,
        spine_gradient, reference_pressure_Pa, reference_temperature_K, mechanical_efficiency, area_A_m2, area_B_m2)
    return Compressor2P(map, map.area_a_m2, map.area_b_m2, DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::Compressor2P, port_parameters)
    return Compressor2P(component.map, component.area_a_m2, component.area_b_m2, port_parameters[1])
end

port_domains(::Compressor2P) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::Compressor2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::Compressor2P) = 5
is_linear(::Compressor2P) = false

# 시작값: ṁ = 설계 유량.
function initial_internals(component::Compressor2P)
    start = two_phase_two_port_start(component.fluid)
    start[1] = component.map.design_mass_flow_kg_s
    return [start; TWO_PHASE_MACHINE_INLET_ENERGY_START]
end

function limit_newton_step!(component::Compressor2P, view, p, step)
    limit_two_phase_machine_step!(step, view, 5)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::Compressor2P, view, point, mode)
    fluid = component.fluid
    map = component.map
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), view.internals[1],
        view.internals[2], view.internals[3], view.internals[4], view.internals[5], port_node(view, 5), port_node(view, 6))
    variables = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        across(point, view, 4), internal(point, view, 1), internal(point, view, 2), internal(point, view, 3),
        internal(point, view, 4), internal(point, view, 5), across(point, view, 5), across(point, view, 6)))
    pressure_a = variables[1]
    energy_a = variables[9]
    pressure_b = variables[3]
    mass_flow = variables[5]
    speed = variables[10] - variables[11]

    # 식 1: p̃ − p̃(m̃, Ñ).
    temperature_ratio = sqrt(two_phase_port_temperature(fluid, pressure_a, energy_a) / map.reference_temperature_K)
    normalized_speed = speed / temperature_ratio / map.design_speed_rad_s
    normalized_flow = mass_flow * temperature_ratio * map.reference_pressure_Pa / pressure_a / map.design_mass_flow_kg_s
    normalized_pressure = (pressure_b / pressure_a - 1) / (map.design_pressure_ratio - 1)
    flow_law = normalized_pressure - two_phase_compressor_map_pressure(map, normalized_speed, normalized_flow)

    # 식 2–4: w = Δh_s / η, 에너지 수지, 포트 대류.
    efficiency = two_phase_compressor_efficiency(map, normalized_flow, normalized_pressure)
    work = two_phase_isentropic_total_work(fluid, component.area_a_m2, component.area_b_m2, pressure_a, energy_a,
        pressure_b, mass_flow) / efficiency
    fluid_power = mass_flow * work
    balance = variables[6] + variables[7] + fluid_power
    energy_port_a = two_phase_port_convection(fluid, component.area_a_m2, pressure_a, variables[2], mass_flow,
        variables[6], variables[8])
    energy_port_b = two_phase_port_convection(fluid, component.area_b_m2, pressure_b, variables[4], -mass_flow,
        variables[7], variables[8])
    # 식 5: 블록 안 입구 상태 ht(u_in, p_A) + w − ht_I = 0.
    inlet_law = two_phase_total_enthalpy(fluid, energy_a, pressure_a, mass_flow, component.area_a_m2) + work - variables[8]
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_law, balance, energy_port_a, energy_port_b, inlet_law))

    # 축: R이 받는 부하 토크, 케이스 C는 반대.
    torque = zero(fluid_power)
    if dual_value(normalized_speed) >= COMPRESSOR_SPEED_THRESHOLD
        torque = fluid_power / map.mechanical_efficiency / speed
    end
    for (port, flow) in ((5, torque), (6, -torque))
        row = port_node(view, port)
        if row == 0
            continue
        end
        stamp_dual_rows!(residual, jacobian, (row,), columns, (flow,))
    end
    return nothing
end
