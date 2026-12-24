# 작업 312p: Fuel Cell (ee_lib/Sources), Electrolyzer (ee_lib/Sources).
#
# 식 출처: MathWorks 문서 (fuelcell, electrolyzer)와 PC Simscape 측정 (docs/problems/312p-pc-probe.md, 블록 원본은 열지 않음).
# 문서와 다른 점, 문서에 없는 상수는 PC 측정을 따랐다. Battery의 Fuel Cell Equivalent Circuit (fuel_cell.jl)과 다른 블록이다.

const EE_GAS_CONSTANT = 8.3145
const EE_FUEL_CELL_FARADAY = 96485.0
const EE_ATMOSPHERE_PA = 101325.0

"""
    FuelCell(; fidelity=:detailed, open_circuit_voltage_V=65, tafel_slope_V=0.024, internal_resistance_Ohm=0.078,
        exchange_current_A=0.3, collapse_current_A=225, cells=65, stacks=10, nominal_hydrogen_pressure_Pa=1.5e5,
        nominal_oxygen_pressure_Pa=1e5, hydrogen_fraction=0.99, oxygen_fraction=0.21, vapor_fraction=0.01,
        activation_delay=false, dynamic_resistance_Ohm=0.005, time_constant_s=10, nominal_temperature_K=338.15,
        thermal_mass_J_K=30000, initial_temperature_K=nominal_temperature_K)

Fuel Cell (ee_lib)다. 포트 `:simplified`면 (+, −), `:detailed`면 (+, −, H). i는 + 단자에서 나가는 전류다. 블록 안
이상 다이오드 때문에 i ≥ 0이다 (i = 0이면 단자 전압 ≥ stacks·E(0)). 단자 전압 = stacks · E (E는 스택 하나의 전압).

Simplified (`:simplified`): E = Eoc − N A ln(i/i0) − r_i i − v_d. i < i0에서도 로그 그대로 (Simscape와 같음).

Detailed (`:detailed`): 입력 [p_연료 [Pa 절대], p_공기 [Pa 절대], q_연료 [m³/s], q_공기 [m³/s]], T = H 포트 온도.

    N_t = N·stacks,   U_H2 = R T N_t i/(2F p_f q_f x_H2),   U_O2 = R T N_t i/(4F p_a q_a x_O2)
    P_H2 = p_f/atm · x_H2 (1 − U_H2/2),   P_O2 = p_a/atm · x_O2 (1 − U_O2/2)
    E0 = Eoc + N R/(2F) [T ln(P_H2 √P_O2) − T_nom ln(P_H2,nom √P_O2,nom)]   (공칭 분압은 공칭 압력·x, 이용률 0)
    T > 373.15 K: E0 −= N R T/(2F) ln(P_w),   P_w = p_a/atm · x_w (1 + U_O2)
    E_act = N A (T/T_nom) ln(max(i/i0, 1)),   E_conc = −N R T/(2F) ln(1 − i/i_max)
    i_max = min(i_collapse, 2F p_f q_f x_H2/(R T N_t), 4F p_a q_a x_O2/(R T N_t))
    E = E0 − E_act − r_i i − E_conc − v_d

연료·공기 한계 이상이면 E = 0 (Simscape처럼 오류 없음, 그때 소산 전력의 E_conc 자리는 Eoc − N R T_nom/(2F) ln(P_H2,nom
√P_O2,nom)). 붕괴 전류 이상도 E = 0으로 둔다 (Simscape는 오류로 멈춤).

활성화 지연 (`activation_delay=true`): τ dv_d/dt = R_d i − v_d, v_d(0) = 0. 아니면 v_d = 0.

열 (Detailed): stacks · C dT/dt = P + Q_H,   P = stacks · i (E_act + r_i i + E_conc) + v_d²/R_d.
출력: Simplified [소산 전력 i (N A ln(i/i0) + r_i i) + v_d²/R_d], Detailed [P, 배기 q_f − 1.24824e-7 N_t i [m³/s],
물 9.33672e-8 N_t i [kg/s]].
"""
struct FuelCell <: Component
    detailed::Bool
    open_circuit_voltage_V::Float64
    tafel_slope_V::Float64
    internal_resistance_Ohm::Float64
    exchange_current_A::Float64
    collapse_current_A::Float64
    cells::Float64
    stacks::Float64
    nominal_log_pressure::Float64
    hydrogen_fraction::Float64
    oxygen_fraction::Float64
    vapor_fraction::Float64
    activation_delay::Bool
    dynamic_resistance_Ohm::Float64
    time_constant_s::Float64
    nominal_temperature_K::Float64
    thermal_mass_J_K::Float64
    initial_temperature_K::Float64
end

function FuelCell(; fidelity=:detailed, open_circuit_voltage_V=65, tafel_slope_V=0.024, internal_resistance_Ohm=0.078,
        exchange_current_A=0.3, collapse_current_A=225, cells=65, stacks=10, nominal_hydrogen_pressure_Pa=1.5e5,
        nominal_oxygen_pressure_Pa=1e5, hydrogen_fraction=0.99, oxygen_fraction=0.21, vapor_fraction=0.01,
        activation_delay=false, dynamic_resistance_Ohm=0.005, time_constant_s=10, nominal_temperature_K=338.15,
        thermal_mass_J_K=30000, initial_temperature_K=nominal_temperature_K)
    if fidelity ∉ (:simplified, :detailed)
        throw(ArgumentError("fidelity must be :simplified or :detailed"))
    end
    for (value, name) in ((hydrogen_fraction, :hydrogen_fraction), (oxygen_fraction, :oxygen_fraction),
                          (vapor_fraction, :vapor_fraction))
        if value <= 0 || value > 1
            throw(ArgumentError("$name must be in (0, 1]"))
        end
    end
    hydrogen = ee_positive_parameter(nominal_hydrogen_pressure_Pa, :nominal_hydrogen_pressure_Pa) /
               EE_ATMOSPHERE_PA * hydrogen_fraction
    oxygen = ee_positive_parameter(nominal_oxygen_pressure_Pa, :nominal_oxygen_pressure_Pa) /
             EE_ATMOSPHERE_PA * oxygen_fraction
    return FuelCell(fidelity === :detailed, ee_positive_parameter(open_circuit_voltage_V, :open_circuit_voltage_V),
        ee_positive_parameter(tafel_slope_V, :tafel_slope_V),
        ee_nonnegative_parameter(internal_resistance_Ohm, :internal_resistance_Ohm),
        ee_positive_parameter(exchange_current_A, :exchange_current_A),
        ee_positive_parameter(collapse_current_A, :collapse_current_A), ee_positive_parameter(cells, :cells),
        ee_positive_parameter(stacks, :stacks), log(hydrogen * sqrt(oxygen)), Float64(hydrogen_fraction),
        Float64(oxygen_fraction), Float64(vapor_fraction), Bool(activation_delay),
        ee_positive_parameter(dynamic_resistance_Ohm, :dynamic_resistance_Ohm),
        ee_positive_parameter(time_constant_s, :time_constant_s),
        ee_positive_parameter(nominal_temperature_K, :nominal_temperature_K),
        ee_positive_parameter(thermal_mass_J_K, :thermal_mass_J_K),
        ee_positive_parameter(initial_temperature_K, :initial_temperature_K))
end

port_domains(component::FuelCell) = component.detailed ? (Electrical, Electrical, Thermal) : (Electrical, Electrical)
component_inputs(component::FuelCell) = component.detailed ? 4 : 0
component_outputs(component::FuelCell) = component.detailed ? 3 : 1
component_states(component::FuelCell) = Int(component.activation_delay) + Int(component.detailed)
component_internals(component::FuelCell) = component.detailed ? 2 : 1
is_linear(::FuelCell) = false
# 온도 상태는 H 포트 온도를 정한다 (온도원에 이으면 종속 상태, `ThermalMass`와 같음).
momentum_states(component::FuelCell) = component.detailed ? (component_states(component),) : ()

function initial_states(component::FuelCell)
    values = Float64[]
    if component.activation_delay
        push!(values, 0.0)
    end
    if component.detailed
        push!(values, component.initial_temperature_K)
    end
    return values
end

ee_fuel_cell_delay_V(component::FuelCell, view, point) = component.activation_delay ? state(point, view, 1) : 0.0

function ee_fuel_cell_temperature_K(component::FuelCell, view, point)
    return state(point, view, component_states(component))
end

# Simplified: 내부 미지수 x = ln(i/i0) (i > 0 항상). Detailed: 내부 미지수 i.
function ee_fuel_cell_current_A(component::FuelCell, view, point)
    value = internal(point, view, 1)
    return component.detailed ? value : component.exchange_current_A * exp(value)
end

"""
    ee_fuel_cell_detailed(component, i, T, inputs) -> (E, 활성화, 농도 자리, 굶음)

Detailed 스택 전압 E (v_d 빼기 전)와 소산 전력에 쓰는 E_act, E_conc를 돌려준다.
"""
function ee_fuel_cell_detailed(component::FuelCell, current_A, temperature_K, fuel_Pa, air_Pa, fuel_m3_s, air_m3_s)
    N = component.cells
    total = N * component.stacks
    scale = EE_GAS_CONSTANT * temperature_K * total
    hydrogen_limit = 2 * EE_FUEL_CELL_FARADAY * fuel_Pa * fuel_m3_s * component.hydrogen_fraction / scale
    oxygen_limit = 4 * EE_FUEL_CELL_FARADAY * air_Pa * air_m3_s * component.oxygen_fraction / scale
    activation = N * component.tafel_slope_V * temperature_K / component.nominal_temperature_K *
                 log(max(current_A / component.exchange_current_A, 1.0))
    gas_limit = min(hydrogen_limit, oxygen_limit)
    limit = min(component.collapse_current_A, gas_limit)
    if current_A >= limit
        starved = component.open_circuit_voltage_V - N * EE_GAS_CONSTANT * component.nominal_temperature_K /
                  (2 * EE_FUEL_CELL_FARADAY) * component.nominal_log_pressure
        return 0.0, activation, starved
    end
    hydrogen_use = current_A / hydrogen_limit
    oxygen_use = current_A / oxygen_limit
    hydrogen = fuel_Pa / EE_ATMOSPHERE_PA * component.hydrogen_fraction * (1 - hydrogen_use / 2)
    oxygen = air_Pa / EE_ATMOSPHERE_PA * component.oxygen_fraction * (1 - oxygen_use / 2)
    factor = N * EE_GAS_CONSTANT / (2 * EE_FUEL_CELL_FARADAY)
    open_V = component.open_circuit_voltage_V +
             factor * (temperature_K * log(hydrogen * sqrt(oxygen)) -
                       component.nominal_temperature_K * component.nominal_log_pressure)
    if temperature_K > 373.15
        vapor = air_Pa / EE_ATMOSPHERE_PA * component.vapor_fraction * (1 + oxygen_use)
        open_V -= factor * temperature_K * log(vapor)
    end
    concentration = -factor * temperature_K * log(1 - current_A / limit)
    voltage = open_V - activation - component.internal_resistance_Ohm * current_A - concentration
    return voltage, activation, concentration
end

function ee_fuel_cell_inputs(component::FuelCell, view, point)
    return input(point, view, 1), input(point, view, 2), input(point, view, 3), input(point, view, 4)
end

# 스택 전압 E (v_d 포함)와 소산 전력.
function ee_fuel_cell_voltage(component::FuelCell, view, point, current_A)
    delay_V = ee_fuel_cell_delay_V(component, view, point)
    delay_power = component.activation_delay ? delay_V^2 / component.dynamic_resistance_Ohm : 0.0
    if component.detailed
        temperature_K = ee_fuel_cell_temperature_K(component, view, point)
        voltage, activation, concentration = ee_fuel_cell_detailed(component, current_A, temperature_K,
            ee_fuel_cell_inputs(component, view, point)...)
        if voltage != 0.0
            voltage -= delay_V
        end
        power = component.stacks * current_A *
                (activation + component.internal_resistance_Ohm * current_A + concentration) + delay_power
        return voltage, power
    end
    loss = component.cells * component.tafel_slope_V * log(current_A / component.exchange_current_A) +
           component.internal_resistance_Ohm * current_A
    voltage = component.open_circuit_voltage_V - loss - delay_V
    return voltage, current_A * loss + delay_power
end

@inline function evaluate!(residual, jacobian, component::FuelCell, view, point, mode)
    # 전류는 + (포트 1)에서 밖으로 나가 − (포트 2)로 들어온다.
    if component.detailed
        current_A = internal(point, view, 1)
        add_flow!(residual, view, 1, -current_A)
        add_flow!(residual, view, 2, current_A)
        stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)
        # 이상 다이오드: i ≥ 0, g = v − stacks·E(i) ≥ 0, i g = 0. Fischer–Burmeister 식
        # φ = i + g − √(i² + g²) = 0으로 푼다 (g는 1 Ω로 나눠 A로 둔다).
        voltage, _ = ee_fuel_cell_voltage(component, view, point, max(current_A, 0.0))
        gap = (across(point, view, 1) - across(point, view, 2)) - component.stacks * voltage
        step = 1e-7 * max(1.0, abs(current_A))
        shifted, _ = ee_fuel_cell_voltage(component, view, point, max(current_A + step, 0.0))
        gap_slope = -component.stacks * (shifted - voltage) / step
        radius = sqrt(current_A^2 + gap^2)
        weight_i = radius > 0 ? 1 - current_A / radius : 1.0
        weight_g = radius > 0 ? 1 - gap / radius : 1.0
        add_equation!(residual, view, 1, current_A + gap - radius)
        add_jacobian!(jacobian, view.internals[1], view.internals[1], weight_i + weight_g * gap_slope)
        add_jacobian!(jacobian, view.internals[1], port_node(view, 1), weight_g)
        add_jacobian!(jacobian, view.internals[1], port_node(view, 2), -weight_g)
        # 열 포트: H 온도 = 상태 T, 내부 미지수 2 = H로 들어오는 열.
        heat_W = internal(point, view, 2)
        add_flow!(residual, view, 3, heat_W)
        add_jacobian!(jacobian, port_node(view, 3), view.internals[2], 1.0)
        add_equation!(residual, view, 2, across(point, view, 3) - ee_fuel_cell_temperature_K(component, view, point))
        add_jacobian!(jacobian, view.internals[2], port_node(view, 3), 1.0)
        return nothing
    end
    current_A = ee_fuel_cell_current_A(component, view, point)
    add_flow!(residual, view, 1, -current_A)
    add_flow!(residual, view, 2, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -current_A)
    voltage, _ = ee_fuel_cell_voltage(component, view, point, current_A)
    # v − stacks (Eoc − N A x − r_i i0 e^x − v_d) = 0.
    add_equation!(residual, view, 1, (across(point, view, 1) - across(point, view, 2)) - component.stacks * voltage)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1],
        component.stacks * (component.cells * component.tafel_slope_V + component.internal_resistance_Ohm * current_A))
    return nothing
end

@inline function state_derivatives!(dx, component::FuelCell, view, point, mode)
    current_A = max(ee_fuel_cell_current_A(component, view, point), 0.0)
    if component.activation_delay
        dx[view.states[1]] = (component.dynamic_resistance_Ohm * current_A - state(point, view, 1)) /
                             component.time_constant_s
    end
    if component.detailed
        _, power = ee_fuel_cell_voltage(component, view, point, current_A)
        dx[view.states[component_states(component)]] = (power + internal(point, view, 2)) /
                                                        (component.stacks * component.thermal_mass_J_K)
    end
    return nothing
end

@inline function component_outputs!(y, component::FuelCell, view, point, mode)
    current_A = max(ee_fuel_cell_current_A(component, view, point), 0.0)
    _, power = ee_fuel_cell_voltage(component, view, point, current_A)
    y[view.outputs[1]] = power
    if component.detailed
        total = component.cells * component.stacks
        y[view.outputs[2]] = input(point, view, 3) - 1.24824e-7 * total * current_A
        y[view.outputs[3]] = 9.33672e-8 * total * current_A
    end
    return nothing
end

# ---------------------------------------------------------------------------------------------------------------
# Electrolyzer.

# 대기압 물 밀도 [kg/m³], 273.15 ~ 373.15 K, 10 K 간격 (공개 값, NIST/IAPWS). 범위 밖은 직선으로 늘인다.
const EE_WATER_DENSITY_T_K = collect(273.15:10.0:373.15)
const EE_WATER_DENSITY_KG_M3 = [999.84, 999.70, 998.21, 995.65, 992.22, 988.04, 983.20, 977.76, 971.79, 965.31, 958.35]
const EE_WATER_MOLAR_MASS = 18.0153e-3
const EE_HYDROGEN_MOLAR_MASS = 2.0159e-3
const EE_FUEL_CELL_FARADAY_ELECTROLYZER = 96485.3

# 직선 보간과 끝 구간 외삽은 nonlinear_inductor.jl의 `ee_linear_extrapolate`를 쓴다.

struct EEElectrolyzerRecord
    on::Bool
    purge_volume_m3::Float64
    # purge 부피의 기준 몰 비 (처음 e^(−pH0), 잡을 때마다 그때의 c).
    reference_ratio::Float64
    # 동적 pH에서 ρ(pH)가 0까지 내려가 전류가 멈춘 상태.
    collapsed::Bool
end

# 동적 pH에서 전류를 0으로 두는 저항률 [Ω·m]. Simscape는 ρ가 0을 지나 R_T < 0이 되면 i = 0이다. 0 바로 앞에서 i가
# 1/ρ로 커지므로 이 값에서 멈춘다 (멈추는 pH 차이 ≈ 이 값/(dρ/dpH) ≈ 1e-5).
const EE_ELECTROLYZER_COLLAPSE_OHM_M = 0.1

"""
    Electrolyzer(; ph_model=:constant, resistance_Ohm=10, area_m2=0.04, distance_m=0.01, cells=50, initial_ph=0,
        constant_ph=6, ph_vector=[5, 5.5, 6, 6.5, 7], resistivity_MOhm_cm=[0.2, 0.75, 2.5, 8, 18.2],
        efficiency_temperature_K=[273, 298, 323, 348, 373], efficiency=ones(5))

Electrolyzer (ee_lib)다. 포트 (+, −), 입력 [purge, 물 부피 V [m³], 물 온도 T [K]], 출력 [purge 부피 [m³], pH,
수소 [kg/s], 소비한 물 [kg/s]] (Simscape는 g/s). i는 +로 들어가는 전류다. Simscape 블록 식을 그대로 따른다
(PC 측정, docs/problems/312p-pc-probe.md 4절). 이 식은 단자 전력 v·i를 보존하지 않는다.

    1/R_T = 1/R + A/(ρ x),   ρ = ρ(pH) [MΩ·cm → Ω·m] (pH_vec, ρ_vec 직선, 밖은 늘임)
    P_E = v²/R_T,   ΔG = 285830 − 48700 T/298
    i = F/(e_V N_A) η(T) max(P_E − ΔG, 0)          (v의 부호를 보지 않음, η는 T_vec 직선, 밖은 늘임)
    수소 = cells M_H2 i/(2F),   물 = cells M_H2O i/(2F)
    dn/dt = (1 − purge) i/F (`:dynamic`) 또는 i/F (`:constant`),   n(0) = 0
    c = n M_H2O/(ρ_w(T) V),   pH = −ln(max(c, 1e-3))  (자연로그)
    ρ: `:constant`는 ρ(constant_ph), `:dynamic`은 ρ(pH 출력)

purge 부피: purge가 0.5를 넘는 순간 V (c/c_ref − 1)을 잡아 두고, purge가 0.5 아래면 0 (t = 0부터 켜져 있으면 0).
c_ref는 처음 e^(−pH0)이고, 잡을 때마다 그때의 c로 바뀐다 (PC 기록 el_dyn_purge에서 찾음).
동적 pH에서 ρ(pH)가 0.1 Ω·m까지 내려가면 전류는 0이 되고 그대로 멈춘다 (Simscape: ρ < 0이면 R_T < 0, i = 0).
물 밀도 ρ_w(T)는 공개 값 표 (10 K 간격) 직선 보간이다. Simscape 표와 373.15 K에서 0.45 kg/m³ 다르다 (PC 측정).
"""
struct Electrolyzer <: Component
    dynamic::Bool
    resistance_Ohm::Float64
    area_m2::Float64
    distance_m::Float64
    cells::Float64
    initial_ph::Float64
    constant_resistivity_Ohm_m::Float64
    ph_vector::Vector{Float64}
    resistivity_Ohm_m::Vector{Float64}
    efficiency_temperature_K::Vector{Float64}
    efficiency::Vector{Float64}
    memory::Vector{EEElectrolyzerRecord}
end

function Electrolyzer(; ph_model=:constant, resistance_Ohm=10, area_m2=0.04, distance_m=0.01, cells=50, initial_ph=0,
        constant_ph=6, ph_vector=[5, 5.5, 6, 6.5, 7], resistivity_MOhm_cm=[0.2, 0.75, 2.5, 8, 18.2],
        efficiency_temperature_K=[273, 298, 323, 348, 373], efficiency=ones(5))
    if ph_model ∉ (:constant, :dynamic)
        throw(ArgumentError("ph_model must be :constant or :dynamic"))
    end
    ph = Float64.(collect(ph_vector))
    resistivity = 1e4 .* Float64.(collect(resistivity_MOhm_cm))
    temperatures = Float64.(collect(efficiency_temperature_K))
    efficiencies = Float64.(collect(efficiency))
    if length(ph) != length(resistivity) || length(ph) < 2 || any(diff(ph) .<= 0)
        throw(ArgumentError("ph_vector must be increasing and match resistivity_MOhm_cm"))
    end
    if length(temperatures) != length(efficiencies) || length(temperatures) < 2 || any(diff(temperatures) .<= 0)
        throw(ArgumentError("efficiency_temperature_K must be increasing and match efficiency"))
    end
    return Electrolyzer(ph_model === :dynamic, ee_nonnegative_parameter(resistance_Ohm, :resistance_Ohm),
        ee_positive_parameter(area_m2, :area_m2), ee_positive_parameter(distance_m, :distance_m),
        ee_positive_parameter(cells, :cells), finite_electrical_parameter(initial_ph, :initial_ph),
        ee_linear_extrapolate(ph, resistivity, Float64(constant_ph)), ph, resistivity, temperatures, efficiencies,
        [EEElectrolyzerRecord(false, 0.0, exp(-Float64(initial_ph)), false)])
end

port_domains(::Electrolyzer) = (Electrical, Electrical)
component_inputs(::Electrolyzer) = 3
component_outputs(::Electrolyzer) = 4
component_states(::Electrolyzer) = 1
component_internals(::Electrolyzer) = 1
initial_states(::Electrolyzer) = [0.0]
is_linear(::Electrolyzer) = false
component_guards(::Electrolyzer) = 2
guard_directions(::Electrolyzer) = (1, 1)
initial_mode(::Electrolyzer) = 1

# 수소 이온과 물의 몰 비 c, pH.
function ee_electrolyzer_ph(component::Electrolyzer, view, point)
    ions = state(point, view, 1)
    volume = input(point, view, 2)
    temperature_K = input(point, view, 3)
    density = ee_linear_extrapolate(EE_WATER_DENSITY_T_K, EE_WATER_DENSITY_KG_M3, temperature_K)
    ratio = ions * EE_WATER_MOLAR_MASS / (density * volume)
    return ratio, -log(max(ratio, 1e-3))
end

function ee_electrolyzer_resistivity(component::Electrolyzer, view, point)
    if component.dynamic
        return ee_linear_extrapolate(component.ph_vector, component.resistivity_Ohm_m,
            ee_electrolyzer_ph(component, view, point)[2])
    end
    return component.constant_resistivity_Ohm_m
end

# i = k η max(v²/R_T − ΔG, 0)와 ∂i/∂v.
function ee_electrolyzer_current(component::Electrolyzer, view, point, mode)
    if component.memory[mode].collapsed
        return 0.0, 0.0
    end
    voltage = across(point, view, 1) - across(point, view, 2)
    temperature_K = input(point, view, 3)
    resistivity = ee_electrolyzer_resistivity(component, view, point)
    conductance = component.area_m2 / (resistivity * component.distance_m) +
                  (component.resistance_Ohm > 0 ? 1 / component.resistance_Ohm : Inf)
    gibbs = 285830 - 48700 * temperature_K / 298
    scale = EE_FUEL_CELL_FARADAY_ELECTROLYZER / (1.602e-19 * 6.022e23) *
            ee_linear_extrapolate(component.efficiency_temperature_K, component.efficiency, temperature_K)
    excess = voltage^2 * conductance - gibbs
    if excess <= 0
        return 0.0, 0.0
    end
    return scale * excess, scale * 2 * voltage * conductance
end


@inline function evaluate!(residual, jacobian, component::Electrolyzer, view, point, mode)
    current_A = internal(point, view, 1)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    value, slope = ee_electrolyzer_current(component, view, point, mode)
    add_equation!(residual, view, 1, current_A - value)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], 1.0)
    add_jacobian!(jacobian, view.internals[1], port_node(view, 1), -slope)
    add_jacobian!(jacobian, view.internals[1], port_node(view, 2), slope)
    return nothing
end

@inline function state_derivatives!(dx, component::Electrolyzer, view, point, mode)
    current_A = internal(point, view, 1)
    factor = component.dynamic ? 1 - input(point, view, 1) : 1.0
    dx[view.states[1]] = factor * current_A / EE_FUEL_CELL_FARADAY_ELECTROLYZER
    return nothing
end

@inline function guards!(values, component::Electrolyzer, view, point, mode)
    purge = input(point, view, 1)
    record = component.memory[mode]
    values[view.guards[1]] = record.on ? 0.5 - purge : purge - 0.5
    values[view.guards[2]] = component.dynamic && !record.collapsed ?
        EE_ELECTROLYZER_COLLAPSE_OHM_M - ee_electrolyzer_resistivity(component, view, point) : -1.0
    return nothing
end

function next_mode(component::Electrolyzer, mode, guard, view, point)
    record = component.memory[mode]
    if guard == 2
        push!(component.memory, EEElectrolyzerRecord(record.on, record.purge_volume_m3, record.reference_ratio, true))
    elseif record.on
        push!(component.memory, EEElectrolyzerRecord(false, 0.0, record.reference_ratio, record.collapsed))
    elseif point.t > 0
        ratio, _ = ee_electrolyzer_ph(component, view, point)
        volume = input(point, view, 2) * (ratio / record.reference_ratio - 1)
        push!(component.memory, EEElectrolyzerRecord(true, volume, ratio, record.collapsed))
    else
        push!(component.memory, EEElectrolyzerRecord(true, 0.0, record.reference_ratio, record.collapsed))
    end
    return length(component.memory)
end

@inline function component_outputs!(y, component::Electrolyzer, view, point, mode)
    current_A = internal(point, view, 1)
    _, ph = ee_electrolyzer_ph(component, view, point)
    record = component.memory[mode]
    y[view.outputs[1]] = record.on ? record.purge_volume_m3 : 0.0
    y[view.outputs[2]] = ph
    rate = component.cells * current_A / (2 * EE_FUEL_CELL_FARADAY_ELECTROLYZER)
    y[view.outputs[3]] = EE_HYDROGEN_MOLAR_MASS * rate
    y[view.outputs[4]] = EE_WATER_MOLAR_MASS * rate
    return nothing
end
