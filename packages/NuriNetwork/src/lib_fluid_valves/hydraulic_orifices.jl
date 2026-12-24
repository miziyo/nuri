# 유압 (Simscape Fluids (Hydraulics)) 오리피스 블록 9개를 정의한다.
# 압력은 계기 압력 p [Pa], 유량은 A에서 B로 흐르는 부피 유량 q [m³/s]다.
# 난류-층류 전이 식은 `hydraulic_orifice_flow`다 (기본: 압력비 B_lam, 또는 임계 레이놀즈 수 Re_cr).
# 가변 오리피스의 열림 h = x₀ + o x다. x [m]는 입력 (조절 부재 변위), x₀는 시작 열림, o = ±1은 열림 방향이다.

"""
    hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)

유압 오리피스의 C_d (> 0)와 층류 전이 설정을 검사한다 (`orifice_laminar_parameters`).
"""
function hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    discharge_coefficient = positive_valve_parameter(discharge_coefficient, :discharge_coefficient)
    laminar_spec, laminar_pressure_ratio, critical_reynolds =
        orifice_laminar_parameters(laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds
end

# 면적 S로 유압 오리피스 유량을 더한다.
@inline function evaluate_hydraulic_area!(residual, jacobian, component, view, point, area_m2)
    flow_m3_s, slope_a, slope_b = hydraulic_orifice_flow(component.fluid, area_m2,
        component.discharge_coefficient, component.laminar_spec,
        component.laminar_pressure_ratio, component.critical_reynolds, across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, flow_m3_s, slope_a, slope_b)
end

"""
    FixedOrificeH(; area_m2=1e-4, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

면적 S [m²]가 일정한 유압 오리피스: q = C_d S √(2/ρ) Δp/(Δp² + p_cr²)^(1/4). 검사: S, C_d, Re_cr > 0.
"""
struct FixedOrificeH <: Component
    area_m2::Float64
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

function FixedOrificeH(; area_m2=1e-4, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    area_m2 = positive_valve_parameter(area_m2, :area_m2)
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return FixedOrificeH(area_m2, discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds,
        DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::FixedOrificeH, port_parameters) = replace_valve_fluid(component, port_parameters[1])
port_domains(::FixedOrificeH) = (Hydraulic, Hydraulic)
is_linear(::FixedOrificeH) = false

@inline function evaluate!(residual, jacobian, component::FixedOrificeH, view, point, mode)
    return evaluate_hydraulic_area!(residual, jacobian, component, view, point, component.area_m2)
end

"""
    VariableOrificeH(; parameterization=:maximum_area, maximum_area_m2=5e-5, maximum_opening_m=5e-4,
        leakage_area_m2=1e-12, initial_opening_m=0, opening_orientation=:positive, opening_table_m=[0, 5e-4],
        area_table_m2=[1e-12, 5e-5], pressure_drop_table_Pa=[-1e6, 1e6], flow_table_m3_s=[0 0; -1e-4 1e-4],
        extrapolation=:linear, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

입력 x [m]로 열리는 유압 오리피스. 열림 h = x₀ + o x다.

- `:maximum_area`: h ≤ 0이면 S = S_leak, 0 < h < h_max이면 S = S_leak + S_max h/h_max, h ≥ h_max이면 S_leak + S_max.
- `:area_table`: S = max(T(h), S_leak).
- `:flow_table`: q = T(h, Δp) (2차원 표).

검사: S_max, h_max, S_leak, C_d, Re_cr > 0, 표 격자점 증가.
"""
struct VariableOrificeH <: Component
    parameterization::Symbol
    maximum_area_m2::Float64
    maximum_opening_m::Float64
    leakage_area_m2::Float64
    initial_opening_m::Float64
    orientation::Float64
    opening_table_m::Vector{Float64}
    area_table_m2::Vector{Float64}
    pressure_drop_table_Pa::Vector{Float64}
    flow_table_m3_s::Matrix{Float64}
    extrapolation::Symbol
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

function VariableOrificeH(; parameterization=:maximum_area, maximum_area_m2=5e-5, maximum_opening_m=5e-4,
        leakage_area_m2=1e-12, initial_opening_m=0, opening_orientation=:positive, opening_table_m=[0, 5e-4],
        area_table_m2=[1e-12, 5e-5], pressure_drop_table_Pa=[-1e6, 1e6], flow_table_m3_s=[0 0; -1e-4 1e-4],
        extrapolation=:linear, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    parameterization = liquid_choice(parameterization, :parameterization, (:maximum_area, :area_table, :flow_table))
    maximum_area_m2 = positive_valve_parameter(maximum_area_m2, :maximum_area_m2)
    maximum_opening_m = positive_valve_parameter(maximum_opening_m, :maximum_opening_m)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    initial_opening_m = valve_parameter(initial_opening_m, :initial_opening_m)
    orientation = orientation_sign(opening_orientation)
    extrapolation = table_extrapolation(extrapolation)
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    opening_m = Float64[0.0, 1.0]
    area_values_m2 = Float64[leakage_area_m2, leakage_area_m2]
    drops_Pa = Float64[-1.0, 1.0]
    flows_m3_s = zeros(2, 2)
    if parameterization === :area_table
        opening_m, area_values_m2 = valve_table(opening_table_m, area_table_m2, :area_table_m2)
    end
    if parameterization === :flow_table
        opening_m, drops_Pa, flows_m3_s = flow_table_parameters(opening_table_m, pressure_drop_table_Pa,
            flow_table_m3_s)
    end
    return VariableOrificeH(parameterization, maximum_area_m2, maximum_opening_m, leakage_area_m2, initial_opening_m,
        orientation, opening_m, area_values_m2, drops_Pa, flows_m3_s, extrapolation, discharge_coefficient,
        laminar_spec, laminar_pressure_ratio, critical_reynolds, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::VariableOrificeH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::VariableOrificeH) = (Hydraulic, Hydraulic)
component_inputs(::VariableOrificeH) = 1
is_linear(::VariableOrificeH) = false

"""
    variable_orifice_h_area(component, opening_m)

열림 h [m]에서 Variable Orifice의 면적 S [m²]를 반환한다 (`:maximum_area`, `:area_table`).
"""
function variable_orifice_h_area(component::VariableOrificeH, opening_m)
    if component.parameterization === :area_table
        area_m2, _ = table_value(component.opening_table_m, component.area_table_m2, opening_m,
            component.extrapolation)
        return max(area_m2, component.leakage_area_m2)
    end
    clipped_m = min(max(opening_m, 0.0), component.maximum_opening_m)
    return component.leakage_area_m2 + component.maximum_area_m2 * clipped_m / component.maximum_opening_m
end

@inline function evaluate!(residual, jacobian, component::VariableOrificeH, view, point, mode)
    opening_m = component.initial_opening_m + component.orientation * input(point, view, 1)
    if component.parameterization === :flow_table
        flow_m3_s, flow_slope = table_value_2d(component.opening_table_m, component.pressure_drop_table_Pa,
            component.flow_table_m3_s, opening_m, across_difference(point, view), component.extrapolation)
        return evaluate_liquid_flow!(residual, jacobian, view, flow_m3_s, flow_slope, -flow_slope)
    end
    area_m2 = variable_orifice_h_area(component, opening_m)
    return evaluate_hydraulic_area!(residual, jacobian, component, view, point, area_m2)
end

"""
    FixedOrificeEmpiricalH(; pressure_drop_table_Pa=[-1e6, 0, 1e6], flow_table_m3_s=[-1e-3, 0, 1e-3],
        extrapolation=:linear)

압력차-유량 표로 정한 오리피스: q = T(Δp) (선형 보간). 검사: 격자점 2개 이상, 엄격히 증가.
"""
struct FixedOrificeEmpiricalH <: Component
    pressure_drop_table_Pa::Vector{Float64}
    flow_table_m3_s::Vector{Float64}
    extrapolation::Symbol
end

function FixedOrificeEmpiricalH(; pressure_drop_table_Pa=[-1e6, 0, 1e6], flow_table_m3_s=[-1e-3, 0, 1e-3],
        extrapolation=:linear)
    drops_Pa, flows_m3_s = valve_table(pressure_drop_table_Pa, flow_table_m3_s, :flow_table_m3_s)
    extrapolation = table_extrapolation(extrapolation)
    return FixedOrificeEmpiricalH(drops_Pa, flows_m3_s, extrapolation)
end

port_domains(::FixedOrificeEmpiricalH) = (Hydraulic, Hydraulic)
is_linear(::FixedOrificeEmpiricalH) = false

@inline function evaluate!(residual, jacobian, component::FixedOrificeEmpiricalH, view, point, mode)
    flow_m3_s, slope = table_value(component.pressure_drop_table_Pa, component.flow_table_m3_s,
        across_difference(point, view), component.extrapolation)
    return evaluate_liquid_flow!(residual, jacobian, view, flow_m3_s, slope, -slope)
end

"""
    FixedOrificeWithFluidInertiaH(; area_m2=1e-4, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12,
        length_m=0.01, initial_flow_rate_m3_s=0)

유체 관성이 있는 고정 오리피스. 유량 q (상태)에 대해

    p_A − p_B = p_o(q) + (ρ L/S) dq/dt

L [m]은 오리피스 길이, p_o(q)는 오리피스 식 q = K p_o/(p_o² + p_cr²)^(1/4) (K = C_d S √(2/ρ))의 역함수다.
w = p_o²로 두면 w² = a (w + p_cr²), a = (q/K)⁴이므로

    p_o = sign(q) √w,  w = (a + √(a² + 4 a p_cr²))/2

검사: S, L, C_d, Re_cr > 0.
"""
struct FixedOrificeWithFluidInertiaH <: Component
    area_m2::Float64
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    length_m::Float64
    initial_flow_rate_m3_s::Float64
    fluid::HydraulicFluid
end

function FixedOrificeWithFluidInertiaH(; area_m2=1e-4, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12,
        length_m=0.01, initial_flow_rate_m3_s=0)
    area_m2 = positive_valve_parameter(area_m2, :area_m2)
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    length_m = positive_valve_parameter(length_m, :length_m)
    initial_flow_rate_m3_s = valve_parameter(initial_flow_rate_m3_s, :initial_flow_rate_m3_s)
    return FixedOrificeWithFluidInertiaH(area_m2, discharge_coefficient, laminar_spec, laminar_pressure_ratio,
        critical_reynolds, length_m, initial_flow_rate_m3_s, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::FixedOrificeWithFluidInertiaH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::FixedOrificeWithFluidInertiaH) = (Hydraulic, Hydraulic)
component_states(::FixedOrificeWithFluidInertiaH) = 1
initial_states(component::FixedOrificeWithFluidInertiaH) = [component.initial_flow_rate_m3_s]

"""
    inverse_orifice_drop(component::FixedOrificeWithFluidInertiaH, pressure_a_Pa, pressure_b_Pa, flow_m3_s)

유압 오리피스 식을 거꾸로 풀어 유량 q [m³/s]를 내는 압력 강하 p_o [Pa]를 반환한다.
전이 압력 p_cr는 `hydraulic_orifice_flow`와 같다 (압력비 방식이면 두 포트 압력으로 정한다).
"""
function inverse_orifice_drop(component::FixedOrificeWithFluidInertiaH, pressure_a_Pa, pressure_b_Pa, flow_m3_s)
    fluid = component.fluid
    gain = component.discharge_coefficient * component.area_m2 * sqrt(2 / fluid.density_kg_m3)
    if component.laminar_spec === :pressure_ratio
        mean_absolute_Pa = (pressure_a_Pa + pressure_b_Pa + 2 * HYDRAULIC_ATMOSPHERIC_PRESSURE_PA) / 2
        critical_Pa = mean_absolute_Pa * (1 - component.laminar_pressure_ratio)
    else
        velocity_scale = component.critical_reynolds * fluid.kinematic_viscosity_m2_s / component.discharge_coefficient
        critical_Pa = π / 4 * velocity_scale^2 * fluid.density_kg_m3 / (2 * component.area_m2)
    end
    # a = (q/K)⁴, w = p_o²는 w² − a w − a p_cr² = 0의 양의 근이다.
    scaled = (flow_m3_s / gain)^4
    squared_drop = (scaled + sqrt(scaled^2 + 4 * scaled * critical_Pa^2)) / 2
    return sign(flow_m3_s) * sqrt(squared_drop)
end

@inline function evaluate!(residual, jacobian, component::FixedOrificeWithFluidInertiaH, view, point, mode)
    # q = x₁ (전도도 0의 흐름량 저장형).
    return evaluate_through_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::FixedOrificeWithFluidInertiaH, view, point, mode)
    inertance = component.fluid.density_kg_m3 * component.length_m / component.area_m2
    orifice_drop_Pa = inverse_orifice_drop(component, across(point, view, 1), across(point, view, 2),
        state(point, view, 1))
    dx[view.states[1]] = (across_difference(point, view) - orifice_drop_Pa) / inertance
    return nothing
end

"""
    AnnularOrificeH(; radius_m=1e-2, clearance_m=1e-5, length_m=1e-2, eccentricity_ratio=0)

좁은 고리 틈의 층류 유량: q = π R c³ (1 + 3/2 ε²)/(6 μ L) Δp, μ = ρ ν.
R [m]은 구멍 반지름, c [m]는 반지름 틈, L [m]는 길이, ε는 편심비 (0 ≤ ε ≤ 1)다. 검사: R, c, L > 0.
"""
struct AnnularOrificeH <: Component
    radius_m::Float64
    clearance_m::Float64
    length_m::Float64
    eccentricity_ratio::Float64
    fluid::HydraulicFluid
end

"""
    eccentricity_parameter(value)

편심비 ε를 검사한다 (0 ≤ ε ≤ 1).
"""
function eccentricity_parameter(value)
    ratio = valve_parameter(value, :eccentricity_ratio)
    if ratio < 0 || ratio > 1
        throw(ArgumentError("eccentricity_ratio must be in [0, 1]"))
    end
    return ratio
end

function AnnularOrificeH(; radius_m=1e-2, clearance_m=1e-5, length_m=1e-2, eccentricity_ratio=0)
    radius_m = positive_valve_parameter(radius_m, :radius_m)
    clearance_m = positive_valve_parameter(clearance_m, :clearance_m)
    length_m = positive_valve_parameter(length_m, :length_m)
    eccentricity_ratio = eccentricity_parameter(eccentricity_ratio)
    return AnnularOrificeH(radius_m, clearance_m, length_m, eccentricity_ratio, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::AnnularOrificeH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::AnnularOrificeH) = (Hydraulic, Hydraulic)
is_linear(::AnnularOrificeH) = true

@inline function evaluate!(residual, jacobian, component::AnnularOrificeH, view, point, mode)
    fluid = component.fluid
    dynamic_viscosity_Pa_s = fluid.density_kg_m3 * fluid.kinematic_viscosity_m2_s
    eccentricity_factor = 1 + 1.5 * component.eccentricity_ratio^2
    conductance = π * component.radius_m * component.clearance_m^3 * eccentricity_factor /
        (6 * dynamic_viscosity_Pa_s * component.length_m)
    return evaluate_dissipator!(residual, jacobian, view, point, conductance)
end

"""
    JournalBearingPressureFedH(; diameter_m=0.05, clearance_m=5e-5, length_m=0.04, groove_width_m=0.01,
        eccentricity_ratio=0)

가운데 원주 홈으로 기름을 넣는 미끄럼 베어링의 누설. 홈 양쪽 랜드 (길이 (L − w)/2) 두 개가 병렬인 좁은 고리 틈이다.

    q = 2 π D c³ (1 + 3/2 ε²)/(12 μ (L − w)/2) Δp = π D c³ (1 + 3/2 ε²)/(3 μ (L − w)) Δp

D [m] 축 지름, c [m] 반지름 틈, L [m] 베어링 길이, w [m] 홈 폭이다. 검사: D, c, L > 0, 0 ≤ w < L, 0 ≤ ε ≤ 1.
"""
struct JournalBearingPressureFedH <: Component
    diameter_m::Float64
    clearance_m::Float64
    land_length_m::Float64
    eccentricity_ratio::Float64
    fluid::HydraulicFluid
end

function JournalBearingPressureFedH(; diameter_m=0.05, clearance_m=5e-5, length_m=0.04, groove_width_m=0.01,
        eccentricity_ratio=0)
    diameter_m = positive_valve_parameter(diameter_m, :diameter_m)
    clearance_m = positive_valve_parameter(clearance_m, :clearance_m)
    length_m = positive_valve_parameter(length_m, :length_m)
    groove_width_m = nonnegative_valve_parameter(groove_width_m, :groove_width_m)
    if groove_width_m >= length_m
        throw(ArgumentError("groove_width_m must be less than length_m"))
    end
    eccentricity_ratio = eccentricity_parameter(eccentricity_ratio)
    return JournalBearingPressureFedH(diameter_m, clearance_m, length_m - groove_width_m, eccentricity_ratio,
        DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::JournalBearingPressureFedH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::JournalBearingPressureFedH) = (Hydraulic, Hydraulic)
is_linear(::JournalBearingPressureFedH) = true

@inline function evaluate!(residual, jacobian, component::JournalBearingPressureFedH, view, point, mode)
    fluid = component.fluid
    dynamic_viscosity_Pa_s = fluid.density_kg_m3 * fluid.kinematic_viscosity_m2_s
    eccentricity_factor = 1 + 1.5 * component.eccentricity_ratio^2
    conductance = π * component.diameter_m * component.clearance_m^3 * eccentricity_factor /
        (3 * dynamic_viscosity_Pa_s * component.land_length_m)
    return evaluate_dissipator!(residual, jacobian, view, point, conductance)
end

"""
    OrificeVariableAreaRoundHolesH(; hole_diameter_m=5e-3, hole_count=6, leakage_area_m2=1e-12,
        initial_opening_m=0, opening_orientation=:positive, discharge_coefficient=0.6, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

스풀이 지름 d인 둥근 구멍 n개를 h = x₀ + o x만큼 여는 오리피스: S = n S_hole(h) + S_leak (`round_hole_area`).
"""
struct OrificeVariableAreaRoundHolesH <: Component
    hole_diameter_m::Float64
    hole_count::Int
    leakage_area_m2::Float64
    initial_opening_m::Float64
    orientation::Float64
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

function OrificeVariableAreaRoundHolesH(; hole_diameter_m=5e-3, hole_count=6, leakage_area_m2=1e-12,
        initial_opening_m=0, opening_orientation=:positive, discharge_coefficient=0.6, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    hole_diameter_m = positive_valve_parameter(hole_diameter_m, :hole_diameter_m)
    hole_count = hole_count_parameter(hole_count)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    initial_opening_m = valve_parameter(initial_opening_m, :initial_opening_m)
    orientation = orientation_sign(opening_orientation)
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return OrificeVariableAreaRoundHolesH(hole_diameter_m, hole_count, leakage_area_m2, initial_opening_m, orientation,
        discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::OrificeVariableAreaRoundHolesH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::OrificeVariableAreaRoundHolesH) = (Hydraulic, Hydraulic)
component_inputs(::OrificeVariableAreaRoundHolesH) = 1
is_linear(::OrificeVariableAreaRoundHolesH) = false

@inline function evaluate!(residual, jacobian, component::OrificeVariableAreaRoundHolesH, view, point, mode)
    opening_m = component.initial_opening_m + component.orientation * input(point, view, 1)
    area_m2 = component.hole_count * round_hole_area(component.hole_diameter_m, opening_m) + component.leakage_area_m2
    return evaluate_hydraulic_area!(residual, jacobian, component, view, point, area_m2)
end

"""
    OrificeVariableAreaSlotH(; slot_width_m=1e-2, leakage_area_m2=1e-12, initial_opening_m=0,
        opening_orientation=:positive, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

폭 b인 직사각형 슬롯: h = x₀ + o x > 0이면 S = b h + S_leak, 아니면 S_leak다.
"""
struct OrificeVariableAreaSlotH <: Component
    slot_width_m::Float64
    leakage_area_m2::Float64
    initial_opening_m::Float64
    orientation::Float64
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

function OrificeVariableAreaSlotH(; slot_width_m=1e-2, leakage_area_m2=1e-12, initial_opening_m=0,
        opening_orientation=:positive, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    slot_width_m = positive_valve_parameter(slot_width_m, :slot_width_m)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    initial_opening_m = valve_parameter(initial_opening_m, :initial_opening_m)
    orientation = orientation_sign(opening_orientation)
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return OrificeVariableAreaSlotH(slot_width_m, leakage_area_m2, initial_opening_m, orientation,
        discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::OrificeVariableAreaSlotH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::OrificeVariableAreaSlotH) = (Hydraulic, Hydraulic)
component_inputs(::OrificeVariableAreaSlotH) = 1
is_linear(::OrificeVariableAreaSlotH) = false

@inline function evaluate!(residual, jacobian, component::OrificeVariableAreaSlotH, view, point, mode)
    opening_m = component.initial_opening_m + component.orientation * input(point, view, 1)
    area_m2 = component.slot_width_m * max(opening_m, 0.0) + component.leakage_area_m2
    return evaluate_hydraulic_area!(residual, jacobian, component, view, point, area_m2)
end

"""
    VariableOrificeBetweenRoundHolesH(; hole_diameter_m=5e-3, leakage_area_m2=1e-12, initial_opening_m=0,
        opening_orientation=:positive, discharge_coefficient=0.6, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

지름 d가 같은 두 둥근 구멍 (슬리브와 케이스)의 겹침 오리피스. 겹침 h = x₀ + o x에서
S = `round_holes_area`(d, h) + S_leak다 (h = d에 대해 대칭, 세 점을 잇는 직선).
"""
struct VariableOrificeBetweenRoundHolesH <: Component
    hole_diameter_m::Float64
    leakage_area_m2::Float64
    initial_opening_m::Float64
    orientation::Float64
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

function VariableOrificeBetweenRoundHolesH(; hole_diameter_m=5e-3, leakage_area_m2=1e-12, initial_opening_m=0,
        opening_orientation=:positive, discharge_coefficient=0.6, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    hole_diameter_m = positive_valve_parameter(hole_diameter_m, :hole_diameter_m)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    initial_opening_m = valve_parameter(initial_opening_m, :initial_opening_m)
    orientation = orientation_sign(opening_orientation)
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return VariableOrificeBetweenRoundHolesH(hole_diameter_m, leakage_area_m2, initial_opening_m, orientation,
        discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::VariableOrificeBetweenRoundHolesH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::VariableOrificeBetweenRoundHolesH) = (Hydraulic, Hydraulic)
component_inputs(::VariableOrificeBetweenRoundHolesH) = 1
is_linear(::VariableOrificeBetweenRoundHolesH) = false

"""
    round_holes_area(diameter_m, opening_m)

같은 지름 d의 두 구멍이 h만큼 겹친 면적이다. h = d에 대해 좌우 대칭 (l = d − |d − h|)이고, 겹침 0, d/2, d의
세 점 면적을 직선으로 잇는다 (PC Simscape 비교, 작업 175):

    S(0) = 0,  S(d/2) = S_overlap(r, r, d/2),  S(d) = π d²/4
"""
function round_holes_area(diameter_m, opening_m)
    overlap_m = diameter_m - abs(diameter_m - opening_m)
    if overlap_m <= 0
        return 0.0
    end
    radius_m = diameter_m / 2
    half_m = diameter_m / 2
    half_area_m2 = circle_overlap_area(radius_m, radius_m, half_m)
    if overlap_m <= half_m
        return half_area_m2 * overlap_m / half_m
    end
    return half_area_m2 + (π * diameter_m^2 / 4 - half_area_m2) * (overlap_m - half_m) / half_m
end

@inline function evaluate!(residual, jacobian, component::VariableOrificeBetweenRoundHolesH, view, point, mode)
    opening_m = component.initial_opening_m + component.orientation * input(point, view, 1)
    area_m2 = round_holes_area(component.hole_diameter_m, opening_m) + component.leakage_area_m2
    return evaluate_hydraulic_area!(residual, jacobian, component, view, point, area_m2)
end
