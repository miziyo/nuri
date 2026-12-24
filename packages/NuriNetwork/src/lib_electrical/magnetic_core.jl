# 작업 312r: Magnetic Core (ee_lib/Passive/Magnetic Core).
#
# 식 출처: MathWorks 문서 (magneticcore, 매개변수 기본값, Jiles-Atherton 식)와 PC Simscape 측정
# (docs/problems/312r-pc-probe.md 1절: 기울기 규칙 max(S, P), 손실의 이동 평균, 맴돌이 계수, 열; 블록 원본은 열지 않음).

# 반전 또는 손실 표본의 기록. W = (W_h, W_e), dW = 그 시각 도함수.
struct EEMagneticCoreRecord
    t::Float64
    hysteresis_J::Float64
    eddy_J::Float64
    hysteresis_W::Float64
    eddy_W::Float64
    direction::Int
    reversal_slope::Float64
    next_sample_s::Float64
    parent::Int
    start::Bool
end

"""
    MagneticCore(; parameterization=:jiles_atherton, path_length_m=0.032, area_m2=1.6e-5, remanence_T=0.68,
        coercivity_A_m=151, saturation_flux_density_T=1.25, saturation_field_A_m=3000, bh_fields_A_m, bh_densities_T,
        saturation_magnetization_A_m=1e6, shape_A_m=82,
        interdomain_coupling=1e-4, reversible_coefficient=0.1, bulk_coupling_A_m=200, eddy=false,
        lamination_thickness_m=1e-4, resistivity_Ohm_m=1.03e-7, geometry_coefficient=6, averaging_period_s=1e-3,
        averaging_samples=32, thermal=false, thermal_mass_J_K=2, initial_temperature_K=293.15,
        eddy_regularization=1e-7)

Simscape Electrical Magnetic Core다. 포트 (N, S[, H]). 자속 φ는 N으로 들어가 S로 나간다.
mmf = l H, φ = A B, B = μ₀ (H_m + M). 상태는 H_m [A/m], M [A/m], 손실 적분 W_h, W_e [J], (열이면 T [K]).

    H = H_m + K_e dB/dt,   K_e = d²/(2βρ)   (맴돌이를 끄면 K_e는 작은 `eddy_regularization`)
    M_an = M_s (coth(H_e/a) − a/H_e),   H_e = H_m + α M,   M_irr = (M − c M_an)/(1 − c),   u = δ (M_an − M_irr)
    S = [(1 − c) u/(k − α u) + c dM_an/dH_e] / (1 − α c dM_an/dH_e),   dM/dH_m = max(S, P)
    dB/dt = (H − H_m)/K_e,   dH_m/dt = (dB/dt) / (μ₀ (1 + dM/dH_m)),   dM/dt = (dM/dH_m) dH_m/dt

δ는 dH_m/dt의 부호이고, P는 δ가 바뀌는 순간의 |S| (새 δ)이며 다음 반전까지 일정하다 (시작은 δ = +1, P = 0).
모드는 반전과 손실 표본의 기록 번호다.

손실 (V = l A): P_h = max(0, (1/T_a) ∫_(t−T_a)^t H_m dB V), P_e = (1/T_a) ∫_(t−T_a)^t K_e (dB/dt)² V (t ≤ T_a이면 0).
창 적분의 지난 값은 T_a에 `averaging_samples`번 남긴 표본의 3차 Hermite 보간이다. 열이면 C dT/dt = P_h + P_e + Q_H이고
H 포트 온도는 T다 (자기 특성은 온도에 따라 변하지 않는다).

출력: [H = mmf/l [A/m], B [T], M [A/m], P_h [W], P_e [W]].

매개변수화 (세 방식 모두 같은 JA 모델이다, PC 측정):
- `:jiles_atherton` (기본, 312r과 같음): JA 값 (M_s, a, α, c, k)을 직접 준다.
- `:magnetic_characteristics`: 데이터시트 B_r, H_c, B_m, H_m에서 JA 값을 맞춘다 (`ee_core_fit_characteristics`).
- `:bh_curve`: 포화 고리의 내려가는 가지 B(H) 표에서 JA 값을 맞춘다 (`ee_core_fit_bh_curve`).
Simscape도 수치 최적화로 맞추지만 기준을 알 수 없어 (맞춘 고리가 목표 B_r, H_c를 지나지도 않는다) Nuri는 자기 기준으로
맞춘다. 그래서 두 방식의 JA 값은 Simscape와 다르다 (docs/reports/312s).
"""
struct MagneticCore <: Component
    path_length_m::Float64
    area_m2::Float64
    saturation_magnetization_A_m::Float64
    shape_A_m::Float64
    interdomain_coupling::Float64
    reversible_coefficient::Float64
    bulk_coupling_A_m::Float64
    eddy::Bool
    eddy_coefficient::Float64
    averaging_period_s::Float64
    averaging_samples::Int
    thermal::Bool
    thermal_mass_J_K::Float64
    initial_temperature_K::Float64
    memory::Vector{EEMagneticCoreRecord}
end

function MagneticCore(; parameterization=:jiles_atherton, path_length_m=0.032, area_m2=1.6e-5,
        remanence_T=0.68, coercivity_A_m=151, saturation_flux_density_T=1.25, saturation_field_A_m=3000,
        bh_fields_A_m=EE_CORE_DEFAULT_BH_FIELDS_A_M, bh_densities_T=EE_CORE_DEFAULT_BH_DENSITIES_T,
        saturation_magnetization_A_m=1e6, shape_A_m=82,
        interdomain_coupling=1e-4, reversible_coefficient=0.1, bulk_coupling_A_m=200, eddy=false,
        lamination_thickness_m=1e-4, resistivity_Ohm_m=1.03e-7, geometry_coefficient=6, averaging_period_s=1e-3,
        averaging_samples=32, thermal=false, thermal_mass_J_K=2, initial_temperature_K=293.15,
        eddy_regularization=1e-7)
    if parameterization == :magnetic_characteristics
        saturation_magnetization_A_m, shape_A_m, interdomain_coupling, reversible_coefficient, bulk_coupling_A_m =
            ee_core_fit_characteristics(remanence_T, coercivity_A_m, saturation_flux_density_T, saturation_field_A_m)
    elseif parameterization == :bh_curve
        saturation_magnetization_A_m, shape_A_m, interdomain_coupling, reversible_coefficient, bulk_coupling_A_m =
            ee_core_fit_bh_curve(bh_fields_A_m, bh_densities_T)
    elseif parameterization != :jiles_atherton
        throw(ArgumentError("parameterization must be :magnetic_characteristics, :bh_curve or :jiles_atherton"))
    end
    c = ee_nonnegative_parameter(reversible_coefficient, :reversible_coefficient)
    if c >= 1
        throw(ArgumentError("reversible_coefficient must be below 1"))
    end
    samples = Int(averaging_samples)
    if samples < 4
        throw(ArgumentError("averaging_samples must be at least 4"))
    end
    if eddy
        thickness_m = ee_positive_parameter(lamination_thickness_m, :lamination_thickness_m)
        coefficient = thickness_m^2 / (2 * ee_positive_parameter(geometry_coefficient, :geometry_coefficient) *
            ee_positive_parameter(resistivity_Ohm_m, :resistivity_Ohm_m))
    else
        coefficient = ee_positive_parameter(eddy_regularization, :eddy_regularization)
    end
    start = EEMagneticCoreRecord(0.0, 0.0, 0.0, 0.0, 0.0, 1, 0.0, 0.0, 0, true)
    return MagneticCore(ee_positive_parameter(path_length_m, :path_length_m), ee_positive_parameter(area_m2, :area_m2),
        ee_positive_parameter(saturation_magnetization_A_m, :saturation_magnetization_A_m),
        ee_positive_parameter(shape_A_m, :shape_A_m), ee_nonnegative_parameter(interdomain_coupling, :interdomain_coupling),
        c, ee_positive_parameter(bulk_coupling_A_m, :bulk_coupling_A_m), Bool(eddy), coefficient,
        ee_positive_parameter(averaging_period_s, :averaging_period_s), samples, Bool(thermal),
        ee_positive_parameter(thermal_mass_J_K, :thermal_mass_J_K),
        ee_positive_parameter(initial_temperature_K, :initial_temperature_K), [start])
end

port_domains(component::MagneticCore) = component.thermal ? (Magnetic, Magnetic, Thermal) : (Magnetic, Magnetic)
component_states(component::MagneticCore) = component.thermal ? 5 : 4
component_internals(component::MagneticCore) = component.thermal ? 1 : 0
component_outputs(::MagneticCore) = 5
is_linear(::MagneticCore) = false
initial_states(component::MagneticCore) =
    component.thermal ? [0.0, 0.0, 0.0, 0.0, component.initial_temperature_K] : [0.0, 0.0, 0.0, 0.0]
# 온도 상태는 H 포트 온도를 정한다 (온도원에 이으면 종속 상태).
momentum_states(component::MagneticCore) = component.thermal ? (5,) : ()
component_guards(::MagneticCore) = 2
guard_directions(::MagneticCore) = (1, 1)
# 반전이 표본 사건과 같은 순간이면 반전 감시 함수가 0에서 커진다. 그 교차도 잡는다.
crosses_from_rest(::MagneticCore) = true
initial_mode(::MagneticCore) = 1
settled_mode(::MagneticCore, view, point, mode) = mode

ee_core_volume_m3(component::MagneticCore) = component.path_length_m * component.area_m2

"""
    ee_core_slope(component, field_A_m, magnetization_A_m, direction)

Jiles-Atherton 기울기 S (PC 측정 식, `direction`는 δ = ±1).
"""
function ee_core_slope(component::MagneticCore, field_A_m, magnetization_A_m, direction)
    return ee_core_slope(component.saturation_magnetization_A_m, component.shape_A_m, component.interdomain_coupling,
        component.reversible_coefficient, component.bulk_coupling_A_m, field_A_m, magnetization_A_m, direction)
end

# 같은 기울기를 JA 값 (M_s, a, α, c, k)으로 직접 구한다 (데이터시트 맞춤에서 쓴다).
function ee_core_slope(saturation_A_m, shape_A_m, alpha, c, bulk_A_m, field_A_m, magnetization_A_m, direction)
    argument = (field_A_m + alpha * magnetization_A_m) / shape_A_m
    anhysteretic_A_m = saturation_A_m * ee_langevin(argument)
    anhysteretic_slope = saturation_A_m / shape_A_m * ee_langevin_slope(argument)
    irreversible_A_m = (magnetization_A_m - c * anhysteretic_A_m) / (1 - c)
    u = direction * (anhysteretic_A_m - irreversible_A_m)
    value = ((1 - c) * u / (bulk_A_m - alpha * u) + c * anhysteretic_slope) / (1 - alpha * c * anhysteretic_slope)
    if isfinite(value)
        return value
    end
    throw(NuriCore.ConvergenceError("Magnetic Core dM/dH is not finite"))
end

# dB/dt = (H − H_m)/K_e [T/s].
ee_core_flux_rate(component::MagneticCore, view, point) =
    ((across(point, view, 1) - across(point, view, 2)) / component.path_length_m - state(point, view, 1)) /
    component.eddy_coefficient

function ee_core_susceptibility(component::MagneticCore, view, point, mode)
    record = component.memory[mode]
    slope = ee_core_slope(component, state(point, view, 1), state(point, view, 2), record.direction)
    return max(slope, record.reversal_slope)
end

# 손실 적분의 도함수 (dW_h/dt, dW_e/dt) [W].
function ee_core_loss_rates(component::MagneticCore, view, point)
    rate_T_s = ee_core_flux_rate(component, view, point)
    volume = ee_core_volume_m3(component)
    hysteresis_W = state(point, view, 1) * rate_T_s * volume
    eddy_W = component.eddy ? component.eddy_coefficient * rate_T_s^2 * volume : 0.0
    return hysteresis_W, eddy_W
end

@inline function evaluate!(residual, jacobian, component::MagneticCore, view, point, mode)
    flux_Wb = component.area_m2 * MAGNETIC_CONSTANT_WB_M_A * (state(point, view, 1) + state(point, view, 2))
    evaluate_through_source!(residual, view, flux_Wb)
    if component.thermal
        # H 온도 = 상태 T, 내부 미지수 = H로 들어오는 열.
        heat_W = internal(point, view, 1)
        add_flow!(residual, view, 3, heat_W)
        add_jacobian!(jacobian, port_node(view, 3), view.internals[1], 1.0)
        add_equation!(residual, view, 1, across(point, view, 3) - state(point, view, 5))
        add_jacobian!(jacobian, view.internals[1], port_node(view, 3), 1.0)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::MagneticCore, view, point, mode)
    rate_T_s = ee_core_flux_rate(component, view, point)
    susceptibility = ee_core_susceptibility(component, view, point, mode)
    field_rate = rate_T_s / (MAGNETIC_CONSTANT_WB_M_A * (1 + susceptibility))
    dx[view.states[1]] = field_rate
    dx[view.states[2]] = susceptibility * field_rate
    hysteresis_W, eddy_W = ee_core_loss_rates(component, view, point)
    dx[view.states[3]] = hysteresis_W
    dx[view.states[4]] = eddy_W
    if component.thermal
        losses_h, losses_e = ee_core_window_losses(component, view, point, mode)
        dx[view.states[5]] = (losses_h + losses_e + internal(point, view, 1)) / component.thermal_mass_J_K
    end
    return nothing
end

@inline function guards!(values, component::MagneticCore, view, point, mode)
    record = component.memory[mode]
    if record.start
        values[view.guards[1]] = 1.0
        values[view.guards[2]] = -1.0
        return nothing
    end
    # 1: dH_m/dt의 부호가 δ와 반대가 됨. 2: 다음 손실 표본 시각.
    values[view.guards[1]] = -record.direction * ee_core_flux_rate(component, view, point)
    values[view.guards[2]] = point.t - record.next_sample_s
    return nothing
end

function next_mode(component::MagneticCore, mode, guard, view, point)
    record = component.memory[mode]
    spacing_s = component.averaging_period_s / component.averaging_samples
    hysteresis_W, eddy_W = ee_core_loss_rates(component, view, point)
    if record.start
        direction = 1
        reversal = 0.0
        sample_s = 0.0
        next_s = spacing_s
        parent = 0
    else
        parent = mode
        direction = record.direction
        reversal = record.reversal_slope
        # 두 감시 함수가 같은 순간에 지날 수 있으므로 둘 다 확인한다.
        if guard == 1 || -record.direction * ee_core_flux_rate(component, view, point) > 0
            direction = -record.direction
            reversal = abs(ee_core_slope(component, state(point, view, 1), state(point, view, 2), direction))
        end
        sample_s = point.t
        next_s = record.next_sample_s
        if guard == 2 || point.t >= record.next_sample_s
            # 표본 시각은 격자 위에 둔다.
            sample_s = record.next_sample_s
            next_s = record.next_sample_s + spacing_s
        end
    end
    push!(component.memory, EEMagneticCoreRecord(sample_s, state(point, view, 3), state(point, view, 4), hysteresis_W,
        eddy_W, direction, reversal, next_s, parent, false))
    return length(component.memory)
end

next_mode(component::MagneticCore, mode, guard) =
    throw(ArgumentError("MagneticCore needs the network point for its records"))

# 기록에서 W(s)를 보간한다 (s ≥ 0).
function ee_core_history(component::MagneticCore, mode, s)
    memory = component.memory
    later = 0
    index = mode
    while index != 0 && memory[index].t > s
        later = index
        index = memory[index].parent
    end
    if index == 0 || memory[index].start
        return 0.0, 0.0
    end
    a = memory[index]
    if later == 0
        return a.hysteresis_J + a.hysteresis_W * (s - a.t), a.eddy_J + a.eddy_W * (s - a.t)
    end
    b = memory[later]
    h = b.t - a.t
    if h <= 0
        return b.hysteresis_J, b.eddy_J
    end
    u = (s - a.t) / h
    h00 = 2u^3 - 3u^2 + 1
    h10 = u^3 - 2u^2 + u
    h01 = -2u^3 + 3u^2
    h11 = u^3 - u^2
    return h00 * a.hysteresis_J + h10 * h * a.hysteresis_W + h01 * b.hysteresis_J + h11 * h * b.hysteresis_W,
        h00 * a.eddy_J + h10 * h * a.eddy_W + h01 * b.eddy_J + h11 * h * b.eddy_W
end

# 이동 평균 손실 (P_h, P_e) [W].
function ee_core_window_losses(component::MagneticCore, view, point, mode)
    period_s = component.averaging_period_s
    s = point.t - period_s
    if s <= 0 || component.memory[mode].start
        return 0.0, 0.0
    end
    past_h, past_e = ee_core_history(component, mode, s)
    hysteresis_W = max(0.0, (state(point, view, 3) - past_h) / period_s)
    eddy_W = (state(point, view, 4) - past_e) / period_s
    return hysteresis_W, eddy_W
end

@inline function component_outputs!(y, component::MagneticCore, view, point, mode)
    field_A_m = state(point, view, 1)
    magnetization_A_m = state(point, view, 2)
    hysteresis_W, eddy_W = ee_core_window_losses(component, view, point, mode)
    y[view.outputs[1]] = (across(point, view, 1) - across(point, view, 2)) / component.path_length_m
    y[view.outputs[2]] = MAGNETIC_CONSTANT_WB_M_A * (field_A_m + magnetization_A_m)
    y[view.outputs[3]] = magnetization_A_m
    y[view.outputs[4]] = hysteresis_W
    y[view.outputs[5]] = eddy_W
    return nothing
end
