# 작업 310g: Nonlinear Inductor (네 가지 매개변수화). 작업 311w: Smooth 보간, Jiles-Atherton 히스테리시스.
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 상태는 자속 Φ [Wb]이고 v = N_w dΦ/dt다.
# 코일 전류 i_L은 Φ(i_L) 관계를 거꾸로 풀어 구한다. 단자 전류는 i = i_L + G_p v다.
# Smooth와 히스테리시스의 세부 (보간 방향, 표 밖 연장, M_s·a 반복, M_irr)는 PC Simscape (R2026a) 기록으로 정했다
# (docs/tasks/311w).

# Jiles-Atherton 히스테리시스 매개변수 (M_s, a는 무이력 곡선에서 구한 값).
struct EEJilesAtherton
    path_length_m::Float64
    area_m2::Float64
    saturation_magnetization_A_m::Float64
    shape_A_m::Float64
    reversible_coefficient::Float64
    bulk_coupling_A_m::Float64
    interdomain_coupling::Float64
    initial_field_A_m::Float64
    initial_magnetization_A_m::Float64
end

"""
    NonlinearInductor(; parameterization=:saturation_point, turns=10, inductance_H=2e-4,
                      saturated_inductance_H=1e-4, saturation_flux_Wb=1.3e-5,
                      currents_A=[0, .64, 1.28, 1.92, 2.56, 3.2], fluxes_Wb=[0, 1.29, 2, 2.27, 2.36, 2.39] .* 1e-5,
                      field_strengths_A_m=[0, 200, 400, 600, 800, 1000],
                      flux_densities_T=[0, .81, 1.25, 1.42, 1.48, 1.49],
                      path_length_m=0.032, area_m2=1.6e-5, parasitic_conductance_S=1e-9, initial_spec=:current,
                      initial_current_A=0, initial_flux_Wb=0)

Simscape Electrical Nonlinear Inductor다. 포트 (+, −). 매개변수화마다 자속 Φ(i_L):

- `:linear`: Φ = (L/N_w) i_L.
- `:saturation_point`: |Φ| ≤ Φ_sat이면 Φ = (L/N_w) i_L, 넘으면 Φ = (L_sat/N_w) i_L ± Φ_off.
  Φ_off = Φ_sat (1 − L_sat/L)는 두 직선이 Φ_sat에서 이어지게 하는 값이다.
- `:flux_current`: Φ = f(i_L) 표 (선형 보간).
- `:bh`: Φ = B A_e, B = f(H) 표, H = N_w i_L / l_e. 즉 Φ = A_e f(N_w i_L / l_e).

- `:hysteresis`: Jiles-Atherton. 상태는 H [A/m]와 M [A/m], B = μ₀(H + M), Φ = B A_e, i_L = H l_e / N_w.

표는 양수 자료만 주면 (첫 값 0) 원점 대칭 (180° 회전)으로 음수를 만든다. 표는 단조 증가여야 하고, i_L(Φ)는
표의 두 열을 바꾼 보간이다. `interpolation=:linear`는 선형 보간 (밖은 끝 구간 기울기), `:smooth`는 Φ→i_L 방향
modified Akima (MATLAB makima) 보간이고 밖은 끝 마디의 기울기로 늘린다 (`:flux_current`, `:bh`만).
v = N_w dΦ/dt, i = i_L + G_p v. 처음 조건은 전류 (`initial_spec=:current`) 또는 자속 (`:flux`)이다.

히스테리시스: M = c M_an + (1 − c) M_irr, M_an = M_s ℒ(H_e/a) (ℒ = Langevin), H_e = H + α M,
δ = sign(dH/dt) = sign(v), D = M_an − M_irr, M' = (M_s/a) ℒ'(H_e/a). D δ > 0이면
dM/dH = [c M' + (1 − c) D/(K δ − α D)] / (1 − α c M'), 아니면 dM/dH = c M'.
dH/dt = v / [N_w μ₀ A_e (1 + dM/dH)]. M_s, a는 무이력 곡선 기울기 dB/dH(0)와 점 (H₁, B₁)에서 반복으로 구한다.
처음 조건은 B₀, H₀ (M₀ = B₀/μ₀ − H₀).
"""
struct NonlinearInductor <: Component
    turns::Float64
    # i_L(Φ) 표 (원점 대칭으로 펼친 Φ와 i_L, 단조 증가).
    flux_table_Wb::Vector{Float64}
    current_table_A::Vector{Float64}
    # Smooth 보간의 마디 기울기 di_L/dΦ (선형 보간이면 비어 있음).
    current_slopes_A_Wb::Vector{Float64}
    parasitic_conductance_S::Float64
    initial_flux_Wb::Float64
    hysteresis::Union{Nothing, EEJilesAtherton}
end

const EE_VACUUM_PERMEABILITY = 4pi * 1e-7

ee_langevin(x) = abs(x) < 1e-4 ? x / 3 - x^3 / 45 : coth(x) - 1 / x
ee_langevin_slope(x) = abs(x) < 1e-4 ? 1 / 3 - x^2 / 15 : 1 - coth(x)^2 + 1 / x^2

# 무이력 곡선 M_an = M_s ℒ(H/a)의 M_s, a: 원점 기울기 χ = M_s/(3a)와 점 (H₁, M₁)을 지난다 (반복, 상대 1e-3).
function ee_anhysteretic_shape(gradient_T_m_A, flux_density_T, field_A_m)
    susceptibility = gradient_T_m_A / EE_VACUUM_PERMEABILITY - 1
    magnetization_A_m = flux_density_T / EE_VACUUM_PERMEABILITY - field_A_m
    if susceptibility <= 0 || magnetization_A_m <= 0
        throw(ArgumentError("anhysteretic gradient and flux density point must exceed the vacuum line"))
    end
    shape_A_m = field_A_m / 10
    for _ in 1:1000
        saturation_A_m = 3 * susceptibility * shape_A_m
        if abs(saturation_A_m * ee_langevin(field_A_m / shape_A_m) - magnetization_A_m) < 1e-3 * magnetization_A_m
            return saturation_A_m, shape_A_m
        end
        shape_A_m = magnetization_A_m / (3 * susceptibility * ee_langevin(field_A_m / shape_A_m))
    end
    throw(ArgumentError("anhysteretic parameters do not converge; check the B-H point and gradient"))
end

# modified Akima (makima) 마디 기울기. 끝에서는 구간 기울기를 두 개씩 직선으로 늘린다.
function ee_makima_slopes(x, y)
    count = length(x)
    secants = diff(y) ./ diff(x)
    if count == 2
        return [secants[1], secants[1]]
    end
    first = 2secants[1] - secants[2]
    last = 2secants[end] - secants[end - 1]
    extended = vcat(2first - secants[1], first, secants, last, 2last - secants[end])
    slopes = zeros(count)
    for k in 1:count
        # 마디 k의 왼쪽 구간 기울기는 extended[k + 1], 오른쪽은 extended[k + 2]다.
        right_weight = abs(extended[k + 3] - extended[k + 2]) + abs(extended[k + 3] + extended[k + 2]) / 2
        left_weight = abs(extended[k + 1] - extended[k]) + abs(extended[k + 1] + extended[k]) / 2
        total = right_weight + left_weight
        slopes[k] = total > 0 ? (right_weight * extended[k + 1] + left_weight * extended[k + 2]) / total : 0.0
    end
    return slopes
end

# 3차 Hermite 보간. 표 밖은 끝 마디 기울기로 늘린다.
function ee_hermite(x_table, y_table, slopes, x)
    count = length(x_table)
    if x <= x_table[1]
        return y_table[1] + slopes[1] * (x - x_table[1])
    elseif x >= x_table[count]
        return y_table[count] + slopes[count] * (x - x_table[count])
    end
    k = clamp(searchsortedlast(x_table, x), 1, count - 1)
    width = x_table[k + 1] - x_table[k]
    s = (x - x_table[k]) / width
    return (2s^3 - 3s^2 + 1) * y_table[k] + (s^3 - 2s^2 + s) * width * slopes[k] + (3s^2 - 2s^3) * y_table[k + 1] +
        (s^3 - s^2) * width * slopes[k + 1]
end

# 양수 표 (첫 값 0)를 원점 대칭으로 펼친다. 이미 음수가 있으면 그대로 쓴다.
function ee_symmetric_table(x, y)
    if x[1] < 0
        return collect(x), collect(y)
    end
    if x[1] != 0 || y[1] != 0
        throw(ArgumentError("positive-only tables must start at (0, 0)"))
    end
    return vcat(-reverse(x[2:end]), x), vcat(-reverse(y[2:end]), y)
end

# 선형 보간과 끝 구간 기울기 외삽.
function ee_linear_extrapolate(x_table, y_table, x)
    count = length(x_table)
    k = clamp(searchsortedlast(x_table, x), 1, count - 1)
    slope = (y_table[k + 1] - y_table[k]) / (x_table[k + 1] - x_table[k])
    return y_table[k] + slope * (x - x_table[k])
end

function NonlinearInductor(; parameterization=:saturation_point, turns=10, inductance_H=2e-4,
        saturated_inductance_H=1e-4, saturation_flux_Wb=1.3e-5, currents_A=[0, 0.64, 1.28, 1.92, 2.56, 3.2],
        fluxes_Wb=[0, 1.29, 2, 2.27, 2.36, 2.39] .* 1e-5, field_strengths_A_m=[0, 200, 400, 600, 800, 1000],
        flux_densities_T=[0, 0.81, 1.25, 1.42, 1.48, 1.49], path_length_m=0.032, area_m2=1.6e-5,
        parasitic_conductance_S=1e-9, initial_spec=:current, initial_current_A=0, initial_flux_Wb=0,
        interpolation=:linear, anhysteretic_gradient_T_m_A=0.005, anhysteretic_flux_density_T=1.49,
        anhysteretic_field_strength_A_m=1000, reversible_coefficient=0.1, bulk_coupling_A_m=200,
        interdomain_coupling=1e-4, initial_flux_density_T=0, initial_field_strength_A_m=0)
    turns = ee_positive_parameter(turns, :turns)
    conductance_S = ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S)
    if interpolation ∉ (:linear, :smooth)
        throw(ArgumentError("interpolation must be :linear or :smooth"))
    end
    if parameterization == :hysteresis
        saturation_A_m, shape_A_m = ee_anhysteretic_shape(
            ee_positive_parameter(anhysteretic_gradient_T_m_A, :anhysteretic_gradient_T_m_A),
            ee_positive_parameter(anhysteretic_flux_density_T, :anhysteretic_flux_density_T),
            ee_positive_parameter(anhysteretic_field_strength_A_m, :anhysteretic_field_strength_A_m))
        coefficient = finite_electrical_parameter(reversible_coefficient, :reversible_coefficient)
        if coefficient < 0 || coefficient >= 1
            throw(ArgumentError("reversible_coefficient must be in [0, 1)"))
        end
        field_A_m = finite_electrical_parameter(initial_field_strength_A_m, :initial_field_strength_A_m)
        magnetization_A_m = finite_electrical_parameter(initial_flux_density_T, :initial_flux_density_T) /
            EE_VACUUM_PERMEABILITY - field_A_m
        model = EEJilesAtherton(ee_positive_parameter(path_length_m, :path_length_m),
            ee_positive_parameter(area_m2, :area_m2), saturation_A_m, shape_A_m, coefficient,
            ee_positive_parameter(bulk_coupling_A_m, :bulk_coupling_A_m),
            ee_nonnegative_parameter(interdomain_coupling, :interdomain_coupling), field_A_m, magnetization_A_m)
        flux_Wb = EE_VACUUM_PERMEABILITY * (field_A_m + magnetization_A_m) * model.area_m2
        return NonlinearInductor(turns, Float64[], Float64[], Float64[], conductance_S, flux_Wb, model)
    end
    if parameterization == :linear
        slope_Wb_A = ee_positive_parameter(inductance_H, :inductance_H) / turns
        currents = [-1.0, 1.0]
        fluxes = [-slope_Wb_A, slope_Wb_A]
    elseif parameterization == :saturation_point
        unsaturated_H = ee_positive_parameter(inductance_H, :inductance_H)
        saturated_H = ee_positive_parameter(saturated_inductance_H, :saturated_inductance_H)
        if saturated_H >= unsaturated_H
            throw(ArgumentError("saturated_inductance_H must be less than inductance_H"))
        end
        flux_Wb = ee_positive_parameter(saturation_flux_Wb, :saturation_flux_Wb)
        current_A = flux_Wb * turns / unsaturated_H
        # 꺾인 점 (±i_sat, ±Φ_sat)과 그 밖 한 점 (기울기 L_sat/N_w).
        currents = [-2current_A, -current_A, current_A, 2current_A]
        extra_Wb = saturated_H / turns * current_A
        fluxes = [-flux_Wb - extra_Wb, -flux_Wb, flux_Wb, flux_Wb + extra_Wb]
    elseif parameterization == :flux_current
        currents, fluxes = ee_symmetric_table(Float64.(currents_A), Float64.(fluxes_Wb))
    elseif parameterization == :bh
        area = ee_positive_parameter(area_m2, :area_m2)
        length_m = ee_positive_parameter(path_length_m, :path_length_m)
        fields, densities = ee_symmetric_table(Float64.(field_strengths_A_m), Float64.(flux_densities_T))
        # H = N_w i/l_e → i = H l_e/N_w, Φ = B A_e.
        currents = fields .* (length_m / turns)
        fluxes = densities .* area
    else
        throw(ArgumentError("parameterization must be :linear, :saturation_point, :flux_current, :bh or :hysteresis"))
    end
    if length(currents) != length(fluxes) || length(currents) < 2
        throw(ArgumentError("current and flux tables need the same length (at least 2)"))
    end
    if any(diff(currents) .<= 0) || any(diff(fluxes) .<= 0)
        throw(ArgumentError("tables must be strictly increasing"))
    end
    smooth = interpolation === :smooth && parameterization in (:flux_current, :bh)
    slopes = smooth ? ee_makima_slopes(fluxes, currents) : Float64[]
    if initial_spec == :current
        current_A = finite_electrical_parameter(initial_current_A, :initial_current_A)
        initial_flux = smooth ? ee_hermite_inverse(fluxes, currents, slopes, current_A) :
            ee_linear_extrapolate(currents, fluxes, current_A)
    elseif initial_spec == :flux
        initial_flux = finite_electrical_parameter(initial_flux_Wb, :initial_flux_Wb)
    else
        throw(ArgumentError("initial_spec must be :current or :flux"))
    end
    return NonlinearInductor(turns, fluxes, currents, slopes, conductance_S, initial_flux, nothing)
end

# Smooth 보간의 역: i_L(Φ) = 목표 전류인 Φ (이분법; 보간이 단조가 아니면 처음 만난 근).
function ee_hermite_inverse(fluxes, currents, slopes, current_A)
    low, high = fluxes[1], fluxes[end]
    while ee_hermite(fluxes, currents, slopes, low) > current_A
        low -= high - low
    end
    while ee_hermite(fluxes, currents, slopes, high) < current_A
        high += high - low
    end
    for _ in 1:200
        middle = (low + high) / 2
        if ee_hermite(fluxes, currents, slopes, middle) < current_A
            low = middle
        else
            high = middle
        end
    end
    return (low + high) / 2
end

port_domains(::NonlinearInductor) = (Electrical, Electrical)
component_states(component::NonlinearInductor) = isnothing(component.hysteresis) ? 1 : 2
function initial_states(component::NonlinearInductor)
    model = component.hysteresis
    return isnothing(model) ? [component.initial_flux_Wb] : [model.initial_field_A_m, model.initial_magnetization_A_m]
end

"""
    jiles_atherton_slope(model, field_A_m, magnetization_A_m, direction)

Jiles-Atherton dM/dH. `direction`는 dH/dt의 부호 (−1, 0, 1)다. 유한하지 않으면 오류다.
"""
function jiles_atherton_slope(model::EEJilesAtherton, field_A_m, magnetization_A_m, direction)
    c = model.reversible_coefficient
    alpha = model.interdomain_coupling
    argument = (field_A_m + alpha * magnetization_A_m) / model.shape_A_m
    anhysteretic_A_m = model.saturation_magnetization_A_m * ee_langevin(argument)
    slope = model.saturation_magnetization_A_m / model.shape_A_m * ee_langevin_slope(argument)
    irreversible_A_m = (magnetization_A_m - c * anhysteretic_A_m) / (1 - c)
    difference_A_m = anhysteretic_A_m - irreversible_A_m
    if difference_A_m * direction > 0
        value = (c * slope + (1 - c) * difference_A_m / (model.bulk_coupling_A_m * direction - alpha * difference_A_m)) /
            (1 - alpha * c * slope)
    else
        value = c * slope
    end
    if isfinite(value)
        return value
    end
    throw(NuriCore.ConvergenceError("Jiles-Atherton dM/dH is not finite"))
end

"""
    nonlinear_inductor_current(component, flux_Wb)

자속 Φ에서 코일 전류 i_L [A]. Φ(i_L) 표의 두 열을 바꾼 선형 보간 (끝 구간 외삽)이다.
"""
function nonlinear_inductor_current(component::NonlinearInductor, flux_Wb)
    if isempty(component.current_slopes_A_Wb)
        return ee_linear_extrapolate(component.flux_table_Wb, component.current_table_A, flux_Wb)
    end
    return ee_hermite(component.flux_table_Wb, component.current_table_A, component.current_slopes_A_Wb, flux_Wb)
end

@inline function evaluate!(residual, jacobian, component::NonlinearInductor, view, point, mode)
    model = component.hysteresis
    coil_A = isnothing(model) ? nonlinear_inductor_current(component, state(point, view, 1)) :
        state(point, view, 1) * model.path_length_m / component.turns
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.parasitic_conductance_S, coil_A)
    return nothing
end

@inline function state_derivatives!(dx, component::NonlinearInductor, view, point, mode)
    # v = N_w dΦ/dt.
    voltage_V = across(point, view, 1) - across(point, view, 2)
    model = component.hysteresis
    if isnothing(model)
        dx[view.states[1]] = voltage_V / component.turns
        return nothing
    end
    # dΦ/dt = μ₀ A_e (1 + dM/dH) dH/dt, δ = sign(dH/dt) = sign(v).
    slope = jiles_atherton_slope(model, state(point, view, 1), state(point, view, 2), sign(voltage_V))
    field_rate = voltage_V / (component.turns * EE_VACUUM_PERMEABILITY * model.area_m2 * (1 + slope))
    dx[view.states[1]] = field_rate
    dx[view.states[2]] = slope * field_rate
    return nothing
end
