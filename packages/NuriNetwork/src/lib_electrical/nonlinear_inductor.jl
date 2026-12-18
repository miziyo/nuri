# 작업 310g: Nonlinear Inductor (히스테리시스 없는 네 가지 매개변수화).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 상태는 자속 Φ [Wb]이고 v = N_w dΦ/dt다.
# 코일 전류 i_L은 Φ(i_L) 관계를 거꾸로 풀어 구한다. 단자 전류는 i = i_L + G_p v다.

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

표는 양수 자료만 주면 (첫 값 0) 원점 대칭 (180° 회전)으로 음수를 만든다. 표 밖은 마지막 구간 기울기로 늘린다
(가정). 표는 단조 증가여야 하고, 그러면 i_L(Φ)는 표의 두 열을 바꾼 선형 보간과 정확히 같다.
v = N_w dΦ/dt, i = i_L + G_p v. 처음 조건은 전류 (`initial_spec=:current`) 또는 자속 (`:flux`)이다.
Jiles-Atherton 히스테리시스와 Smooth 보간은 없다.
"""
struct NonlinearInductor <: Component
    turns::Float64
    # i_L(Φ) 표 (원점 대칭으로 펼친 Φ와 i_L, 단조 증가).
    flux_table_Wb::Vector{Float64}
    current_table_A::Vector{Float64}
    parasitic_conductance_S::Float64
    initial_flux_Wb::Float64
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
        parasitic_conductance_S=1e-9, initial_spec=:current, initial_current_A=0, initial_flux_Wb=0)
    turns = ee_positive_parameter(turns, :turns)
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
        throw(ArgumentError("parameterization must be :linear, :saturation_point, :flux_current or :bh"))
    end
    if length(currents) != length(fluxes) || length(currents) < 2
        throw(ArgumentError("current and flux tables need the same length (at least 2)"))
    end
    if any(diff(currents) .<= 0) || any(diff(fluxes) .<= 0)
        throw(ArgumentError("tables must be strictly increasing"))
    end
    if initial_spec == :current
        initial_flux = ee_linear_extrapolate(currents, fluxes,
            finite_electrical_parameter(initial_current_A, :initial_current_A))
    elseif initial_spec == :flux
        initial_flux = finite_electrical_parameter(initial_flux_Wb, :initial_flux_Wb)
    else
        throw(ArgumentError("initial_spec must be :current or :flux"))
    end
    return NonlinearInductor(turns, fluxes, currents, ee_nonnegative_parameter(parasitic_conductance_S,
        :parasitic_conductance_S), initial_flux)
end

port_domains(::NonlinearInductor) = (Electrical, Electrical)
component_states(::NonlinearInductor) = 1
initial_states(component::NonlinearInductor) = [component.initial_flux_Wb]

"""
    nonlinear_inductor_current(component, flux_Wb)

자속 Φ에서 코일 전류 i_L [A]. Φ(i_L) 표의 두 열을 바꾼 선형 보간 (끝 구간 외삽)이다.
"""
function nonlinear_inductor_current(component::NonlinearInductor, flux_Wb)
    return ee_linear_extrapolate(component.flux_table_Wb, component.current_table_A, flux_Wb)
end

@inline function evaluate!(residual, jacobian, component::NonlinearInductor, view, point, mode)
    coil_A = nonlinear_inductor_current(component, state(point, view, 1))
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.parasitic_conductance_S, coil_A)
    return nothing
end

@inline function state_derivatives!(dx, component::NonlinearInductor, view, point, mode)
    # v = N_w dΦ/dt.
    dx[view.states[1]] = (across(point, view, 1) - across(point, view, 2)) / component.turns
    return nothing
end
