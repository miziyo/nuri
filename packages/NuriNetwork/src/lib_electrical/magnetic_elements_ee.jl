# 작업 310i: 자기 회로 소자 (Nonlinear Reluctance, Eddy Current).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 자기 분야의 across는 기자력 mmf [A], flow는 자속 φ [Wb]다.
# 자속은 N 포트로 들어가 S 포트로 나간다.

"""
    NonlinearReluctance(; parameterization=:bh, path_length_m=0.032, area_m2=1.6e-5,
                        field_strengths_A_m=[0, 200, 400, 600, 800, 1000],
                        flux_densities_T=[0, 1.25, 1.35, 1.44, 1.48, 1.49],
                        relative_permeability=5000, saturation_flux_density_T=1.5)

Simscape Electrical Nonlinear Reluctance다. 포트 (N, S). mmf = l_eff H, φ = s_eff B(H):

- `:bh`: B(H) 표 (선형 보간). 양수 표 (첫 값 0)는 원점 대칭으로 음수를 만든다.
- `:linear`: B = μ₀ μ_r H.
- `:saturation_point`: |B| < B_sat이면 B = μ₀ μ_r H, 넘으면 B = ±B_sat + μ₀ (H ∓ B_sat/(μ₀ μ_r)).

표 밖은 끝 구간 기울기로 늘린다 (가정). Jiles-Atherton 히스테리시스와 Smooth 보간은 없다.
"""
struct NonlinearReluctance <: Component
    # φ(mmf) 표 (원점 대칭으로 펼친 mmf [A]와 φ [Wb], 단조 증가).
    mmf_table_A::Vector{Float64}
    flux_table_Wb::Vector{Float64}
end

function NonlinearReluctance(; parameterization=:bh, path_length_m=0.032, area_m2=1.6e-5,
        field_strengths_A_m=[0, 200, 400, 600, 800, 1000], flux_densities_T=[0, 1.25, 1.35, 1.44, 1.48, 1.49],
        relative_permeability=5000, saturation_flux_density_T=1.5)
    length_m = ee_positive_parameter(path_length_m, :path_length_m)
    area = ee_positive_parameter(area_m2, :area_m2)
    if parameterization == :bh
        fields, densities = ee_symmetric_table(Float64.(field_strengths_A_m), Float64.(flux_densities_T))
    elseif parameterization == :linear
        permeability = MAGNETIC_CONSTANT_WB_M_A * ee_positive_parameter(relative_permeability, :relative_permeability)
        fields = [-1.0, 1.0]
        densities = [-permeability, permeability]
    elseif parameterization == :saturation_point
        permeability = MAGNETIC_CONSTANT_WB_M_A * ee_positive_parameter(relative_permeability, :relative_permeability)
        saturation_T = ee_positive_parameter(saturation_flux_density_T, :saturation_flux_density_T)
        knee_A_m = saturation_T / permeability
        # 꺾인 점 (±H_sat, ±B_sat)과 그 밖 한 점 (기울기 μ₀).
        fields = [-2knee_A_m, -knee_A_m, knee_A_m, 2knee_A_m]
        extra_T = MAGNETIC_CONSTANT_WB_M_A * knee_A_m
        densities = [-saturation_T - extra_T, -saturation_T, saturation_T, saturation_T + extra_T]
    else
        throw(ArgumentError("parameterization must be :bh, :linear or :saturation_point"))
    end
    if length(fields) != length(densities) || length(fields) < 2
        throw(ArgumentError("H and B tables need the same length (at least 2)"))
    end
    if any(diff(fields) .<= 0) || any(diff(densities) .<= 0)
        throw(ArgumentError("H and B tables must be strictly increasing"))
    end
    return NonlinearReluctance(fields .* length_m, densities .* area)
end

port_domains(::NonlinearReluctance) = (Magnetic, Magnetic)
is_linear(::NonlinearReluctance) = false

"""
    nonlinear_reluctance_flux(component, mmf_A)

기자력 차 mmf [A]에서 자속 φ [Wb]와 기울기 dφ/dmmf [H]. 표 선형 보간, 끝 구간 외삽이다.
"""
function nonlinear_reluctance_flux(component::NonlinearReluctance, mmf_A)
    mmf_table = component.mmf_table_A
    flux_table = component.flux_table_Wb
    k = clamp(searchsortedlast(mmf_table, mmf_A), 1, length(mmf_table) - 1)
    slope_H = (flux_table[k + 1] - flux_table[k]) / (mmf_table[k + 1] - mmf_table[k])
    return flux_table[k] + slope_H * (mmf_A - mmf_table[k]), slope_H
end

@inline function evaluate!(residual, jacobian, component::NonlinearReluctance, view, point, mode)
    mmf_A = across(point, view, 1) - across(point, view, 2)
    flux_Wb, slope_H = nonlinear_reluctance_flux(component, mmf_A)
    # 접선 꼴 φ = slope mmf + (φ − slope mmf).
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, slope_H, flux_Wb - slope_H * mmf_A)
    return nothing
end

"""
    EddyCurrent(; conductance_S=1, series_reluctance_1_H=1e-3, parallel_permeance_H=1e-6, initial_loop_flux_Wb=0)

Simscape Electrical Eddy Current다. 포트 (N, S). 맴돌이 고리 자속 Φ_L이 상태다:

    F = G_eddy dΦ_L/dt + R Φ_L,   Φ = P F + Φ_L

F = mmf_N − mmf_S, Φ는 N에서 S로 지나는 자속, R은 기생 직렬 릴럭턴스, P는 기생 병렬 퍼미언스다. 열 포트는 없다.
"""
struct EddyCurrent <: Component
    conductance_S::Float64
    series_reluctance_1_H::Float64
    parallel_permeance_H::Float64
    initial_loop_flux_Wb::Float64
end

function EddyCurrent(; conductance_S=1, series_reluctance_1_H=1e-3, parallel_permeance_H=1e-6, initial_loop_flux_Wb=0)
    return EddyCurrent(ee_positive_parameter(conductance_S, :conductance_S),
        ee_nonnegative_parameter(series_reluctance_1_H, :series_reluctance_1_H),
        ee_nonnegative_parameter(parallel_permeance_H, :parallel_permeance_H),
        finite_electrical_parameter(initial_loop_flux_Wb, :initial_loop_flux_Wb))
end

port_domains(::EddyCurrent) = (Magnetic, Magnetic)
component_states(::EddyCurrent) = 1
initial_states(component::EddyCurrent) = [component.initial_loop_flux_Wb]

@inline function evaluate!(residual, jacobian, component::EddyCurrent, view, point, mode)
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.parallel_permeance_H, state(point, view, 1))
    return nothing
end

@inline function state_derivatives!(dx, component::EddyCurrent, view, point, mode)
    mmf_A = across(point, view, 1) - across(point, view, 2)
    # dΦ_L/dt = (F − R Φ_L)/G_eddy.
    dx[view.states[1]] = (mmf_A - component.series_reluctance_1_H * state(point, view, 1)) / component.conductance_S
    return nothing
end
