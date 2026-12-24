# 작업 313b: Simscape Electrical Rotating Air Gap, Magnetic Rotor.
#
# 식 출처: PC 측정 docs/problems/312z-pc-probe.md 6~7절과 기록 benchmarks/data/simscape_lib_electrical_312z_mg_*.csv.
# 자기 분야의 across는 기자력 mmf [A], flow는 자속 φ [Wb]다. 자속은 N 포트로 들어가 S 포트로 나간다.
# 회전 분야의 across는 각속도 [rad/s], flow는 토크 [N·m]다. 포트로 들어가는 흐름 q = −T이면 부품이 그 축을 T로 민다.

"""
    AirGapGeometry

Rotating Air Gap 치 하나의 상수 묶음이다. 퍼미언스 P [H], 자석 자속 Φ [Wb], 코깅 계수 K_c [N·m],
극쌍 N_r, 치 수 N_s를 담는다.
"""
struct AirGapGeometry
    rotor_pole_pairs::Int
    stator_teeth::Int
    permeance_H::Float64
    magnet_flux_Wb::Float64
    cogging_N_m::Float64
end

function air_gap_integer(value, name)
    if !isa(value, Real) || value < 1 || value != round(value)
        throw(ArgumentError("$name must be a positive integer"))
    end
    return Int(value)
end

"""
    air_gap_geometry(rotor_pole_pairs, stator_teeth, remanent_flux_density_T, magnet_thickness_m,
                     relative_permeability, air_gap_m, rotor_radius_m, stack_length_m)

치 하나의 상수를 계산한다 (PC 측정 6절):

    A = 2π r l/N_s,   P = μ₀ A/(g + l_m/μ_r)
    β = N_r π/N_s,    Φ = B₀ A (l_m/μ_r)/(g + l_m/μ_r) · sin β/β
    K_c = N_r Φ² (μ_r g/l_m)/(2P)
"""
function air_gap_geometry(rotor_pole_pairs, stator_teeth, remanent_flux_density_T, magnet_thickness_m,
                          relative_permeability, air_gap_m, rotor_radius_m, stack_length_m)
    pole_pairs = air_gap_integer(rotor_pole_pairs, :rotor_pole_pairs)
    teeth = air_gap_integer(stator_teeth, :stator_teeth)
    flux_density_T = finite_electrical_parameter(remanent_flux_density_T, :remanent_flux_density_T)
    thickness_m = ee_positive_parameter(magnet_thickness_m, :magnet_thickness_m)
    permeability = ee_positive_parameter(relative_permeability, :relative_permeability)
    gap_m = ee_positive_parameter(air_gap_m, :air_gap_m)
    radius_m = ee_positive_parameter(rotor_radius_m, :rotor_radius_m)
    length_m = ee_positive_parameter(stack_length_m, :stack_length_m)
    # 치 하나가 마주하는 면적 A = 2π r l/N_s.
    area_m2 = 2pi * radius_m * length_m / teeth
    # 자석의 등가 길이 l_m/μ_r와 공극 g를 지나는 자기 경로.
    magnet_length_m = thickness_m / permeability
    path_length_m = gap_m + magnet_length_m
    permeance_H = MAGNETIC_CONSTANT_WB_M_A * area_m2 / path_length_m
    # 치 폭에 걸친 자석 자속의 평균 sin β/β.
    width_rad = pole_pairs * pi / teeth
    magnet_flux_Wb = flux_density_T * area_m2 * magnet_length_m / path_length_m * sin(width_rad) / width_rad
    # 공극과 자석의 자기 저항 비 μ_r g/l_m가 곱해진 코깅 계수.
    cogging_N_m = pole_pairs * magnet_flux_Wb^2 * (permeability * gap_m / thickness_m) / (2 * permeance_H)
    return AirGapGeometry(pole_pairs, teeth, permeance_H, magnet_flux_Wb, cogging_N_m)
end

"""
    air_gap_tooth(geometry, angle_rad, mmf_A, tooth)

치 번호 n = `tooth`의 자속과 토크 (PC 측정 6절):

    α = N_r (θ − (n − 1) 2π/N_s)
    φ = P F − Φ cos α
    T = N_r Φ F sin α + K_c sin 2α

(φ [Wb], T [N·m], ∂T/∂F [N·m/A])를 돌려준다. 자기 공동 에너지 W' = P F²/2 − Φ F cos α − (K_c/(2N_r)) cos 2α에서
φ = ∂W'/∂F, T = ∂W'/∂θ다.
"""
@inline function air_gap_tooth(geometry::AirGapGeometry, angle_rad, mmf_A, tooth)
    pole_pairs = geometry.rotor_pole_pairs
    alpha_rad = pole_pairs * (angle_rad - (tooth - 1) * 2pi / geometry.stator_teeth)
    flux_Wb = geometry.permeance_H * mmf_A - geometry.magnet_flux_Wb * cos(alpha_rad)
    torque_slope_N_m_A = pole_pairs * geometry.magnet_flux_Wb * sin(alpha_rad)
    torque_N_m = torque_slope_N_m_A * mmf_A + geometry.cogging_N_m * sin(2 * alpha_rad)
    return flux_Wb, torque_N_m, torque_slope_N_m_A
end

"""
    air_gap_coenergy(geometry, angle_rad, mmf_A, tooth)

치 하나의 자기 공동 에너지 W' = P F²/2 − Φ F cos α − (K_c/(2N_r)) cos 2α [J]다 (시험용, 상수항은 뺐다).
"""
function air_gap_coenergy(geometry::AirGapGeometry, angle_rad, mmf_A, tooth)
    alpha_rad = geometry.rotor_pole_pairs * (angle_rad - (tooth - 1) * 2pi / geometry.stator_teeth)
    return geometry.permeance_H * mmf_A^2 / 2 - geometry.magnet_flux_Wb * mmf_A * cos(alpha_rad) -
        geometry.cogging_N_m / (2 * geometry.rotor_pole_pairs) * cos(2 * alpha_rad)
end

# 치 하나를 조립한다: 자속은 N 포트로 들어가 S로 나가고, 토크 T는 C 축을 θ가 커지는 쪽으로 민다 (R 축은 반대).
@inline function stamp_air_gap_tooth!(residual, jacobian, geometry, view, point, rotor_port, case_port, north_port,
                                      south_port, angle_rad, tooth)
    mmf_A = across(point, view, north_port) - across(point, view, south_port)
    flux_Wb, torque_N_m, torque_slope_N_m_A = air_gap_tooth(geometry, angle_rad, mmf_A, tooth)
    add_flow!(residual, view, north_port, flux_Wb)
    add_flow!(residual, view, south_port, -flux_Wb)
    stamp_conductance!(jacobian, view, north_port, south_port, geometry.permeance_H)
    add_flow!(residual, view, rotor_port, torque_N_m)
    add_flow!(residual, view, case_port, -torque_N_m)
    # ∂T/∂F를 두 축의 보존식에 더한다.
    rotor_node = port_node(view, rotor_port)
    case_node = port_node(view, case_port)
    north_node = port_node(view, north_port)
    south_node = port_node(view, south_port)
    add_jacobian!(jacobian, rotor_node, north_node, torque_slope_N_m_A)
    add_jacobian!(jacobian, rotor_node, south_node, -torque_slope_N_m_A)
    add_jacobian!(jacobian, case_node, north_node, -torque_slope_N_m_A)
    add_jacobian!(jacobian, case_node, south_node, torque_slope_N_m_A)
    return nothing
end

"""
    RotatingAirGap(; rotor_pole_pairs=5, stator_teeth=9, remanent_flux_density_T=0.4, magnet_thickness_m=5e-3,
                   relative_permeability=1.05, air_gap_m=1e-3, rotor_radius_m=0.065, stack_length_m=0.05,
                   tooth_number=1, initial_angle_rad=0, instrumented=false)

Simscape Electrical Rotating Air Gap다. 표면 자석 회전자와 고정자 치 하나 사이의 공극이다.
포트 (R, C, N, S): R, C는 회전 축 (Simscape 포트 순서 L1, L2), N, S는 자기 포트다.
θ는 C 축 각에서 R 축 각을 뺀 상대각이고 상태다 (dθ/dt = ω_C − ω_R, 처음 값 `initial_angle_rad`).
F = mmf_N − mmf_S, 치 번호 n = `tooth_number`로

    A = 2π r l/N_s,   P = μ₀ A/(g + l_m/μ_r)   (각도와 무관)
    Φ = B₀ A (l_m/μ_r)/(g + l_m/μ_r) · sin β/β,   β = N_r π/N_s
    α = N_r (θ − (n − 1) 2π/N_s)
    φ = P F − Φ cos α
    T = N_r Φ F sin α + N_r Φ² (μ_r g/l_m)/(2P) sin 2α

이다. φ는 N에서 S로 지나는 자속 [Wb], T는 C 축을 θ가 커지는 쪽으로 미는 토크 [N·m] (R 축에는 −T)다.
`instrumented=true`면 출력 (F [A], φ [Wb], T [N·m], θ [deg])을 낸다. 고장 (자석 감자) 기능은 없다.
"""
struct RotatingAirGap <: Component
    geometry::AirGapGeometry
    tooth_number::Int
    initial_angle_rad::Float64
    instrumented::Bool
end

function RotatingAirGap(; rotor_pole_pairs=5, stator_teeth=9, remanent_flux_density_T=0.4, magnet_thickness_m=5e-3,
                        relative_permeability=1.05, air_gap_m=1e-3, rotor_radius_m=0.065, stack_length_m=0.05,
                        tooth_number=1, initial_angle_rad=0, instrumented=false)
    geometry = air_gap_geometry(rotor_pole_pairs, stator_teeth, remanent_flux_density_T, magnet_thickness_m,
        relative_permeability, air_gap_m, rotor_radius_m, stack_length_m)
    tooth = air_gap_integer(tooth_number, :tooth_number)
    if tooth > geometry.stator_teeth
        throw(ArgumentError("tooth_number must not exceed stator_teeth"))
    end
    return RotatingAirGap(geometry, tooth, finite_electrical_parameter(initial_angle_rad, :initial_angle_rad),
        Bool(instrumented))
end

port_domains(::RotatingAirGap) = (MechanicalRotational, MechanicalRotational, Magnetic, Magnetic)
component_states(::RotatingAirGap) = 1
initial_states(component::RotatingAirGap) = [component.initial_angle_rad]
component_outputs(component::RotatingAirGap) = component.instrumented ? 4 : 0
# 토크의 야코비안 ∂T/∂F가 각도 상태를 따른다.
is_linear(::RotatingAirGap) = false

@inline function evaluate!(residual, jacobian, component::RotatingAirGap, view, point, mode)
    angle_rad = state(point, view, 1)
    return stamp_air_gap_tooth!(residual, jacobian, component.geometry, view, point, 1, 2, 3, 4, angle_rad,
        component.tooth_number)
end

@inline function state_derivatives!(dx, component::RotatingAirGap, view, point, mode)
    # dθ/dt = ω_C − ω_R.
    dx[view.states[1]] = ee_relative_speed(point, view, 2, 1)
    return nothing
end

@inline function component_outputs!(y, component::RotatingAirGap, view, point, mode)
    if component.instrumented
        angle_rad = state(point, view, 1)
        mmf_A = across(point, view, 3) - across(point, view, 4)
        flux_Wb, torque_N_m, _ = air_gap_tooth(component.geometry, angle_rad, mmf_A, component.tooth_number)
        y[view.outputs[1]] = mmf_A
        y[view.outputs[2]] = flux_Wb
        y[view.outputs[3]] = torque_N_m
        y[view.outputs[4]] = rad2deg(angle_rad)
    end
    return nothing
end

"""
    MagneticRotor(; rotor_pole_pairs=5, stator_teeth=9, remanent_flux_density_T=0.4, magnet_thickness_m=5e-3,
                  relative_permeability=1.05, air_gap_m=1e-3, rotor_radius_m=0.065, stack_length_m=0.05,
                  initial_angle_rad=0, instrumented=false)

Simscape Electrical Magnetic Rotor다. `RotatingAirGap`을 치마다 하나씩 (n = 1 … N_s) 한 축에 단 것과 같다.
포트 (R, C, N₁, …, N_{N_s}, S₁, …, S_{N_s}): 치 n의 자기 포트는 (N_n, S_n)이다 (Simscape의 길이 N_s 배열 포트를
치마다 나눈 것). 각도 상태 θ (dθ/dt = ω_C − ω_R) 하나를 모든 치가 나눠 쓴다. 치 n의 자속과 토크는

    φ_n = P F_n − Φ cos α_n,   T_n = N_r Φ F_n sin α_n + N_r Φ² (μ_r g/l_m)/(2P) sin 2α_n,
    α_n = N_r (θ − (n − 1) 2π/N_s)

이고 축 토크는 T = Σ T_n이다. `instrumented=true`면 출력 (F₁, φ₁, T₁, F₂, φ₂, T₂, …, θ [deg])을 낸다.
고장 기능은 없다.
"""
struct MagneticRotor <: Component
    geometry::AirGapGeometry
    initial_angle_rad::Float64
    instrumented::Bool
end

function MagneticRotor(; rotor_pole_pairs=5, stator_teeth=9, remanent_flux_density_T=0.4, magnet_thickness_m=5e-3,
                       relative_permeability=1.05, air_gap_m=1e-3, rotor_radius_m=0.065, stack_length_m=0.05,
                       initial_angle_rad=0, instrumented=false)
    geometry = air_gap_geometry(rotor_pole_pairs, stator_teeth, remanent_flux_density_T, magnet_thickness_m,
        relative_permeability, air_gap_m, rotor_radius_m, stack_length_m)
    return MagneticRotor(geometry, finite_electrical_parameter(initial_angle_rad, :initial_angle_rad),
        Bool(instrumented))
end

function port_domains(component::MagneticRotor)
    teeth = component.geometry.stator_teeth
    return (MechanicalRotational, MechanicalRotational, ntuple(_ -> Magnetic, 2 * teeth)...)
end
component_states(::MagneticRotor) = 1
initial_states(component::MagneticRotor) = [component.initial_angle_rad]
component_outputs(component::MagneticRotor) = component.instrumented ? 3 * component.geometry.stator_teeth + 1 : 0
is_linear(::MagneticRotor) = false

# 치 n의 N 포트와 S 포트 번호.
@inline rotor_north_port(::MagneticRotor, tooth) = 2 + tooth
@inline rotor_south_port(component::MagneticRotor, tooth) = 2 + component.geometry.stator_teeth + tooth

@inline function evaluate!(residual, jacobian, component::MagneticRotor, view, point, mode)
    angle_rad = state(point, view, 1)
    for n in 1:component.geometry.stator_teeth
        stamp_air_gap_tooth!(residual, jacobian, component.geometry, view, point, 1, 2, rotor_north_port(component, n),
            rotor_south_port(component, n), angle_rad, n)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::MagneticRotor, view, point, mode)
    # dθ/dt = ω_C − ω_R.
    dx[view.states[1]] = ee_relative_speed(point, view, 2, 1)
    return nothing
end

@inline function component_outputs!(y, component::MagneticRotor, view, point, mode)
    if component.instrumented
        angle_rad = state(point, view, 1)
        teeth = component.geometry.stator_teeth
        for n in 1:teeth
            mmf_A = across(point, view, rotor_north_port(component, n)) - across(point, view, rotor_south_port(component, n))
            flux_Wb, torque_N_m, _ = air_gap_tooth(component.geometry, angle_rad, mmf_A, n)
            y[view.outputs[3n - 2]] = mmf_A
            y[view.outputs[3n - 1]] = flux_Wb
            y[view.outputs[3n]] = torque_N_m
        end
        y[view.outputs[3 * teeth + 1]] = rad2deg(angle_rad)
    end
    return nothing
end
