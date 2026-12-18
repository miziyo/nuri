# Driveline Crankshaft (엔진 부품): 실린더 일률 입력을 크랭크 토크로 바꾸고 크랭크 각을 낸다.
# 식과 기본값은 `.ssc` (PC 원본, 저장소에 올리지 않음)를 따른다.

"""
    Crankshaft(; cylinders=1, initial_angle_deg=0, two_cylinder_offset_deg=270, speed_threshold_rad_s=0.1)

Simscape Driveline Crankshaft. 포트 F 하나, 입력은 실린더 일률 P₁…P_n [W] (n = 1~4), 출력은 실린더별
크랭크 위치 [°] n개와 속도 ω [rad/s]다. 상태는 크랭크 각 ca [°] (dca/dt = ω 180/π)이고

    τ = P / ω  (ω ≥ ω_th),  τ = P (2 / ω_th − ω / ω_th²)  (ω < ω_th),  P = Σ Pᵢ
    crkposᵢ = mod(ca + offsetᵢ, 720)

이다. τ는 F를 양으로 돌린다. 오프셋은 1기통 0, 2기통 (0, Δ), 3기통 (0, 240, 480), 4기통 점화 순서
1-3-4-2로 (0, 180, 540, 360) [°]다. 관성은 없다 (바깥 관성 블록이 준다). 평균 일률 표본 출력은 아직 없다.
"""
struct Crankshaft <: Component
    cylinders::Int
    offsets_deg::Vector{Float64}
    initial_angle_deg::Float64
    speed_threshold_rad_s::Float64

    function Crankshaft(; cylinders=1, initial_angle_deg=0, two_cylinder_offset_deg=270, speed_threshold_rad_s=0.1)
        if cylinders ∉ (1, 2, 3, 4)
            throw(ArgumentError("cylinders must be 1, 2, 3 or 4"))
        end
        offset_deg = finite_mechanical_parameter(two_cylinder_offset_deg, :two_cylinder_offset_deg)
        offsets = ([0.0], [0.0, offset_deg], [0.0, 240.0, 480.0], [0.0, 180.0, 540.0, 360.0])[cylinders]
        initial_angle_deg = finite_mechanical_parameter(initial_angle_deg, :initial_angle_deg)
        speed_threshold_rad_s = checked_positive_parameter(speed_threshold_rad_s, :speed_threshold_rad_s)
        return new(Int(cylinders), offsets, initial_angle_deg, speed_threshold_rad_s)
    end
end

port_domains(::Crankshaft) = (MechanicalRotational,)
component_states(::Crankshaft) = 1
component_inputs(crank::Crankshaft) = crank.cylinders
component_outputs(crank::Crankshaft) = crank.cylinders + 1
is_linear(::Crankshaft) = false
initial_states(crank::Crankshaft) = [crank.initial_angle_deg]

"""
    crank_torque(crank, power_W, speed_rad_s)

일률 P와 속도 ω에서 크랭크 토크 τ [N·m]와 ∂τ/∂ω를 반환한다.
"""
@inline function crank_torque(crank::Crankshaft, power_W, speed_rad_s)
    threshold = crank.speed_threshold_rad_s
    if speed_rad_s >= threshold
        return power_W / speed_rad_s, -power_W / speed_rad_s^2
    end
    return power_W * (2 / threshold - speed_rad_s / threshold^2), -power_W / threshold^2
end

@inline function evaluate!(residual, jacobian, crank::Crankshaft, view, point, mode)
    power_W = sum(input(point, view, k) for k in 1:crank.cylinders)
    speed_rad_s = across(point, view, 1) - across(point, view, 2)
    torque_N_m, slope = crank_torque(crank, power_W, speed_rad_s)
    add_flow!(residual, view, 1, -torque_N_m)
    add_flow!(residual, view, 2, torque_N_m)
    stamp_conductance!(jacobian, view, 1, 2, -slope)
    return nothing
end

@inline function state_derivatives!(dx, ::Crankshaft, view, point, mode)
    dx[view.states[1]] = (across(point, view, 1) - across(point, view, 2)) * 180 / pi
    return nothing
end

@inline function component_outputs!(y, crank::Crankshaft, view, point, mode)
    angle_deg = state(point, view, 1)
    for k in 1:crank.cylinders
        y[view.outputs[k]] = mod(angle_deg + crank.offsets_deg[k], 720.0)
    end
    y[view.outputs[crank.cylinders + 1]] = across(point, view, 1) - across(point, view, 2)
    return nothing
end
