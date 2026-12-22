# Driveline Gears/Transmission: 기어 선택 신호로 기어비를 고르는 변속기 (기어 + 출력 쪽 마찰 클러치).
# 보호 `.sscp`라 문서 식과 PC MATLAB 탐침 (2026-12-22)을 따른다.

const GEAR_TRANSMISSION_LOCKED = 0
const GEAR_TRANSMISSION_SLIP_POSITIVE = 1
const GEAR_TRANSMISSION_SLIP_NEGATIVE = 2
const GEAR_TRANSMISSION_FREE = 3

"""
    GearTransmission(; gear_ratios=[2.3, 1.6, 1.2, 1, 0.8, 0.6], reverse_ratio=-3, slip_torque_N_m=1000,
                     locked_torque_N_m=2000)

Simscape Driveline Transmission (Gears). 포트 (B 입력 축, F 출력 축), 입력은 기어 선택 G 하나다.
기어 k = round(clamp(G, −1, N))이고 (N = 전진 기어 수) 0은 중립, −1은 후진이다. 구조는 이상 기어
(ω_g = ω_B / r_k) 뒤에 F 쪽 마찰 클러치가 있는 꼴이다. 내부 미지수는 클러치가 F에 주는 토크 τ_c [N·m]이고

    q_B = τ_c / r_k,  q_F = −τ_c   (일률 보존: r τ_B + τ_F = 0)
    고착:   ω_B / r_k − ω_F = 0,   |τ_c| ≤ τ_locked
    미끄럼: τ_c = ±τ_slip,         S = ω_B / r_k − ω_F의 부호
    중립:   τ_c = 0

이다. G가 다른 기어로 넘어가면 클러치가 미끄럼으로 들어가고 (S = 0이면 바로 고착), S가 0을 지나면 고착,
고착 토크가 τ_locked를 넘으면 미끄럼이다. 처음은 중립에서 시작해 G로 바로 정리한다.
MATLAB 탐침: 미끄럼 토크는 정확히 1000 N·m, 고착 한계 ±2000 N·m, 중립 토크 0, 후진 ω_B = −3 ω_F이다.
원본의 기어 각 어긋남 안정화 항 (k_p, k_v)은 결과에 거의 영향이 없어 이상 구속으로 둔다. 효율·점성 손실과
시간 전환 모델, 열 포트는 아직 없다.

모드는 10 (k + 1) + c이고 c는 0 고착, 1 양의 미끄럼, 2 음의 미끄럼, 3 중립이다.
"""
struct GearTransmission <: Component
    gear_ratios::Vector{Float64}
    reverse_ratio::Float64
    slip_torque_N_m::Float64
    locked_torque_N_m::Float64

    function GearTransmission(; gear_ratios=[2.3, 1.6, 1.2, 1.0, 0.8, 0.6], reverse_ratio=-3, slip_torque_N_m=1000,
                              locked_torque_N_m=2000)
        ratios = Float64.(collect(gear_ratios))
        if isempty(ratios) || any(ratio -> ratio <= 0, ratios)
            throw(ArgumentError("gear_ratios must be positive"))
        end
        if reverse_ratio >= 0
            throw(ArgumentError("reverse_ratio must be negative"))
        end
        slip_torque = checked_positive_parameter(slip_torque_N_m, :slip_torque_N_m)
        locked_torque = checked_positive_parameter(locked_torque_N_m, :locked_torque_N_m)
        if locked_torque < slip_torque
            throw(ArgumentError("locked_torque_N_m must be at least slip_torque_N_m"))
        end
        return new(ratios, Float64(reverse_ratio), slip_torque, locked_torque)
    end
end

port_domains(::GearTransmission) = (MechanicalRotational, MechanicalRotational)
component_inputs(::GearTransmission) = 1
component_internals(::GearTransmission) = 1
component_guards(::GearTransmission) = 2
guard_directions(::GearTransmission) = (1, 1)
is_linear(::GearTransmission) = false
initial_mode(::GearTransmission) = 10 + GEAR_TRANSMISSION_FREE

"""
    selected_gear(transmission, signal)

기어 신호에서 기어 k = round(clamp(G, −1, N))를 반환한다.
"""
selected_gear(transmission::GearTransmission, signal) =
    round(Int, min(max(signal, -1.0), Float64(length(transmission.gear_ratios))))

# 모드에서 (기어, 클러치 상태)를 꺼낸다.
@inline gear_transmission_parts(mode) = (div(mode, 10) - 1, mod(mode, 10))

"""
    gear_transmission_ratio(transmission, gear)

기어 k의 기어비 r_k다 (중립은 1로 두며 토크를 전하지 않는다).
"""
function gear_transmission_ratio(transmission::GearTransmission, gear)
    if gear >= 1
        return transmission.gear_ratios[gear]
    elseif gear == -1
        return transmission.reverse_ratio
    end
    return 1.0
end

@inline function gear_transmission_slip(transmission::GearTransmission, gear, view, point)
    return across(point, view, 1) / gear_transmission_ratio(transmission, gear) - across(point, view, 2)
end

@inline function evaluate!(residual, jacobian, transmission::GearTransmission, view, point, mode)
    gear, clutch = gear_transmission_parts(mode)
    ratio = gear_transmission_ratio(transmission, gear)
    torque_N_m = internal(point, view, 1)
    row = view.internals[1]
    input_node = port_node(view, 1)
    output_node = port_node(view, 2)
    add_flow!(residual, view, 1, torque_N_m / ratio)
    add_flow!(residual, view, 2, -torque_N_m)
    add_jacobian!(jacobian, input_node, row, 1 / ratio)
    add_jacobian!(jacobian, output_node, row, -1.0)
    if clutch == GEAR_TRANSMISSION_LOCKED
        add_equation!(residual, view, 1, gear_transmission_slip(transmission, gear, view, point))
        add_jacobian!(jacobian, row, input_node, 1 / ratio)
        add_jacobian!(jacobian, row, output_node, -1.0)
        return nothing
    end
    if clutch == GEAR_TRANSMISSION_SLIP_POSITIVE
        target_N_m = transmission.slip_torque_N_m
    elseif clutch == GEAR_TRANSMISSION_SLIP_NEGATIVE
        target_N_m = -transmission.slip_torque_N_m
    else
        target_N_m = 0.0
    end
    add_equation!(residual, view, 1, torque_N_m - target_N_m)
    add_jacobian!(jacobian, row, row, 1.0)
    return nothing
end

@inline function guards!(guard_values, transmission::GearTransmission, view, point, mode)
    gear, clutch = gear_transmission_parts(mode)
    # 감시 1: 기어 신호가 지금 기어의 반올림 띠 (k ± 0.5)를 벗어난다.
    signal = min(max(input(point, view, 1), -1.0), Float64(length(transmission.gear_ratios)))
    guard_values[view.guards[1]] = abs(signal - gear) - 0.5
    # 감시 2: 고착은 토크 한계를 넘을 때, 미끄럼은 S가 0을 지날 때.
    if clutch == GEAR_TRANSMISSION_LOCKED
        guard_values[view.guards[2]] = abs(internal(point, view, 1)) - transmission.locked_torque_N_m
    elseif clutch == GEAR_TRANSMISSION_SLIP_POSITIVE
        guard_values[view.guards[2]] = -gear_transmission_slip(transmission, gear, view, point)
    elseif clutch == GEAR_TRANSMISSION_SLIP_NEGATIVE
        guard_values[view.guards[2]] = gear_transmission_slip(transmission, gear, view, point)
    else
        guard_values[view.guards[2]] = -1.0
    end
    return nothing
end

function next_mode(transmission::GearTransmission, mode, guard, view, point)
    gear, clutch = gear_transmission_parts(mode)
    if guard == 1
        new_gear = selected_gear(transmission, input(point, view, 1))
        if new_gear == gear
            return mode
        end
        if new_gear == 0
            return 10 * (new_gear + 1) + GEAR_TRANSMISSION_FREE
        end
        slip = gear_transmission_slip(transmission, new_gear, view, point)
        if slip > 0
            return 10 * (new_gear + 1) + GEAR_TRANSMISSION_SLIP_POSITIVE
        elseif slip < 0
            return 10 * (new_gear + 1) + GEAR_TRANSMISSION_SLIP_NEGATIVE
        end
        return 10 * (new_gear + 1) + GEAR_TRANSMISSION_LOCKED
    end
    if clutch == GEAR_TRANSMISSION_LOCKED
        direction = internal(point, view, 1) > 0 ? GEAR_TRANSMISSION_SLIP_POSITIVE : GEAR_TRANSMISSION_SLIP_NEGATIVE
        return 10 * (gear + 1) + direction
    elseif clutch == GEAR_TRANSMISSION_FREE
        return mode
    end
    return 10 * (gear + 1) + GEAR_TRANSMISSION_LOCKED
end
