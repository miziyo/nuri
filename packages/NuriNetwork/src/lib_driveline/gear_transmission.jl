# Driveline Gears/Transmission: 기어 선택 신호로 기어비를 고르는 변속기 (기어 + 출력 쪽 마찰 클러치).
# 보호 `.sscp`라 문서 식과 PC MATLAB 탐침 (2026-12-22)을 따른다.

const GEAR_TRANSMISSION_LOCKED = 0
const GEAR_TRANSMISSION_SLIP_POSITIVE = 1
const GEAR_TRANSMISSION_SLIP_NEGATIVE = 2
const GEAR_TRANSMISSION_FREE = 3

"""
    GearTransmission(; gear_ratios=[2.3, 1.6, 1.2, 1, 0.8, 0.6], reverse_ratio=-3, slip_torque_N_m=1000,
                     locked_torque_N_m=2000, friction_model=:none, efficiency=0.95,
                     gear_efficiencies=fill(0.95, length(gear_ratios)), reverse_efficiency=0.9,
                     power_threshold_W=1e-3, viscous_N_m_s_rad=(0, 0))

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
원본의 기어 각 어긋남 안정화 항 (k_p, k_v)은 결과에 거의 영향이 없어 이상 구속으로 둔다.

손실 (작업 216, MATLAB 탐침): 기어를 지나는 일률 P = τ_c ω_B / r_k의 부호로 구동 쪽을 정한다.

    P > 0 (B가 구동): q_B = τ_c / (r_k η_s),   P < 0 (F가 구동): q_B = τ_c η_s / r_k
    η_s = 1 − (1 − η) tanh(4 |P| / P_th)

받는 쪽 토크가 주는 쪽 토크의 η배다. friction_model=:none은 η = 1, :constant는 모든 기어 (후진 포함)에
`efficiency`, :gear는 전진 기어 k에 `gear_efficiencies[k]`, 후진에 `reverse_efficiency`를 쓴다.
P_th 근처 매끈 함수는 보호 블록이라 확인하지 못해 tanh(4x)로 둔다 (탐침 표와 x = 0.04에서 0.02 차이,
x > 0.5에서 0.005 이내. 기본 P_th = 1 mW에서는 영향이 거의 없다). 점성 [b_B, b_F]는 각 축에 b ω를 더한다.
시간 전환 모델과 열 포트는 아직 없다.

모드는 10 (k + 1) + c이고 c는 0 고착, 1 양의 미끄럼, 2 음의 미끄럼, 3 중립이다.
"""
struct GearTransmission <: Component
    gear_ratios::Vector{Float64}
    reverse_ratio::Float64
    slip_torque_N_m::Float64
    locked_torque_N_m::Float64
    gear_efficiencies::Vector{Float64}
    reverse_efficiency::Float64
    power_threshold_W::Float64
    viscous_input_N_m_s_rad::Float64
    viscous_output_N_m_s_rad::Float64

    function GearTransmission(; gear_ratios=[2.3, 1.6, 1.2, 1.0, 0.8, 0.6], reverse_ratio=-3, slip_torque_N_m=1000,
                              locked_torque_N_m=2000, friction_model=:none, efficiency=0.95,
                              gear_efficiencies=fill(0.95, length(gear_ratios)), reverse_efficiency=0.9,
                              power_threshold_W=1e-3, viscous_N_m_s_rad=(0, 0))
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
        efficiencies, reverse = gear_transmission_efficiencies(friction_model, length(ratios), efficiency,
            gear_efficiencies, reverse_efficiency)
        if length(viscous_N_m_s_rad) != 2
            throw(ArgumentError("viscous_N_m_s_rad must have two values (B, F)"))
        end
        return new(ratios, Float64(reverse_ratio), slip_torque, locked_torque, efficiencies, reverse,
            checked_positive_parameter(power_threshold_W, :power_threshold_W),
            checked_nonnegative_parameter(viscous_N_m_s_rad[1], :viscous_N_m_s_rad),
            checked_nonnegative_parameter(viscous_N_m_s_rad[2], :viscous_N_m_s_rad))
    end
end

# 손실 모델에서 (전진 기어별 효율, 후진 효율)을 만든다.
function gear_transmission_efficiencies(friction_model, gear_count, efficiency, gear_efficiencies, reverse_efficiency)
    checked_efficiency(value) = 0 < value <= 1 ? Float64(value) :
        throw(ArgumentError("efficiencies must be in (0, 1]"))
    if friction_model == :none
        return ones(gear_count), 1.0
    elseif friction_model == :constant
        value = checked_efficiency(efficiency)
        return fill(value, gear_count), value
    elseif friction_model == :gear
        if length(gear_efficiencies) != gear_count
            throw(ArgumentError("gear_efficiencies must have one value per forward gear"))
        end
        return checked_efficiency.(collect(gear_efficiencies)), checked_efficiency(reverse_efficiency)
    end
    throw(ArgumentError("friction_model must be :none, :constant or :gear"))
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

"""
    gear_transmission_efficiency(transmission, gear)

기어 k의 효율 η다 (중립은 1).
"""
function gear_transmission_efficiency(transmission::GearTransmission, gear)
    if gear >= 1
        return transmission.gear_efficiencies[gear]
    elseif gear == -1
        return transmission.reverse_efficiency
    end
    return 1.0
end

"""
    gear_transmission_loss_factor(transmission, gear, power_W)

q_B = f τ_c / r_k의 손실 계수 f와 ∂f/∂P를 반환한다. P > 0이면 f = 1 / η_s, 아니면 f = η_s다.
"""
function gear_transmission_loss_factor(transmission::GearTransmission, gear, power_W)
    loss = 1 - gear_transmission_efficiency(transmission, gear)
    if loss == 0
        return 1.0, 0.0
    end
    scale = 4 / transmission.power_threshold_W
    smoothing = tanh(scale * abs(power_W))
    effective = 1 - loss * smoothing
    # ∂η_s/∂|P| = −(1 − η) 4 / P_th sech²; 두 쪽 모두 ∂f/∂P는 같은 부호로 이어진다.
    slope = loss * scale * (1 - smoothing^2)
    if power_W > 0
        return 1 / effective, slope / effective^2
    end
    return effective, slope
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
    # 손실 계수 f (일률 P = τ_c ω_B / r_k의 함수): q_B = f τ_c / r_k.
    input_speed = across(point, view, 1)
    factor, factor_slope = gear_transmission_loss_factor(transmission, gear, torque_N_m * input_speed / ratio)
    add_flow!(residual, view, 1, factor * torque_N_m / ratio)
    add_flow!(residual, view, 2, -torque_N_m)
    add_jacobian!(jacobian, input_node, row, factor / ratio + torque_N_m * factor_slope * input_speed / ratio^2)
    add_jacobian!(jacobian, input_node, input_node, torque_N_m^2 * factor_slope / ratio^2)
    add_jacobian!(jacobian, output_node, row, -1.0)
    add_shaft_viscous!(residual, jacobian, view, point, 1, transmission.viscous_input_N_m_s_rad)
    add_shaft_viscous!(residual, jacobian, view, point, 2, transmission.viscous_output_N_m_s_rad)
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
