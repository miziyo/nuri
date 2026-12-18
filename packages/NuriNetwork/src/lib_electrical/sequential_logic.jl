# 작업 305c: 순차 논리 (D Flip-Flop, D Latch, S-R Latch), 선형 출력 모델.
#
# 식 출처는 MathWorks 문서다. 입력·출력 단은 305b CMOS 게이트와 같다 (`LogicOutputStage`): 입력 논리 값은
# v > V_th = (V_IL + V_IH)/2, 출력은 V_OH 또는 V_OL 원천 + R_out, 전파 지연이 있으면 출력 용량 C_out = t_pd/R_out.
#
# 기억 (저장된 Q)은 부품 모드에 둔다. 회로망은 도함수를 계산할 때마다 (시험 점 포함) 모드를 정리하므로, 기억을
# 입력 전압에서 다시 계산하면 거절된 걸음의 시험 점이 Q를 미리 바꾼다. 그래서 모드는 입력마다 "확정된 논리 값"
# 비트와 Q 비트를 갖고, 둘은 실제 사건 (`apply_event!` → `next_mode`)에서만 바뀐다. 입력 감시 함수는 양쪽 교차
# (방향 0)라서 모드 정리는 `settled_mode`만 부르고, `settled_mode`는 시작 표시 비트가 있을 때만 (처음 한 번)
# 입력 전압에서 확정 비트와 Q를 정한다. 한 걸음 안에서 같은 입력이 두 번 교차하면 놓친다 (사건 검출의 한계).

# 모드 비트: 1 = 입력 1 확정 값, 2 = 입력 2 확정 값, 4 = Q, 8 = 시작 표시.
const EE_SEQUENTIAL_Q_BIT = 4
const EE_SEQUENTIAL_START_BIT = 8

"""
    EESequentialLogic

순차 논리 블록 (`DFlipFlop`, `DLatch`, `SRLatch`)의 공통 형이다. 입력 둘, 모드에 확정 입력 값과 Q를 둔다.
"""
abstract type EESequentialLogic <: Component end

"""
    DFlipFlop(; edge=:falling, low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0,
              high_output_V=5, output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low)

D Flip-Flop이다. 포트 (D, Clk, Q, !Q). 활성 클록 가장자리 (edge = :falling이면 Clk 1→0, :rising이면 0→1)에서
Qₙ = Dₙ, 그 밖에는 Qₙ = Qₙ₋₁이다. !Q = not Q. 출력 원천은 Q (또는 !Q)가 1이면 V_OH, 0이면 V_OL이다.

    C_in dv_k/dt = i_k,   C_out dv_Q/dt = (V_Q − v_Q)/R_out + i_Q   (C_out = t_pd/R_out)

처음 Q는 initial_output이다. Invalid 포트 (설정·유지 시간)는 없다.
"""
struct DFlipFlop <: EESequentialLogic
    rising_edge::Bool
    threshold_V::Float64
    stage::LogicOutputStage
end

function DFlipFlop(; edge=:falling, low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0,
        high_output_V=5, output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low)
    if edge != :falling && edge != :rising
        throw(ArgumentError("edge must be :falling or :rising"))
    end
    low_V, high_V = ee_check_input_levels(low_input_V, high_input_V)
    stage = LogicOutputStage(input_capacitance_F, low_output_V, high_output_V, output_resistance_Ohm,
        propagation_delay_s, initial_output)
    return DFlipFlop(edge == :rising, (low_V + high_V) / 2, stage)
end

"""
    DLatch(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
           output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low)

D Latch다. 포트 (D, E, Q, !Q). E = 1이면 Qₙ = Dₙ, E = 0이면 Qₙ = Qₙ₋₁이다. !Q = not Q. 입력·출력 단의 식은
`DFlipFlop`과 같다. 처음 Q는 처음 E가 0일 때만 initial_output이고, E가 1이면 처음 D다.
"""
struct DLatch <: EESequentialLogic
    threshold_V::Float64
    stage::LogicOutputStage
end

function DLatch(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
        output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low)
    low_V, high_V = ee_check_input_levels(low_input_V, high_input_V)
    stage = LogicOutputStage(input_capacitance_F, low_output_V, high_output_V, output_resistance_Ohm,
        propagation_delay_s, initial_output)
    return DLatch((low_V + high_V) / 2, stage)
end

"""
    SRLatch(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
            output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low)

S-R Latch다. 포트 (S, R, Q). 진리표: S = 0, R = 0이면 Qₙ = Qₙ₋₁, R = 1이면 Qₙ = 0 (S = 1, R = 1 포함),
S = 1, R = 0이면 Qₙ = 1이다. 입력·출력 단의 식은 `DFlipFlop`과 같다.
"""
struct SRLatch <: EESequentialLogic
    threshold_V::Float64
    stage::LogicOutputStage
end

function SRLatch(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
        output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low)
    low_V, high_V = ee_check_input_levels(low_input_V, high_input_V)
    stage = LogicOutputStage(input_capacitance_F, low_output_V, high_output_V, output_resistance_Ohm,
        propagation_delay_s, initial_output)
    return SRLatch((low_V + high_V) / 2, stage)
end

ee_sequential_outputs(::EESequentialLogic) = 2
ee_sequential_outputs(::SRLatch) = 1

"""
    sequential_next_q(component, old_bits, new_bits, q)

확정 입력 값이 old_bits에서 new_bits로 바뀔 때 새 Q다. old_bits가 `nothing`이면 시작이다 (가장자리 없음).
bits = (입력 1, 입력 2)이고 D Flip-Flop은 (D, Clk), D Latch는 (D, E), S-R Latch는 (S, R)이다.
"""
function sequential_next_q(component::DFlipFlop, old_bits, new_bits, q)
    if old_bits === nothing
        return q
    end
    old_clock = old_bits[2]
    new_clock = new_bits[2]
    active = component.rising_edge ? (!old_clock & new_clock) : (old_clock & !new_clock)
    if active
        return new_bits[1]
    end
    return q
end

function sequential_next_q(::DLatch, old_bits, new_bits, q)
    if new_bits[2]
        return new_bits[1]
    end
    return q
end

function sequential_next_q(::SRLatch, old_bits, new_bits, q)
    if new_bits[2]
        return false
    end
    if new_bits[1]
        return true
    end
    return q
end

ee_sequential_bits(mode) = (ee_mode_bit(mode, 1), ee_mode_bit(mode, 2))
ee_sequential_q(mode) = (mode & EE_SEQUENTIAL_Q_BIT) != 0

function ee_sequential_mode(bits, q)
    mode = q ? EE_SEQUENTIAL_Q_BIT : 0
    if bits[1]
        mode += 1
    end
    if bits[2]
        mode += 2
    end
    return mode
end

port_domains(component::EESequentialLogic) = ntuple(_ -> Electrical, 2 + ee_sequential_outputs(component))
component_states(component::EESequentialLogic) =
    ee_logic_state_count(component.stage, 2, ee_sequential_outputs(component))
component_internals(component::EESequentialLogic) =
    ee_logic_internal_count(component.stage, 2, ee_sequential_outputs(component))

function ee_sequential_output_highs(component::EESequentialLogic, q)
    if ee_sequential_outputs(component) == 2
        return (q, !q)
    end
    return (q,)
end

initial_states(component::EESequentialLogic) =
    ee_logic_initial_states(component.stage, 2, ee_sequential_output_highs(component, component.stage.initial_high))
initial_mode(component::EESequentialLogic) =
    (component.stage.initial_high ? EE_SEQUENTIAL_Q_BIT : 0) + EE_SEQUENTIAL_START_BIT
component_guards(::EESequentialLogic) = 2
guard_directions(::EESequentialLogic) = (0, 0)

# 입력 k의 감시 함수 g_k = v_k − V_th가 0을 지나는 실제 사건에서 확정 값 k를 뒤집고 Q를 새로 정한다.
function next_mode(component::EESequentialLogic, mode, guard)
    old_bits = ee_sequential_bits(mode)
    new_mode = xor(mode & (EE_SEQUENTIAL_Q_BIT - 1), 1 << (guard - 1))
    new_bits = ee_sequential_bits(new_mode)
    q = sequential_next_q(component, old_bits, new_bits, ee_sequential_q(mode))
    return ee_sequential_mode(new_bits, q)
end

# 시작 표시가 있으면 입력 전압에서 확정 값과 처음 Q를 정한다. 그 밖에는 모드를 바꾸지 않는다 (시험 점 보호).
function settled_mode(component::EESequentialLogic, view, point, mode)
    if (mode & EE_SEQUENTIAL_START_BIT) == 0
        return mode
    end
    bits = (ee_logic_input_V(component.stage, view, point, 1) > component.threshold_V,
        ee_logic_input_V(component.stage, view, point, 2) > component.threshold_V)
    q = sequential_next_q(component, nothing, bits, ee_sequential_q(mode))
    return ee_sequential_mode(bits, q)
end

@inline function guards!(values, component::EESequentialLogic, view, point, mode)
    for k in 1:2
        values[view.guards[k]] = ee_logic_input_V(component.stage, view, point, k) - component.threshold_V
    end
    return nothing
end

ee_sequential_output_ports(component::EESequentialLogic) = ee_sequential_outputs(component) == 2 ? (3, 4) : (3,)

@inline function evaluate!(residual, jacobian, component::EESequentialLogic, view, point, mode)
    ee_stamp_logic!(residual, jacobian, component.stage, view, point, 2, ee_sequential_output_ports(component),
        ee_sequential_output_highs(component, ee_sequential_q(mode)))
    return nothing
end

@inline function state_derivatives!(dx, component::EESequentialLogic, view, point, mode)
    ee_logic_derivatives!(dx, component.stage, view, point, 2,
        ee_sequential_output_highs(component, ee_sequential_q(mode)))
    return nothing
end
