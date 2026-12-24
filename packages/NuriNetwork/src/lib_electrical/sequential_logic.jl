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

# D Flip-Flop Simscape 규칙에서 한 사건 뒤에 붙잡은 값 (모드 = 이 기록의 번호).
struct EEFlipFlopRecord
    clock_V::Float64           # C₀
    data_V::Float64            # D₀
    return_pending::Bool       # 활성 에지 뒤 클록이 활성 전압으로 돌아오기를 기다림
    active_V::Float64          # 활성 전압
    hold_pending::Bool         # 유지 시간을 기다림
    edge_s::Float64            # 활성 에지 시각
    q::Bool
    start::Bool
end

"""
    DFlipFlop(; edge=:falling, low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0,
              high_output_V=5, output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low,
              ideal_complement=true, edge_rule=:simscape, hold_time_s=nothing)

D Flip-Flop이다. 포트 (D, Clk, Q, !Q). 활성 클록 가장자리 (edge = :falling이면 Clk 1→0, :rising이면 0→1)에서
Qₙ = Dₙ, 그 밖에는 Qₙ = Qₙ₋₁이다. !Q = not Q. 출력 원천은 Q (또는 !Q)가 1이면 V_OH, 0이면 V_OL이다.

    C_in dv_k/dt = i_k,   C_out dv_Q/dt = (V_Q − v_Q)/R_out + i_Q   (C_out = t_pd/R_out)

처음 Q는 initial_output이다. Invalid 포트 (설정·유지 시간)는 없다.

`ideal_complement=true` (기본, Simscape, docs/problems/173)면 !Q 포트는 출력 저항·지연이 없는 이상 전압
v_!Q = clamp(V_OL + V_OH − v_Q, V_OL, V_OH)다 (v_Q는 Q 포트 전압). false면 예전처럼 !Q도 Q와 같은 출력 단이다.

`edge_rule=:simscape` (기본, PC 측정 docs/problems/312i-pc-latch-probe.md 2절)면 블록이 기준 전압 C₀ (클록),
D₀ (D)을 붙잡는다. 처음 C₀ = D₀ = 0이고, t = 0에 클록이나 D가 V_th 이상이면 둘 다 그때 값이다.
- 클록이 C₀에서, 또는 D가 D₀에서 V_th만큼 달라지면 사건이다. 보통 사건은 C₀, D₀를 지금 값으로 바꾼다.
- 활성 에지 (falling: 클록이 C₀ − V_th로 내려가고 C₀ − V_th ≤ V_th ≤ C₀, rising은 반대)는 C₀만 바꾼다.
  클록이 그 전압 (활성 전압)으로 되돌아오면 D₀를 그때의 D로 바꾼다. 되돌아오기를 기다리는 동안에는 에지와
  같은 방향의 클록 사건이 없다.
- 활성 에지에서 유지 시간 t_hold (기본 min(5 ns, t_pd)) 뒤의 D로 Q = (D > V_th)가 된다.
- 출력 지연은 C_out = (t_pd − t_hold)/R_out이다.
- 극값에서 문턱에 겨우 닿는 경우 (1e-9 V 이내)는 사건으로 보지 않는다.
`edge_rule=:threshold`는 예전 모델이다 (클록이 V_th를 지나는 순간 Q = D, 유지 시간 없음).
"""
struct DFlipFlop <: EESequentialLogic
    rising_edge::Bool
    threshold_V::Float64
    stage::LogicOutputStage
    ideal_complement::Bool
    simscape_rule::Bool
    hold_time_s::Float64
    # Simscape 규칙의 붙잡은 값 기록. 모드는 이 기록의 번호다 (1 = 시작).
    memory::Vector{EEFlipFlopRecord}
end

function DFlipFlop(; edge=:falling, low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0,
        high_output_V=5, output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low,
        ideal_complement=true, edge_rule=:simscape, hold_time_s=nothing)
    if edge != :falling && edge != :rising
        throw(ArgumentError("edge must be :falling or :rising"))
    end
    if edge_rule != :simscape && edge_rule != :threshold
        throw(ArgumentError("edge_rule must be :simscape or :threshold"))
    end
    simscape_rule = edge_rule == :simscape
    # Simscape 기본 유지 시간 5 ns (PC 측정: Q 지연이 t_pd − 5 ns).
    hold_s = hold_time_s === nothing ? (simscape_rule ? min(5e-9, propagation_delay_s) : 0.0) :
        ee_nonnegative_parameter(hold_time_s, :hold_time_s)
    if !simscape_rule && hold_s > 0
        throw(ArgumentError("hold_time_s needs edge_rule = :simscape"))
    end
    if hold_s > propagation_delay_s
        throw(ArgumentError("hold_time_s must not exceed propagation_delay_s"))
    end
    low_V, high_V = ee_check_input_levels(low_input_V, high_input_V)
    stage = LogicOutputStage(input_capacitance_F, low_output_V, high_output_V, output_resistance_Ohm,
        propagation_delay_s - hold_s, initial_output)
    memory = [EEFlipFlopRecord(0.0, 0.0, false, 0.0, false, 0.0, stage.initial_high, true)]
    return DFlipFlop(edge == :rising, (low_V + high_V) / 2, stage, Bool(ideal_complement), simscape_rule, hold_s,
        memory)
end

"""
    DLatch(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
           output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low, ideal_complement=true)

D Latch다. 포트 (D, E, Q, !Q). E = 1이면 Qₙ = Dₙ, E = 0이면 Qₙ = Qₙ₋₁이다. !Q = not Q. 입력·출력 단의 식은
`DFlipFlop`과 같다 (`ideal_complement` 포함). 처음 Q는 처음 E가 0일 때만 initial_output이고, E가 1이면 처음 D다.
"""
struct DLatch <: EESequentialLogic
    threshold_V::Float64
    stage::LogicOutputStage
    ideal_complement::Bool
end

function DLatch(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
        output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low, ideal_complement=true)
    low_V, high_V = ee_check_input_levels(low_input_V, high_input_V)
    stage = LogicOutputStage(input_capacitance_F, low_output_V, high_output_V, output_resistance_Ohm,
        propagation_delay_s, initial_output)
    return DLatch((low_V + high_V) / 2, stage, Bool(ideal_complement))
end

"""
    SRLatch(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
            output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low, output_feedback=true)

S-R Latch다. 포트 (S, R, Q). 입력·출력 단의 식은 `DFlipFlop`과 같다.

`output_feedback=true` (기본, Simscape, docs/problems/178)면 기억 비트가 없고 출력 전압 v_Q가 입력으로 되돌아간다.
f(v) = clamp((v − V_IL)/(V_IH − V_IL), 0, 1)일 때 출력 원천 V = V_OL + (V_OH − V_OL) u이고

    u = 0   (v_S > V_IL이고 v_R > V_IL),   u = (1 − f(v_R)) min(1, f(v_S) + f(v_Q))   (그 밖)

다. 출력이 V_IL을 넘으면 되먹임이 커져 스스로 V_OH까지 간다. v_S, v_R이 V_IL을 지나는 순간은 방향 없는 감시 함수
두 개로 잡는다 (모드 비트 1 = v_S > V_IL, 2 = v_R > V_IL). `output_feedback=false`면 예전 진리표 모델이다:
S = 0, R = 0이면 Qₙ = Qₙ₋₁, R = 1이면 Qₙ = 0 (S = 1, R = 1 포함), S = 1, R = 0이면 Qₙ = 1 (문턱 (V_IL + V_IH)/2).
"""
struct SRLatch <: EESequentialLogic
    threshold_V::Float64
    stage::LogicOutputStage
    low_input_V::Float64
    high_input_V::Float64
    output_feedback::Bool
end

function SRLatch(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
        output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low, output_feedback=true)
    low_V, high_V = ee_check_input_levels(low_input_V, high_input_V)
    stage = LogicOutputStage(input_capacitance_F, low_output_V, high_output_V, output_resistance_Ohm,
        propagation_delay_s, initial_output)
    return SRLatch((low_V + high_V) / 2, stage, low_V, high_V, Bool(output_feedback))
end

ee_sequential_outputs(::EESequentialLogic) = 2
ee_sequential_outputs(::SRLatch) = 1
ee_sequential_ideal_complement(component::EESequentialLogic) = component.ideal_complement
ee_sequential_ideal_complement(::SRLatch) = false
# 출력 단 (원천 + R_out + 지연)을 쓰는 출력 수. 이상 !Q는 출력 단이 아니다.
ee_sequential_stage_outputs(component::EESequentialLogic) =
    ee_sequential_ideal_complement(component) ? 1 : ee_sequential_outputs(component)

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
ee_sequential_q(::EESequentialLogic, mode) = ee_sequential_q(mode)
ee_sequential_q(component::DFlipFlop, mode) =
    component.simscape_rule ? component.memory[mode].q : ee_sequential_q(mode)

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
    ee_logic_state_count(component.stage, 2, ee_sequential_stage_outputs(component))
# 이상 !Q는 마지막 내부 미지수 (!Q 포트로 들어가는 전류)를 쓴다.
component_internals(component::EESequentialLogic) =
    ee_logic_internal_count(component.stage, 2, ee_sequential_stage_outputs(component)) +
    (ee_sequential_ideal_complement(component) ? 1 : 0)

# 출력 단마다 원천 수준.
function ee_sequential_output_highs(component::EESequentialLogic, q)
    if ee_sequential_stage_outputs(component) == 2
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

# 이상 !Q의 clamp는 v_Q 계수를 바꾸므로 선형이 아니다.
is_linear(component::EESequentialLogic) = !ee_sequential_ideal_complement(component)

ee_sequential_output_ports(component::EESequentialLogic) = ee_sequential_stage_outputs(component) == 2 ? (3, 4) : (3,)

@inline function evaluate!(residual, jacobian, component::EESequentialLogic, view, point, mode)
    ee_stamp_logic!(residual, jacobian, component.stage, view, point, 2, ee_sequential_output_ports(component),
        ee_sequential_output_highs(component, ee_sequential_q(component, mode)))
    if ee_sequential_ideal_complement(component)
        # v_!Q − clamp(V_OL + V_OH − v_Q) = 0, 내부 미지수 = !Q 포트로 들어가는 전류.
        k = component_internals(component)
        stage = component.stage
        add_flow!(residual, view, 4, internal(point, view, k))
        add_jacobian!(jacobian, port_node(view, 4), view.internals[k], 1.0)
        mirror_V = stage.low_output_V + stage.high_output_V - across(point, view, 3)
        inside = stage.low_output_V < mirror_V < stage.high_output_V
        target_V = clamp(mirror_V, stage.low_output_V, stage.high_output_V)
        add_equation!(residual, view, k, across(point, view, 4) - target_V)
        add_jacobian!(jacobian, view.internals[k], port_node(view, 4), 1.0)
        if inside
            add_jacobian!(jacobian, view.internals[k], port_node(view, 3), 1.0)
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, component::EESequentialLogic, view, point, mode)
    ee_logic_derivatives!(dx, component.stage, view, point, 2,
        ee_sequential_output_highs(component, ee_sequential_q(component, mode)))
    return nothing
end

# ---------------------------------------------------------------------------------------------------------------
# D Flip-Flop Simscape 규칙 (`edge_rule=:simscape`). 감시 함수 7개, 모두 상승 방향 (양수 = 사건을 지남):
# 1 클록 − (C₀ + V_th), 2 (C₀ − V_th) − 클록, 3 D − (D₀ + V_th), 4 (D₀ − V_th) − D, 5 활성 전압으로 돌아옴,
# 6 t − (에지 + t_hold), 7 시작. 기다리는 것이 없으면 5·6·7은 −1이다. 사건마다 새 기록을 더하고 그 번호를 모드로 쓴다.

# 문턱을 넘었다고 보는 여유 [V]와 활성 에지 판정의 여유 [V].
const EE_FLIP_FLOP_EVENT_MARGIN_V = 1e-9
const EE_FLIP_FLOP_LEVEL_MARGIN_V = 1e-6

component_guards(component::DFlipFlop) = component.simscape_rule ? 7 : 2
guard_directions(component::DFlipFlop) = component.simscape_rule ? ntuple(_ -> 1, 7) : (0, 0)
initial_mode(component::DFlipFlop) =
    component.simscape_rule ? 1 : invoke(initial_mode, Tuple{EESequentialLogic}, component)

function settled_mode(component::DFlipFlop, view, point, mode)
    if component.simscape_rule
        return mode
    end
    return invoke(settled_mode, Tuple{EESequentialLogic, Any, Any, Any}, component, view, point, mode)
end

@inline function guards!(values, component::DFlipFlop, view, point, mode)
    if !component.simscape_rule
        return invoke(guards!, Tuple{Any, EESequentialLogic, Any, Any, Any}, values, component, view, point, mode)
    end
    record = component.memory[mode]
    if record.start
        # 시작 (t = 0)은 감시 함수 7만 본다.
        for k in 1:6
            values[view.guards[k]] = -1.0
        end
        values[view.guards[7]] = 1.0
        return nothing
    end
    threshold = component.threshold_V
    data_V = ee_logic_input_V(component.stage, view, point, 1)
    clock_V = ee_logic_input_V(component.stage, view, point, 2)
    margin = EE_FLIP_FLOP_EVENT_MARGIN_V
    # 활성 에지 뒤 기다리는 동안 에지와 같은 방향의 클록 사건은 없다.
    up_blocked = record.return_pending && component.rising_edge
    down_blocked = record.return_pending && !component.rising_edge
    values[view.guards[1]] = up_blocked ? -1.0 : clock_V - (record.clock_V + threshold) - margin
    values[view.guards[2]] = down_blocked ? -1.0 : (record.clock_V - threshold) - clock_V - margin
    values[view.guards[3]] = data_V - (record.data_V + threshold) - margin
    values[view.guards[4]] = (record.data_V - threshold) - data_V - margin
    # 되돌아옴은 활성 전압을 1e-6 V 지나야 한다 (에지와 같은 순간을 되돌아옴으로 보지 않음).
    returned = (component.rising_edge ? record.active_V - clock_V : clock_V - record.active_V) -
        EE_FLIP_FLOP_LEVEL_MARGIN_V
    values[view.guards[5]] = record.return_pending ? returned : -1.0
    values[view.guards[6]] = record.hold_pending ? point.t - (record.edge_s + component.hold_time_s) : -1.0
    values[view.guards[7]] = -1.0
    return nothing
end

function next_mode(component::DFlipFlop, mode, guard, view, point)
    if !component.simscape_rule
        return next_mode(component, mode, guard)
    end
    record = component.memory[mode]
    threshold = component.threshold_V
    data_V = ee_logic_input_V(component.stage, view, point, 1)
    clock_V = ee_logic_input_V(component.stage, view, point, 2)
    t = point.t
    clock = record.clock_V
    data = record.data_V
    returning = record.return_pending
    active = record.active_V
    holding = record.hold_pending
    edge_s = record.edge_s
    q = record.q
    if guard == 7
        if max(clock_V, data_V) >= threshold - 1e-7
            clock, data = clock_V, data_V
        end
    elseif guard == 5
        data = data_V
        returning = false
    elseif guard == 6
        q = data_V > threshold
        holding = false
    else
        edge = false
        level_margin = EE_FLIP_FLOP_LEVEL_MARGIN_V
        if guard == 1 && component.rising_edge
            edge = record.clock_V <= threshold + level_margin && clock_V >= threshold - level_margin
        elseif guard == 2 && !component.rising_edge
            edge = record.clock_V >= threshold - level_margin && clock_V <= threshold + level_margin
        end
        clock = clock_V
        if edge
            returning, active = true, clock_V
            if component.hold_time_s > 0
                holding, edge_s = true, t
            else
                q = data_V > threshold
            end
        else
            data = data_V
            returning = false
        end
    end
    push!(component.memory, EEFlipFlopRecord(clock, data, returning, active, holding, edge_s, q, false))
    return length(component.memory)
end

# ---------------------------------------------------------------------------------------------------------------
# S-R Latch 되먹임 모델 (`output_feedback=true`). 모드 비트 1 = v_S > V_IL, 2 = v_R > V_IL (기억 없음).

# 입력 비율 f(v)와 그 기울기.
@inline ee_latch_level(component::SRLatch, voltage_V) =
    clamp((voltage_V - component.low_input_V) / (component.high_input_V - component.low_input_V), 0.0, 1.0)
@inline function ee_latch_level_slope(component::SRLatch, voltage_V)
    if voltage_V <= component.low_input_V || voltage_V >= component.high_input_V
        return 0.0
    end
    return 1 / (component.high_input_V - component.low_input_V)
end

# 출력 비율 u와 ∂u/∂v_Q. 둘 다 V_IL 위인지는 모드 비트로 정한다 (사건 사이에서 바뀌지 않는다).
@inline function ee_latch_feedback(component::SRLatch, view, point, mode, output_V)
    if ee_mode_bit(mode, 1) && ee_mode_bit(mode, 2)
        return 0.0, 0.0
    end
    set_level = ee_latch_level(component, ee_logic_input_V(component.stage, view, point, 1))
    reset_factor = 1 - ee_latch_level(component, ee_logic_input_V(component.stage, view, point, 2))
    total = set_level + ee_latch_level(component, output_V)
    if total >= 1
        return reset_factor, 0.0
    end
    return reset_factor * total, reset_factor * ee_latch_level_slope(component, output_V)
end

# 출력 전압 v_Q: 출력 용량이 있으면 상태, 없으면 포트 전압.
@inline function ee_latch_output_V(component::SRLatch, view, point)
    stage = component.stage
    if stage.output_capacitance_F > 0
        return state(point, view, ee_logic_output_slot(stage, 2, 1))
    end
    return across(point, view, 3)
end

is_linear(component::SRLatch) = !component.output_feedback

function initial_mode(component::SRLatch)
    if component.output_feedback
        return EE_SEQUENTIAL_START_BIT
    end
    return invoke(initial_mode, Tuple{EESequentialLogic}, component)
end

function next_mode(component::SRLatch, mode, guard)
    if component.output_feedback
        return xor(mode & (EE_SEQUENTIAL_START_BIT - 1), 1 << (guard - 1))
    end
    return invoke(next_mode, Tuple{EESequentialLogic, Any, Any}, component, mode, guard)
end

function settled_mode(component::SRLatch, view, point, mode)
    if component.output_feedback
        # 기억이 없으므로 언제나 입력 전압에서 정한다.
        mode = 0
        for k in 1:2
            if ee_logic_input_V(component.stage, view, point, k) > component.low_input_V
                mode += 1 << (k - 1)
            end
        end
        return mode
    end
    return invoke(settled_mode, Tuple{EESequentialLogic, Any, Any, Any}, component, view, point, mode)
end

@inline function guards!(values, component::SRLatch, view, point, mode)
    if component.output_feedback
        for k in 1:2
            values[view.guards[k]] = ee_logic_input_V(component.stage, view, point, k) - component.low_input_V
        end
        return nothing
    end
    return invoke(guards!, Tuple{Any, EESequentialLogic, Any, Any, Any}, values, component, view, point, mode)
end

@inline function evaluate!(residual, jacobian, component::SRLatch, view, point, mode)
    if !component.output_feedback
        return invoke(evaluate!, Tuple{Any, Any, EESequentialLogic, Any, Any, Any}, residual, jacobian, component, view,
            point, mode)
    end
    stage = component.stage
    output_V = ee_latch_output_V(component, view, point)
    level, slope = ee_latch_feedback(component, view, point, mode, output_V)
    swing_V = stage.high_output_V - stage.low_output_V
    source_V = stage.low_output_V + swing_V * level
    ee_stamp_logic!(residual, jacobian, stage, view, point, 2, (3,), (source_V,))
    if stage.output_capacitance_F == 0
        # 원천 전압이 포트 전압에 따라 바뀐다: 흐름 G (v − V(v))의 −G ∂V/∂v 항.
        add_jacobian!(jacobian, port_node(view, 3), port_node(view, 3), -swing_V * slope / stage.output_resistance_Ohm)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::SRLatch, view, point, mode)
    if !component.output_feedback
        return invoke(state_derivatives!, Tuple{Any, EESequentialLogic, Any, Any, Any}, dx, component, view, point,
            mode)
    end
    stage = component.stage
    level, _ = ee_latch_feedback(component, view, point, mode, ee_latch_output_V(component, view, point))
    source_V = stage.low_output_V + (stage.high_output_V - stage.low_output_V) * level
    ee_logic_derivatives!(dx, stage, view, point, 2, (source_V,))
    return nothing
end
