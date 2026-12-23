# 작업 305b: CMOS 논리 게이트 (NOT, Buffer, AND, NAND, OR, NOR, XOR)와 Schmitt Trigger, 선형 출력 모델.
#
# 식 출처는 MathWorks 문서다. 입력 저항은 무한대, 입력마다 기준에 대한 용량 C_in이 있다. 입력 논리 값은
# v > V_th = (V_IL + V_IH)/2이면 1이다. 출력은 이상 원천 V_OH 또는 V_OL에 직렬 R_out이고, 전파 지연 t_pd > 0이면
# 출력 마디에 기준으로 C_out = t_pd/R_out 축전기가 있다 (RC 시간 상수 = t_pd). Quadratic 출력 모델은 없다.

const EE_LOGIC_FUNCTIONS = (:not, :buffer, :and, :nand, :or, :nor, :xor)

"""
    logic_output(logic, bits)

논리 함수의 출력 (true = HIGH)이다. bits는 입력 논리 값 (NOT, Buffer는 하나, 나머지는 둘)이다.
"""
function logic_output(logic, bits)
    if logic == :not
        return !bits[1]
    elseif logic == :buffer
        return bits[1]
    elseif logic == :and
        return bits[1] & bits[2]
    elseif logic == :nand
        return !(bits[1] & bits[2])
    elseif logic == :or
        return bits[1] | bits[2]
    elseif logic == :nor
        return !(bits[1] | bits[2])
    end
    return xor(bits[1], bits[2])
end

# 모드 번호의 비트 k (입력 k의 논리 값).
@inline ee_mode_bit(mode, k) = ((mode >> (k - 1)) & 1) == 1

"""
    LogicOutputStage

논리 블록의 공통 입력·출력 값이다: 입력 용량 C_in [F], 출력 수준 V_OL, V_OH [V], 출력 저항 R_out [Ω],
출력 용량 C_out = t_pd/R_out [F] (t_pd = 0이면 0), 처음 출력 수준.
"""
struct LogicOutputStage
    input_capacitance_F::Float64
    low_output_V::Float64
    high_output_V::Float64
    output_resistance_Ohm::Float64
    output_capacitance_F::Float64
    initial_high::Bool

    function LogicOutputStage(input_capacitance_F::Real, low_output_V, high_output_V, output_resistance_Ohm,
            propagation_delay_s, initial_output)
        low_V = ee_nonnegative_parameter(low_output_V, :low_output_V)
        high_V = positive_electrical_parameter(high_output_V, :high_output_V)
        if low_V >= high_V
            throw(ArgumentError("low_output_V must be less than high_output_V"))
        end
        resistance = positive_electrical_parameter(output_resistance_Ohm, :output_resistance_Ohm)
        delay = ee_nonnegative_parameter(propagation_delay_s, :propagation_delay_s)
        if initial_output != :low && initial_output != :high
            throw(ArgumentError("initial_output must be :low or :high"))
        end
        return new(ee_nonnegative_parameter(input_capacitance_F, :input_capacitance_F), low_V, high_V,
            resistance, delay / resistance, initial_output == :high)
    end
end

function ee_check_input_levels(low_input_V, high_input_V)
    low_V = ee_nonnegative_parameter(low_input_V, :low_input_V)
    high_V = positive_electrical_parameter(high_input_V, :high_input_V)
    if low_V >= high_V
        throw(ArgumentError("low_input_V must be less than high_input_V"))
    end
    return low_V, high_V
end

# 상태 순서: 입력 용량 전압 (C_in > 0이면 입력마다), 출력 용량 전압 (C_out > 0이면 출력마다).
ee_logic_state_count(stage::LogicOutputStage, inputs, outputs=1) =
    (stage.input_capacitance_F > 0 ? inputs : 0) + (stage.output_capacitance_F > 0 ? outputs : 0)
ee_logic_internal_count(stage::LogicOutputStage, inputs, outputs=1) = ee_logic_state_count(stage, inputs, outputs)

# 출력 j의 상태·내부 미지수 번호.
ee_logic_output_slot(stage::LogicOutputStage, inputs, j) = (stage.input_capacitance_F > 0 ? inputs : 0) + j

# initial_highs는 출력마다 처음 수준 (true = HIGH)이다.
function ee_logic_initial_states(stage::LogicOutputStage, inputs, initial_highs::Tuple)
    states = Float64[]
    if stage.input_capacitance_F > 0
        append!(states, zeros(inputs))
    end
    if stage.output_capacitance_F > 0
        for high in initial_highs
            push!(states, high ? stage.high_output_V : stage.low_output_V)
        end
    end
    return states
end

ee_logic_initial_states(stage::LogicOutputStage, inputs) = ee_logic_initial_states(stage, inputs, (stage.initial_high,))

# 입력 k의 전압 (용량이 있으면 상태, 없으면 포트 전압).
@inline function ee_logic_input_V(stage::LogicOutputStage, view, point, k)
    if stage.input_capacitance_F > 0
        return state(point, view, k)
    end
    return across(point, view, k)
end

# 출력 원천 전압: true/false는 V_OH/V_OL, 실수는 그 전압 그대로다.
@inline ee_logic_level_V(stage::LogicOutputStage, high::Bool) = high ? stage.high_output_V : stage.low_output_V
@inline ee_logic_level_V(::LogicOutputStage, source_V::Real) = Float64(source_V)

# 입력 용량 (포트 전압 = 상태, 내부 미지수 = 들어가는 전류)과 출력 단들을 조립한다. output_ports는 출력 포트,
# output_highs는 출력마다 원천 수준 (true = V_OH, 또는 원천 전압 [V])이다.
@inline function ee_stamp_logic!(residual, jacobian, stage::LogicOutputStage, view, point, inputs,
        output_ports::Tuple, output_highs::Tuple)
    if stage.input_capacitance_F > 0
        for k in 1:inputs
            current_A = internal(point, view, k)
            add_flow!(residual, view, k, current_A)
            add_jacobian!(jacobian, port_node(view, k), view.internals[k], 1.0)
            add_equation!(residual, view, k, across(point, view, k) - state(point, view, k))
            add_jacobian!(jacobian, view.internals[k], port_node(view, k), 1.0)
        end
    end
    for j in eachindex(output_ports)
        output_port = output_ports[j]
        source_V = ee_logic_level_V(stage, output_highs[j])
        if stage.output_capacitance_F > 0
            # 출력 포트 전압 = 출력 용량 상태, 내부 미지수 = 출력 포트로 들어가는 전류.
            k = ee_logic_output_slot(stage, inputs, j)
            current_A = internal(point, view, k)
            add_flow!(residual, view, output_port, current_A)
            add_jacobian!(jacobian, port_node(view, output_port), view.internals[k], 1.0)
            add_equation!(residual, view, k, across(point, view, output_port) - state(point, view, k))
            add_jacobian!(jacobian, view.internals[k], port_node(view, output_port), 1.0)
        else
            # 출력 포트로 들어가는 전류 = (v − V)/R_out.
            conductance_S = 1 / stage.output_resistance_Ohm
            add_flow!(residual, view, output_port, conductance_S * (across(point, view, output_port) - source_V))
            add_jacobian!(jacobian, port_node(view, output_port), port_node(view, output_port), conductance_S)
        end
    end
    return nothing
end

@inline ee_stamp_logic!(residual, jacobian, stage::LogicOutputStage, view, point, inputs, output_port::Integer,
    output_high::Bool) = ee_stamp_logic!(residual, jacobian, stage, view, point, inputs, (output_port,), (output_high,))

@inline function ee_logic_derivatives!(dx, stage::LogicOutputStage, view, point, inputs, output_highs::Tuple)
    if stage.input_capacitance_F > 0
        for k in 1:inputs
            dx[view.states[k]] = internal(point, view, k) / stage.input_capacitance_F
        end
    end
    if stage.output_capacitance_F > 0
        for j in eachindex(output_highs)
            k = ee_logic_output_slot(stage, inputs, j)
            source_V = ee_logic_level_V(stage, output_highs[j])
            output_V = state(point, view, k)
            # C_out dv/dt = (V − v)/R_out + i_out.
            dx[view.states[k]] = ((source_V - output_V) / stage.output_resistance_Ohm + internal(point, view, k)) /
                stage.output_capacitance_F
        end
    end
    return nothing
end

@inline ee_logic_derivatives!(dx, stage::LogicOutputStage, view, point, inputs, output_high::Bool) =
    ee_logic_derivatives!(dx, stage, view, point, inputs, (output_high,))

"""
    CMOSLogicGate(; logic=:not, low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0,
                  high_output_V=5, output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low,
                  input_model=:simscape)

CMOS NOT, Buffer (포트 A, J)와 AND, NAND, OR, NOR, XOR (포트 A, B, J)다. 출력 원천은 V = V_OL + y (V_OH − V_OL)이고

    C_in dv_k/dt = i_k,   C_out dv_J/dt = (V − v_J)/R_out + i_J   (C_out = t_pd/R_out)

다. t_pd = 0이면 i_J = (v_J − V)/R_out, C_in = 0이면 입력 전류가 0이다.

`input_model=:simscape` (기본)는 PC가 Simscape 블록을 천천히 잰 규칙이다 (docs/problems/173 11번).
f(v) = clamp((v − V_IL)/(V_IH − V_IL), 0, 1)로

- NOT: v < (V_IL + V_IH)/2이면 y = 1.
- Buffer y = f(a), AND y = f(a) f(b), NAND y = 1 − f(a) f(b) (연속).
- OR: f(a) + f(b) ≥ 1이면 y = 1, NOR는 그 반대 (감시 함수는 `ee_gate_sum_margin`).
- XOR: 한 입력이 V_IH보다 크고 다른 입력이 V_IL보다 작을 때만 y = 1.

연속 게이트와 XOR의 모드는 입력마다 구역 r_k (0: v < V_IL, 1: 사이, 2: v > V_IH, 모드 = r_a + 3 r_b)이고 감시 함수는
v_k − V_IL, v_k − V_IH다. OR, NOR의 모드는 f(a) + f(b) ≥ 1인지의 비트다.
`input_model=:threshold`면 예전처럼 모든 입력을 V_th = (V_IL + V_IH)/2에서 0, 1로 나눈다 (모드 = 입력 비트,
감시 함수 v_k − V_th).
"""
struct CMOSLogicGate <: Component
    logic::Symbol
    threshold_V::Float64
    stage::LogicOutputStage
    low_input_V::Float64
    high_input_V::Float64
    simscape_inputs::Bool
end

function CMOSLogicGate(; logic=:not, low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0,
        high_output_V=5, output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low,
        input_model=:simscape)
    if logic ∉ EE_LOGIC_FUNCTIONS
        throw(ArgumentError("logic must be one of $(EE_LOGIC_FUNCTIONS)"))
    end
    if input_model !== :simscape && input_model !== :threshold
        throw(ArgumentError("input_model must be :simscape or :threshold"))
    end
    low_V, high_V = ee_check_input_levels(low_input_V, high_input_V)
    stage = LogicOutputStage(input_capacitance_F, low_output_V, high_output_V, output_resistance_Ohm,
        propagation_delay_s, initial_output)
    return CMOSLogicGate(logic, (low_V + high_V) / 2, stage, low_V, high_V, input_model === :simscape)
end

ee_logic_inputs(component::CMOSLogicGate) = component.logic == :not || component.logic == :buffer ? 1 : 2

# Simscape 입력 규칙에서 모드를 입력 구역으로 쓰는 게이트 (연속 게이트와 XOR).
ee_gate_uses_regions(component::CMOSLogicGate) =
    component.simscape_inputs && component.logic ∈ (:buffer, :and, :nand, :xor)
# Simscape 입력 규칙에서 모드를 출력 비트로 쓰는 게이트.
ee_gate_uses_output_bit(component::CMOSLogicGate) = component.simscape_inputs && component.logic ∈ (:or, :nor)

port_domains(component::CMOSLogicGate) = ntuple(_ -> Electrical, ee_logic_inputs(component) + 1)
component_states(component::CMOSLogicGate) = ee_logic_state_count(component.stage, ee_logic_inputs(component))
component_internals(component::CMOSLogicGate) = ee_logic_internal_count(component.stage, ee_logic_inputs(component))
initial_states(component::CMOSLogicGate) = ee_logic_initial_states(component.stage, ee_logic_inputs(component))

function component_guards(component::CMOSLogicGate)
    if ee_gate_uses_regions(component)
        return 2 * ee_logic_inputs(component)
    elseif ee_gate_uses_output_bit(component)
        return 1
    end
    return ee_logic_inputs(component)
end

guard_directions(component::CMOSLogicGate) = ntuple(_ -> 0, component_guards(component))

# 입력 전압의 구역 (0: v < V_IL, 1: 사이, 2: v > V_IH).
@inline ee_logic_region(component::CMOSLogicGate, voltage_V) =
    voltage_V < component.low_input_V ? 0 : (voltage_V > component.high_input_V ? 2 : 1)
@inline ee_mode_region(mode, k) = k == 1 ? mode % 3 : mode ÷ 3

# f(v) = clamp((v − V_IL)/(V_IH − V_IL), 0, 1)과 df/dv.
@inline function ee_logic_fraction(component::CMOSLogicGate, voltage_V)
    width_V = component.high_input_V - component.low_input_V
    if voltage_V <= component.low_input_V
        return 0.0, 0.0
    elseif voltage_V >= component.high_input_V
        return 1.0, 0.0
    end
    return (voltage_V - component.low_input_V) / width_V, 1 / width_V
end

# 감시 함수 k가 0을 지나면 모드를 바꾼다. 사건 점의 v_k는 문턱 바로 앞일 수 있어 `settled_mode`만으로는 모드가
# 바뀌지 않는다. 구역 모드는 감시 함수 2k − 1 (V_IL)이면 구역 0 ↔ 1, 2k (V_IH)이면 1 ↔ 2다.
function next_mode(component::CMOSLogicGate, mode, guard)
    if ee_gate_uses_regions(component)
        k = (guard + 1) ÷ 2
        region = ee_mode_region(mode, k)
        if isodd(guard)
            region = region == 0 ? 1 : 0
        else
            region = region == 2 ? 1 : 2
        end
        return k == 1 ? region + 3 * ee_mode_region(mode, 2) : ee_mode_region(mode, 1) + 3 * region
    elseif ee_gate_uses_output_bit(component)
        return 1 - mode
    end
    return xor(mode, 1 << (guard - 1))
end

# OR, NOR의 감시 함수 g = f̃(a) + f̃(b) − 1, f̃(v) = max((v − V_IL)/(V_IH − V_IL), 0) (위쪽은 자르지 않음).
# f(a) + f(b) ≥ 1과 g ≥ 0은 같다 (한 입력이 V_IH 위면 둘 다 참). 위쪽을 자르면 한 입력이 1, 다른 입력이 0인 구간에서
# 합이 정확히 1로 붙고 V_IH에서 꺾여 사건 위치가 부정확해진다.
function ee_gate_sum_margin(component::CMOSLogicGate, view, point)
    width_V = component.high_input_V - component.low_input_V
    first = max(ee_logic_input_V(component.stage, view, point, 1) - component.low_input_V, 0.0) / width_V
    second = max(ee_logic_input_V(component.stage, view, point, 2) - component.low_input_V, 0.0) / width_V
    return first + second - 1
end

function settled_mode(component::CMOSLogicGate, view, point, mode)
    if ee_gate_uses_regions(component)
        new_mode = 0
        for k in 1:ee_logic_inputs(component)
            new_mode += ee_logic_region(component, ee_logic_input_V(component.stage, view, point, k)) * 3^(k - 1)
        end
        return new_mode
    elseif ee_gate_uses_output_bit(component)
        return ee_gate_sum_margin(component, view, point) >= 0 ? 1 : 0
    end
    new_mode = 0
    for k in 1:ee_logic_inputs(component)
        if ee_logic_input_V(component.stage, view, point, k) > component.threshold_V
            new_mode += 1 << (k - 1)
        end
    end
    return new_mode
end

@inline function guards!(values, component::CMOSLogicGate, view, point, mode)
    if ee_gate_uses_regions(component)
        for k in 1:ee_logic_inputs(component)
            input_V = ee_logic_input_V(component.stage, view, point, k)
            values[view.guards[2k - 1]] = input_V - component.low_input_V
            values[view.guards[2k]] = input_V - component.high_input_V
        end
        return nothing
    elseif ee_gate_uses_output_bit(component)
        values[view.guards[1]] = ee_gate_sum_margin(component, view, point)
        return nothing
    end
    for k in 1:ee_logic_inputs(component)
        values[view.guards[k]] = ee_logic_input_V(component.stage, view, point, k) - component.threshold_V
    end
    return nothing
end

"""
    ee_gate_output_fraction(component::CMOSLogicGate, view, point, mode)

출력 비율 y (0~1)와 입력 전압에 대한 미분 (∂y/∂v₁, ∂y/∂v₂)을 돌려준다. 이산 게이트는 미분이 0이다.
"""
function ee_gate_output_fraction(component::CMOSLogicGate, view, point, mode)
    logic = component.logic
    if component.simscape_inputs && logic ∈ (:buffer, :and, :nand)
        first, first_slope = ee_logic_fraction(component, ee_logic_input_V(component.stage, view, point, 1))
        if logic == :buffer
            return first, (first_slope, 0.0)
        end
        second, second_slope = ee_logic_fraction(component, ee_logic_input_V(component.stage, view, point, 2))
        sign = logic == :and ? 1.0 : -1.0
        offset = logic == :and ? 0.0 : 1.0
        return offset + sign * first * second, (sign * first_slope * second, sign * first * second_slope)
    end
    return ee_gate_output_high(component, mode) ? 1.0 : 0.0, (0.0, 0.0)
end

function ee_gate_output_high(component::CMOSLogicGate, mode)
    if ee_gate_uses_output_bit(component)
        high = mode == 1
        return component.logic == :or ? high : !high
    elseif ee_gate_uses_regions(component)
        first = ee_mode_region(mode, 1)
        second = ee_mode_region(mode, 2)
        return (first == 2 && second == 0) || (first == 0 && second == 2)
    end
    inputs = ee_logic_inputs(component)
    bits = [ee_mode_bit(mode, k) for k in 1:inputs]
    return logic_output(component.logic, bits)
end

@inline function evaluate!(residual, jacobian, component::CMOSLogicGate, view, point, mode)
    inputs = ee_logic_inputs(component)
    fraction, slopes = ee_gate_output_fraction(component, view, point, mode)
    stage = component.stage
    source_V = stage.low_output_V + fraction * (stage.high_output_V - stage.low_output_V)
    ee_stamp_logic!(residual, jacobian, stage, view, point, inputs, (inputs + 1,), (source_V,))
    # 출력 용량이 없고 입력 용량도 없으면 출력 전류가 입력 포트 전압에 바로 달린다.
    if stage.output_capacitance_F == 0 && stage.input_capacitance_F == 0
        output_node = port_node(view, inputs + 1)
        for k in 1:inputs
            derivative = -(stage.high_output_V - stage.low_output_V) * slopes[k] / stage.output_resistance_Ohm
            if derivative != 0
                add_jacobian!(jacobian, output_node, port_node(view, k), derivative)
            end
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, component::CMOSLogicGate, view, point, mode)
    fraction, _ = ee_gate_output_fraction(component, view, point, mode)
    stage = component.stage
    source_V = stage.low_output_V + fraction * (stage.high_output_V - stage.low_output_V)
    ee_logic_derivatives!(dx, stage, view, point, ee_logic_inputs(component), (source_V,))
    return nothing
end

"""
    SchmittTrigger(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
                   output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low, hold_initial_output=true)

Schmitt Trigger다. 포트 (A, J). 모드 1 (HIGH)은 입력이 V_IH 위로 오를 때, 모드 0 (LOW)은 V_IL 아래로 내릴 때
바뀐다 (이력). 입력·출력 단은 `CMOSLogicGate`와 같다. 감시 함수는 상승 방향만 본다.

처음 출력은 initial_output이다. `hold_initial_output=true` (기본, Simscape, docs/problems/173 14번)면 처음 입력이
이미 문턱 너머여도 다시 문턱을 지나야 바뀐다: 처음 모드는 2 (LOW, 입력이 V_IH 아래로 내려가면 모드 0) 또는
3 (HIGH, 입력이 V_IL 위로 오르면 모드 1)이다. `false`면 예전처럼 시작 정리에서 바로 바뀐다.

모드별 감시 함수 (g₁, g₂): 0: (v − V_IH → 1, −1), 1: (−1, V_IL − v → 0), 2: (V_IH − v → 0, −1),
3: (−1, v − V_IL → 1).
"""
struct SchmittTrigger <: Component
    low_input_V::Float64
    high_input_V::Float64
    stage::LogicOutputStage
    hold_initial_output::Bool
end

function SchmittTrigger(; low_input_V=2, high_input_V=3, input_capacitance_F=5e-12, low_output_V=0, high_output_V=5,
        output_resistance_Ohm=25, propagation_delay_s=25e-9, initial_output=:low, hold_initial_output=true)
    low_V, high_V = ee_check_input_levels(low_input_V, high_input_V)
    stage = LogicOutputStage(input_capacitance_F, low_output_V, high_output_V, output_resistance_Ohm,
        propagation_delay_s, initial_output)
    return SchmittTrigger(low_V, high_V, stage, Bool(hold_initial_output))
end

port_domains(::SchmittTrigger) = (Electrical, Electrical)
component_states(component::SchmittTrigger) = ee_logic_state_count(component.stage, 1)
component_internals(component::SchmittTrigger) = ee_logic_internal_count(component.stage, 1)
initial_states(component::SchmittTrigger) = ee_logic_initial_states(component.stage, 1)
initial_mode(component::SchmittTrigger) = (component.stage.initial_high ? 1 : 0) + (component.hold_initial_output ? 2 : 0)
component_guards(::SchmittTrigger) = 2
guard_directions(::SchmittTrigger) = (1, 1)

function next_mode(::SchmittTrigger, mode, guard)
    if mode == 0 || mode == 3
        return guard == 1 && mode == 0 ? 1 : (guard == 2 && mode == 3 ? 1 : mode)
    end
    return (guard == 2 && mode == 1) || (guard == 1 && mode == 2) ? 0 : mode
end

ee_schmitt_high(mode) = mode == 1 || mode == 3

@inline function guards!(values, component::SchmittTrigger, view, point, mode)
    input_V = ee_logic_input_V(component.stage, view, point, 1)
    first = -1.0
    second = -1.0
    if mode == 0
        first = input_V - component.high_input_V
    elseif mode == 1
        second = component.low_input_V - input_V
    elseif mode == 2
        first = component.high_input_V - input_V
    else
        second = input_V - component.low_input_V
    end
    values[view.guards[1]] = first
    values[view.guards[2]] = second
    return nothing
end

@inline function evaluate!(residual, jacobian, component::SchmittTrigger, view, point, mode)
    ee_stamp_logic!(residual, jacobian, component.stage, view, point, 1, 2, ee_schmitt_high(mode))
    return nothing
end

@inline function state_derivatives!(dx, component::SchmittTrigger, view, point, mode)
    ee_logic_derivatives!(dx, component.stage, view, point, 1, ee_schmitt_high(mode))
    return nothing
end
