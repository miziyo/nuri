# 작업 310l: Simscape Electrical Fault, Fault (Three-Phase) (Utilities).
#
# 식 출처: MathWorks 문서 (www.mathworks.com/help/sps/ref/fault.html, faultthreephase.html).

"""
    FaultTrigger(; temporal=false, start_time_s=1, duration_s=Inf, external=false, threshold=0.5,
                 fault_above=true, resets=false)

고장 시작 조건이다. 시간 조건은 t_start ≤ t < t_start + duration에서 고장이다. 외부 조건은 입력 F가
문턱보다 크면 (`fault_above=false`면 작으면) 고장이다. `resets=false`면 외부 고장은 한 번 걸리면 풀리지 않는다.
두 조건은 OR로 합친다. 모드 m = 2 a_t + a_e (a_t 시간 조건 활성, a_e 외부 조건 활성·걸림)다.
"""
struct FaultTrigger
    temporal::Bool
    start_time_s::Float64
    duration_s::Float64
    external::Bool
    threshold::Float64
    fault_above::Bool
    resets::Bool
end

function FaultTrigger(; temporal=false, start_time_s=1, duration_s=Inf, external=false, threshold=0.5,
                      fault_above=true, resets=false)
    start_time_s = finite_electrical_parameter(start_time_s, :start_time_s)
    if duration_s <= 0 || isnan(duration_s)
        throw(ArgumentError("duration_s must be positive"))
    end
    threshold = finite_electrical_parameter(threshold, :threshold)
    return FaultTrigger(temporal, start_time_s, Float64(duration_s), external, threshold, fault_above, resets)
end

"""
    fault_trigger_mode(trigger, t, control, mode)

시각 t [s], 외부 입력 F, 이전 모드로 새 모드 m = 2 a_t + a_e를 돌려준다.
"""
function fault_trigger_mode(trigger::FaultTrigger, t, control, mode)
    temporal_active = 0
    if trigger.temporal
        if t >= trigger.start_time_s && t < trigger.start_time_s + trigger.duration_s
            temporal_active = 1
        end
    end
    external_active = 0
    if trigger.external
        condition = trigger.fault_above ? control > trigger.threshold : control < trigger.threshold
        latched = trigger.resets ? false : isodd(mode)
        if condition || latched
            external_active = 1
        end
    end
    return 2 * temporal_active + external_active
end

# 모드가 고장인지 (시간 조건 또는 외부 조건).
fault_is_active(mode) = mode > 0

# 감시 함수: t − t_start, t − (t_start + duration), F − 문턱. 쓰지 않는 감시 함수는 상수 1이다.
function fault_trigger_guards!(values, trigger::FaultTrigger, view, point)
    values[view.guards[1]] = 1.0
    values[view.guards[2]] = 1.0
    values[view.guards[3]] = 1.0
    if trigger.temporal
        values[view.guards[1]] = point.t - trigger.start_time_s
        if isfinite(trigger.duration_s)
            values[view.guards[2]] = point.t - (trigger.start_time_s + trigger.duration_s)
        end
    end
    if trigger.external
        values[view.guards[3]] = input(point, view, 1) - trigger.threshold
    end
    return nothing
end

fault_control(trigger::FaultTrigger, view, point) = trigger.external ? input(point, view, 1) : 0.0

"""
    Fault(; faulted_resistance_Ohm=1e-3, unfaulted_resistance_Ohm=Inf, temporal=false, start_time_s=1,
          duration_s=Inf, external=false, threshold=0.5, fault_above=true, resets=false)

Simscape Electrical Fault다. 포트 (+, −), 입력 F (`external=true`일 때), 출력 X (고장이면 1).
가지 전류는 i = v/R이고, R은 고장이면 R_f, 아니면 R_u (Inf면 0 S)다. 조건은 `FaultTrigger`.
행동 (전압·전류 범위) 조건과 보고 (Warn/Error) 선택지는 없다.
"""
struct Fault <: Component
    faulted_conductance_S::Float64
    unfaulted_conductance_S::Float64
    trigger::FaultTrigger
end

function Fault(; faulted_resistance_Ohm=1e-3, unfaulted_resistance_Ohm=Inf, temporal=false, start_time_s=1,
               duration_s=Inf, external=false, threshold=0.5, fault_above=true, resets=false)
    faulted_S = 1 / positive_electrical_parameter(faulted_resistance_Ohm, :faulted_resistance_Ohm)
    unfaulted_S = 0.0
    if isfinite(unfaulted_resistance_Ohm)
        unfaulted_S = 1 / positive_electrical_parameter(unfaulted_resistance_Ohm, :unfaulted_resistance_Ohm)
    elseif unfaulted_resistance_Ohm < 0
        throw(ArgumentError("unfaulted_resistance_Ohm must be positive"))
    end
    trigger = FaultTrigger(; temporal, start_time_s, duration_s, external, threshold, fault_above, resets)
    return Fault(faulted_S, unfaulted_S, trigger)
end

port_domains(::Fault) = (Electrical, Electrical)
component_inputs(component::Fault) = Int(component.trigger.external)
component_outputs(::Fault) = 1
component_guards(::Fault) = 3
guard_directions(::Fault) = (0, 0, 0)

function settled_mode(component::Fault, view, point, mode)
    return fault_trigger_mode(component.trigger, point.t, fault_control(component.trigger, view, point), mode)
end

@inline function guards!(values, component::Fault, view, point, mode)
    return fault_trigger_guards!(values, component.trigger, view, point)
end

@inline function evaluate!(residual, jacobian, component::Fault, view, point, mode)
    conductance_S = fault_is_active(mode) ? component.faulted_conductance_S : component.unfaulted_conductance_S
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, conductance_S)
    return nothing
end

@inline function component_outputs!(y, component::Fault, view, point, mode)
    y[view.outputs[1]] = fault_is_active(mode) ? 1.0 : 0.0
    return nothing
end

const THREE_PHASE_FAULT_MODES = (:none, :ag, :bg, :cg, :ab, :bc, :ca, :abg, :bcg, :cag, :abc, :abcg)

"""
    FaultThreePhase(; failure_mode=:none, phase_neutral_resistance_Ohm=1e-3, neutral_ground_resistance_Ohm=1e-3,
                    unfaulted_conductance_S=1e-6, temporal=false, start_time_s=1, duration_s=0.1, external=false,
                    threshold=0.5, fault_above=true, resets=false)

Simscape Electrical Fault (Three-Phase)다. 포트 (a, b, c, g), 입력 F (`external=true`), 출력 X.
g는 문서의 전기 기준점이며 보통 "ground"에 잇는다 (가정: Simscape는 내부 기준점).
별 (Y) 회로: 각 상 k는 G_k로 중성점 n에, n은 G_g로 g에 잇는다. 고장 상은 G_k = 1/R_pn, 다른 상은 G_pn이다.
G_g는 고장 중이고 접지 고장 방식 (…g)이면 1/R_ng, 아니면 0이다 (가정: 고장 전에는 접지 가지를 열어 둔다).
중성점을 소거하면 두 포트 (p, q) 사이 컨덕턴스는 G_p G_q / ΣG다.
`failure_mode`는 $(join(THREE_PHASE_FAULT_MODES, ", "))이고 :ca·:cag는 c와 a다.
"""
struct FaultThreePhase <: Component
    faulted_phases::NTuple{3, Bool}
    to_ground::Bool
    phase_conductance_S::Float64
    ground_conductance_S::Float64
    unfaulted_conductance_S::Float64
    trigger::FaultTrigger
end

function FaultThreePhase(; failure_mode=:none, phase_neutral_resistance_Ohm=1e-3, neutral_ground_resistance_Ohm=1e-3,
                         unfaulted_conductance_S=1e-6, temporal=false, start_time_s=1, duration_s=0.1, external=false,
                         threshold=0.5, fault_above=true, resets=false)
    if failure_mode ∉ THREE_PHASE_FAULT_MODES
        throw(ArgumentError("failure_mode must be one of $(THREE_PHASE_FAULT_MODES)"))
    end
    name = String(failure_mode)
    faulted_phases = (false, false, false)
    to_ground = false
    if failure_mode != :none
        faulted_phases = ('a' in name, 'b' in name, 'c' in name)
        to_ground = endswith(name, "g")
    end
    phase_S = 1 / positive_electrical_parameter(phase_neutral_resistance_Ohm, :phase_neutral_resistance_Ohm)
    ground_S = 1 / positive_electrical_parameter(neutral_ground_resistance_Ohm, :neutral_ground_resistance_Ohm)
    unfaulted_S = positive_electrical_parameter(unfaulted_conductance_S, :unfaulted_conductance_S)
    trigger = FaultTrigger(; temporal, start_time_s, duration_s, external, threshold, fault_above, resets)
    return FaultThreePhase(faulted_phases, to_ground, phase_S, ground_S, unfaulted_S, trigger)
end

port_domains(::FaultThreePhase) = (Electrical, Electrical, Electrical, Electrical)
component_inputs(component::FaultThreePhase) = Int(component.trigger.external)
component_outputs(::FaultThreePhase) = 1
component_guards(::FaultThreePhase) = 3
guard_directions(::FaultThreePhase) = (0, 0, 0)

function settled_mode(component::FaultThreePhase, view, point, mode)
    return fault_trigger_mode(component.trigger, point.t, fault_control(component.trigger, view, point), mode)
end

@inline function guards!(values, component::FaultThreePhase, view, point, mode)
    return fault_trigger_guards!(values, component.trigger, view, point)
end

"""
    fault_three_phase_conductances(component, mode)

포트 (a, b, c, g)에서 중성점까지 컨덕턴스 [G_a, G_b, G_c, G_g] [S]를 돌려준다.
"""
function fault_three_phase_conductances(component::FaultThreePhase, mode)
    active = fault_is_active(mode)
    conductances = zeros(4)
    for k in 1:3
        if active && component.faulted_phases[k]
            conductances[k] = component.phase_conductance_S
        else
            conductances[k] = component.unfaulted_conductance_S
        end
    end
    if active && component.to_ground
        conductances[4] = component.ground_conductance_S
    end
    return conductances
end

@inline function evaluate!(residual, jacobian, component::FaultThreePhase, view, point, mode)
    conductances = fault_three_phase_conductances(component, mode)
    total_S = sum(conductances)
    # 중성점 소거: 포트 쌍 (p, q) 사이 G_p G_q / ΣG.
    for p in 1:3
        for q in (p + 1):4
            ee_stamp_branch!(residual, jacobian, view, point, p, q, conductances[p] * conductances[q] / total_S)
        end
    end
    return nothing
end

@inline function component_outputs!(y, component::FaultThreePhase, view, point, mode)
    y[view.outputs[1]] = fault_is_active(mode) ? 1.0 : 0.0
    return nothing
end
