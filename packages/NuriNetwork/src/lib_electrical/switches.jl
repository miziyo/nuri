# 입력 신호로 여닫는 여러 접점 스위치, 차단기, 퓨즈를 조립한다 (Simscape Electrical Switches & Breakers).

"""
    GangedSwitch(; port_count, closed_branches, open_branches=(), closed_resistance_Ohm=0.01,
                 open_conductance_S=1e-8, threshold=0.5)

접점 여러 개가 입력 하나로 함께 움직이는 스위치다. 입력 u (무차원)가 문턱보다 크면 모드 1, 아니면 모드 0이다.
`closed_branches`의 포트 쌍 (a, b)는 모드 1에서 닫히고, `open_branches`의 쌍은 모드 0에서 닫힌다.
닫힌 가지의 전류는 i = (e_a − e_b)/R_closed, 열린 가지는 i = G_open (e_a − e_b) [A]다.
감시 함수 g = u − threshold는 양쪽 방향의 교차를 검출한다. 초기 모드는 0이다.
"""
struct GangedSwitch <: Component
    port_count::Int
    closed_branches::Vector{Tuple{Int, Int}}
    open_branches::Vector{Tuple{Int, Int}}
    closed_resistance_Ohm::Float64
    open_conductance_S::Float64
    threshold::Float64

    function GangedSwitch(; port_count, closed_branches, open_branches=(), closed_resistance_Ohm=0.01,
                          open_conductance_S=1e-8, threshold=0.5)
        closed_resistance_Ohm = positive_electrical_parameter(closed_resistance_Ohm, :closed_resistance_Ohm)
        open_conductance_S = positive_electrical_parameter(open_conductance_S, :open_conductance_S)
        threshold = finite_electrical_parameter(threshold, :threshold)
        closed = Tuple{Int, Int}[Tuple(branch) for branch in closed_branches]
        opened = Tuple{Int, Int}[Tuple(branch) for branch in open_branches]
        for (a, b) in vcat(closed, opened)
            if a < 1 || b < 1 || a > port_count || b > port_count || a == b
                throw(ArgumentError("branch ports must be distinct ports between 1 and port_count"))
            end
        end
        return new(Int(port_count), closed, opened, closed_resistance_Ohm, open_conductance_S, threshold)
    end
end

port_domains(component::GangedSwitch) = ntuple(_ -> Electrical, component.port_count)
component_inputs(::GangedSwitch) = 1
component_guards(::GangedSwitch) = 1
guard_directions(::GangedSwitch) = (1,)
crosses_from_rest(::GangedSwitch) = true
next_mode(::GangedSwitch, mode, guard) = 1 - mode

function settled_mode(component::GangedSwitch, view, point, mode)
    return input(point, view, 1) > component.threshold ? 1 : 0
end

@inline function guards!(values, component::GangedSwitch, view, point, mode)
    values[view.guards[1]] = threshold_guard(input(point, view, 1) - component.threshold, mode == 1)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::GangedSwitch, view, point, mode)
    closed_conductance_S = 1 / component.closed_resistance_Ohm
    # 모드 1에서 closed_branches가, 모드 0에서 open_branches가 닫힌다.
    first_conductance_S = mode == 1 ? closed_conductance_S : component.open_conductance_S
    second_conductance_S = mode == 1 ? component.open_conductance_S : closed_conductance_S
    for (a, b) in component.closed_branches
        ee_stamp_branch!(residual, jacobian, view, point, a, b, first_conductance_S)
    end
    for (a, b) in component.open_branches
        ee_stamp_branch!(residual, jacobian, view, point, a, b, second_conductance_S)
    end
    return nothing
end

"""
    SPDTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)

포트 (공통, 던짐 1, 던짐 2)다. u > threshold이면 공통–던짐 1, 아니면 공통–던짐 2가 닫힌다 (`GangedSwitch`).
"""
function SPDTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)
    return GangedSwitch(; port_count=3, closed_branches=((1, 2),), open_branches=((1, 3),),
        closed_resistance_Ohm, open_conductance_S, threshold)
end

"""
    DPSTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)

포트 (a1, b1, a2, b2)다. u > threshold이면 a1–b1과 a2–b2가 함께 닫힌다.
"""
function DPSTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)
    return GangedSwitch(; port_count=4, closed_branches=((1, 2), (3, 4)),
        closed_resistance_Ohm, open_conductance_S, threshold)
end

"""
    DPDTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)

포트 (공통 1, 던짐 1a, 던짐 1b, 공통 2, 던짐 2a, 던짐 2b)다. u > threshold이면 공통–던짐 a, 아니면 공통–던짐 b가 닫힌다.
"""
function DPDTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)
    return GangedSwitch(; port_count=6, closed_branches=((1, 2), (4, 5)), open_branches=((1, 3), (4, 6)),
        closed_resistance_Ohm, open_conductance_S, threshold)
end

"""
    ThreePhaseSPSTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)

포트 (a1, b1, c1, a2, b2, c2)다. u > threshold이면 세 상의 1–2 가지가 함께 닫힌다.
Circuit Breaker (Three-Phase)도 이 부품이다.
"""
function ThreePhaseSPSTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)
    return GangedSwitch(; port_count=6, closed_branches=((1, 4), (2, 5), (3, 6)),
        closed_resistance_Ohm, open_conductance_S, threshold)
end

"""
    ThreePhaseSPDTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)

포트 (공통 a, b, c, 던짐 1 a, b, c, 던짐 2 a, b, c)다. u > threshold이면 공통–던짐 1, 아니면 공통–던짐 2다.
"""
function ThreePhaseSPDTSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)
    return GangedSwitch(; port_count=9, closed_branches=((1, 4), (2, 5), (3, 6)),
        open_branches=((1, 7), (2, 8), (3, 9)), closed_resistance_Ohm, open_conductance_S, threshold)
end

"""
    CircuitBreaker(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5, opening=:current_zero)

포트 (+, −)다. Simscape처럼 (PC 측정 docs/problems/173 3번) 입력 u가 문턱보다 작으면 닫혀 있고, u ≥ threshold가
되면 열림을 기다리다가 전류가 0을 지날 때 연다 (`EECircuitBreaker`). u가 문턱 아래로 돌아오면 다시 닫힌다.
`opening=:immediate`면 예전처럼 u > threshold이면 닫히고 아니면 바로 연다 (`GangedSwitch`).
"""
function CircuitBreaker(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5, opening=:current_zero)
    if opening === :immediate
        return GangedSwitch(; port_count=2, closed_branches=((1, 2),), closed_resistance_Ohm, open_conductance_S,
            threshold)
    elseif opening !== :current_zero
        throw(ArgumentError("opening must be :current_zero or :immediate"))
    end
    return EECircuitBreaker(positive_electrical_parameter(closed_resistance_Ohm, :closed_resistance_Ohm),
        positive_electrical_parameter(open_conductance_S, :open_conductance_S),
        finite_electrical_parameter(threshold, :threshold))
end

"""
    EECircuitBreaker

교류 차단기 (포트 +, −, 입력 u)다. 모드 1 = 닫힘, 2 = 닫힌 채 열림 대기 (전류 양), 3 = 열림 대기 (전류 음),
0 = 열림. 감시 함수는 g₁ = u − threshold와 대기 모드의 g₂ = i (그 밖에는 1)다. 대기 모드에서 전류 부호가 바뀌면 연다.
"""
struct EECircuitBreaker <: Component
    closed_resistance_Ohm::Float64
    open_conductance_S::Float64
    threshold::Float64
end

port_domains(::EECircuitBreaker) = (Electrical, Electrical)
component_inputs(::EECircuitBreaker) = 1
component_guards(::EECircuitBreaker) = 2
guard_directions(::EECircuitBreaker) = (0, 0)
initial_mode(::EECircuitBreaker) = 1

@inline ee_breaker_current_A(component::EECircuitBreaker, view, point) =
    across_difference(point, view) / component.closed_resistance_Ohm

function settled_mode(component::EECircuitBreaker, view, point, mode)
    tripped = input(point, view, 1) >= component.threshold
    if !tripped
        return 1
    elseif mode == 0
        return 0
    end
    current_A = ee_breaker_current_A(component, view, point)
    if mode == 2
        return current_A > 0 ? 2 : 0
    elseif mode == 3
        return current_A < 0 ? 3 : 0
    end
    return current_A > 0 ? 2 : (current_A < 0 ? 3 : 0)
end

@inline function guards!(values, component::EECircuitBreaker, view, point, mode)
    values[view.guards[1]] = input(point, view, 1) - component.threshold
    values[view.guards[2]] = mode == 2 || mode == 3 ? ee_breaker_current_A(component, view, point) : 1.0
    return nothing
end

@inline function evaluate!(residual, jacobian, component::EECircuitBreaker, view, point, mode)
    conductance_S = mode == 0 ? component.open_conductance_S : 1 / component.closed_resistance_Ohm
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, conductance_S)
    return nothing
end

"""
    SPMTSwitch(; throw_count=3, closed_resistance_Ohm=0.01, open_conductance_S=1e-8)

포트 (공통, 던짐 1, …, 던짐 N)다. 입력 u를 반올림한 k = clamp(round(u), 1, N)번째 던짐만 닫힌다.
모드는 k다. 감시 함수 g₁ = u − (k − 1/2), g₂ = u − (k + 1/2)는 양쪽 방향의 교차를 검출한다.
"""
struct SPMTSwitch <: Component
    throw_count::Int
    closed_resistance_Ohm::Float64
    open_conductance_S::Float64

    function SPMTSwitch(; throw_count=3, closed_resistance_Ohm=0.01, open_conductance_S=1e-8)
        if throw_count < 2
            throw(ArgumentError("throw_count must be at least 2"))
        end
        closed_resistance_Ohm = positive_electrical_parameter(closed_resistance_Ohm, :closed_resistance_Ohm)
        open_conductance_S = positive_electrical_parameter(open_conductance_S, :open_conductance_S)
        return new(Int(throw_count), closed_resistance_Ohm, open_conductance_S)
    end
end

port_domains(component::SPMTSwitch) = ntuple(_ -> Electrical, component.throw_count + 1)
component_inputs(::SPMTSwitch) = 1
component_guards(::SPMTSwitch) = 2
guard_directions(::SPMTSwitch) = (0, 0)
initial_mode(::SPMTSwitch) = 1

function settled_mode(component::SPMTSwitch, view, point, mode)
    return clamp(round(Int, input(point, view, 1), RoundNearestTiesUp), 1, component.throw_count)
end

@inline function guards!(values, component::SPMTSwitch, view, point, mode)
    selector = input(point, view, 1)
    values[view.guards[1]] = selector - (mode - 0.5)
    values[view.guards[2]] = selector - (mode + 0.5)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::SPMTSwitch, view, point, mode)
    for throw_index in 1:component.throw_count
        conductance_S = throw_index == mode ? 1 / component.closed_resistance_Ohm : component.open_conductance_S
        ee_stamp_branch!(residual, jacobian, view, point, 1, throw_index + 1, conductance_S)
    end
    return nothing
end

"""
    Fuse(; rated_current_A=1, blow_current_multiple=2, blow_time_s=1, closed_resistance_Ohm=0.01,
         open_conductance_S=1e-8, melting=:i2t)

포트 (+, −)다. `melting=:i2t` (기본, Simscape I²t, PC 측정 docs/problems/173 4번)면 상태 E [A²·s]는 |i| > I_r일 때
dE/dt = i², 아니면 0이고 E_b = k² I_r² t_b다 (일정 전류 k I_r에서 t_b 뒤에 끊어짐). `melting=:excess`면 예전 Nuri 식
dE/dt = max(i² − I_r², 0), E_b = (k² − 1) I_r² t_b다 (i = (e₊ − e₋)/R_closed).
E ≥ E_b이면 모드 0 (끊어짐, i = G_open v)으로 가고 다시 닫히지 않는다. 초기 모드는 1이다.
"""
struct Fuse <: Component
    rated_current_A::Float64
    blow_energy_A2s::Float64
    closed_resistance_Ohm::Float64
    open_conductance_S::Float64
    excess_heating::Bool

    function Fuse(; rated_current_A=1, blow_current_multiple=2, blow_time_s=1, closed_resistance_Ohm=0.01,
                  open_conductance_S=1e-8, melting=:i2t)
        if melting !== :i2t && melting !== :excess
            throw(ArgumentError("melting must be :i2t or :excess"))
        end
        rated_current_A = positive_electrical_parameter(rated_current_A, :rated_current_A)
        blow_current_multiple = finite_electrical_parameter(blow_current_multiple, :blow_current_multiple)
        if blow_current_multiple <= 1
            throw(ArgumentError("blow_current_multiple must exceed 1"))
        end
        blow_time_s = positive_electrical_parameter(blow_time_s, :blow_time_s)
        closed_resistance_Ohm = positive_electrical_parameter(closed_resistance_Ohm, :closed_resistance_Ohm)
        open_conductance_S = positive_electrical_parameter(open_conductance_S, :open_conductance_S)
        excess = melting === :excess
        blow_energy_A2s = (blow_current_multiple^2 - (excess ? 1 : 0)) * rated_current_A^2 * blow_time_s
        return new(rated_current_A, blow_energy_A2s, closed_resistance_Ohm, open_conductance_S, excess)
    end
end

port_domains(::Fuse) = (Electrical, Electrical)
component_states(::Fuse) = 1
component_guards(::Fuse) = 1
guard_directions(::Fuse) = (0,)
initial_mode(::Fuse) = 1
is_linear(::Fuse) = false
initial_states(::Fuse) = [0.0]

function settled_mode(component::Fuse, view, point, mode)
    if mode == 0
        return 0
    end
    return state(point, view, 1) >= component.blow_energy_A2s ? 0 : 1
end

@inline function guards!(values, component::Fuse, view, point, mode)
    values[view.guards[1]] = state(point, view, 1) - component.blow_energy_A2s
    return nothing
end

@inline function fuse_conductance_S(component::Fuse, mode)
    return mode == 1 ? 1 / component.closed_resistance_Ohm : component.open_conductance_S
end

@inline function evaluate!(residual, jacobian, component::Fuse, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, fuse_conductance_S(component, mode))
end

@inline function state_derivatives!(dx, component::Fuse, view, point, mode)
    current_A = fuse_conductance_S(component, mode) * across_difference(point, view)
    if component.excess_heating
        dx[view.states[1]] = max(current_A^2 - component.rated_current_A^2, 0.0)
    else
        dx[view.states[1]] = abs(current_A) > component.rated_current_A ? current_A^2 : 0.0
    end
    return nothing
end
