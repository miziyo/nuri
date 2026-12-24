# 작업 312o: Two-, Four-, Six-, Eight-, Twelve-Pulse Gate Multiplexer.
#
# 식 출처: MathWorks 문서 (포트 이름, 연결 변환기)와 PC Simscape 측정 (docs/problems/312o-pc-probe.md, 블록 원본은 열지 않음).
# Simscape 멀티플렉서는 게이트 신호를 벡터 포트 G 하나로 묶고, 벡터 원소 k는 변환기 소자 k의 게이트다. Nuri에는 벡터 포트가
# 없고 변환기 게이트가 회로망 입력 (신호)이므로, 이 블록은 게이트 값을 변환기 입력 순서로 내는 출력 부품이다. 출력을 같은
# NetworkBlock의 변환기 입력에 이으면 Simscape의 G 연결과 같다.
#
# - `gate_control=:ps`: 포트 없음. 입력 k = 벡터 원소 k (PC 측정: PS 포트 순서 = 벡터 순서), 출력 = 입력.
# - `gate_control=:electrical`: 게이트 포트와 기준 포트 (전기). 출력 k = v(게이트_k) − v(기준_k). 게이트 포트 전류는 0이다.
#   기준 포트: `reference_ports=:grounded` (기본, Simscape)면 접지로 단락된다 (PC 측정: 변환기를 이으면 기준 포트가 모두
#   0 V, 이상 단락). `:floating`이면 전류 0이다 (물리적으로 열린 게이트 회로).

const EE_GATE_MULTIPLEXER_PULSES = (2, 4, 6, 8, 12)

"""
    GateMultiplexer(; pulses=6, gate_control=:ps, reference_ports=:grounded)

Gate Multiplexer (`pulses` = 2, 4, 6, 8, 12)다. 출력 k는 변환기 소자 k의 게이트 값이다 (PC 측정으로 Two/Four-Quadrant
Chopper, Converter (Three-Phase), Bidirectional DC-DC, Three-Level Converter의 Nuri 입력 순서와 같음을 확인).

| pulses | PS 입력 (= 출력 순서) | Electrical 포트 | 짝 (게이트 − 기준) |
|---|---|---|---|
| 2 | G1, G2 | (G1, a, G2, L) | G1−a, G2−L |
| 4 | G1, …, G4 | (G1, a, G3, b, G2, G4, L) | G1−a, G2−L, G3−b, G4−L |
| 6 | Ga(H), Ga(L), Gb(H), Gb(L), Gc(H), Gc(L) | (Ga(H), a, Gb(H), b, Gc(H), c, Ga(L), Gb(L), Gc(L), L) | 위−상, 아래−L |
| 8 | G1, …, G8 | (G1, a, G3, b, G5, c, G7, d, G2, G4, G6, G8, L) | 홀수−상, 짝수−L |
| 12 | Ga(1…4), Gb(1…4), Gc(1…4) | (Ga(1), Ka(1), Ga(2), Ka(2), …, Gc(4), Kc(4)) | G−K |
"""
struct GateMultiplexer <: Component
    pulses::Int
    gate_control::Symbol
    grounded::Bool
    port_count::Int
    # 출력 k의 Electrical 게이트 포트 번호 (PS면 비어 있음).
    sources::Vector{Int}
    # 출력 k의 Electrical 기준 포트 번호.
    references::Vector{Int}
    # 서로 다른 기준 포트 (접지할 때 내부 미지수 순서).
    reference_set::Vector{Int}
end

function GateMultiplexer(; pulses=6, gate_control=:ps, reference_ports=:grounded)
    count = Int(pulses)
    if count ∉ EE_GATE_MULTIPLEXER_PULSES
        throw(ArgumentError("pulses must be 2, 4, 6, 8 or 12"))
    end
    if reference_ports ∉ (:grounded, :floating)
        throw(ArgumentError("reference_ports must be :grounded or :floating"))
    end
    if gate_control === :ps
        return GateMultiplexer(count, :ps, false, 0, Int[], Int[], Int[])
    elseif gate_control === :electrical
        if count == 2
            sources, references, ports = [1, 3], [2, 4], 4
        elseif count == 4
            sources, references, ports = [1, 5, 3, 6], [2, 7, 4, 7], 7
        elseif count == 6
            sources, references, ports = [1, 7, 3, 8, 5, 9], [2, 10, 4, 10, 6, 10], 10
        elseif count == 8
            sources, references, ports = [1, 9, 3, 10, 5, 11, 7, 12], [2, 13, 4, 13, 6, 13, 8, 13], 13
        else
            sources, references, ports = collect(1:2:23), collect(2:2:24), 24
        end
        return GateMultiplexer(count, :electrical, reference_ports === :grounded, ports, sources, references,
            sort(unique(references)))
    end
    throw(ArgumentError("gate_control must be :ps or :electrical"))
end

port_domains(component::GateMultiplexer) = ntuple(_ -> Electrical, component.port_count)
component_inputs(component::GateMultiplexer) = component.gate_control === :ps ? component.pulses : 0
component_outputs(component::GateMultiplexer) = component.pulses
component_internals(component::GateMultiplexer) = component.grounded ? length(component.reference_set) : 0

@inline function evaluate!(residual, jacobian, component::GateMultiplexer, view, point, mode)
    if component.grounded
        # 기준 포트 r: v_r = 0, 내부 미지수 = r에서 접지로 흐르는 전류.
        for (k, port) in enumerate(component.reference_set)
            current_A = internal(point, view, k)
            add_flow!(residual, view, port, current_A)
            add_jacobian!(jacobian, port_node(view, port), view.internals[k], 1.0)
            add_equation!(residual, view, k, across(point, view, port))
            add_jacobian!(jacobian, view.internals[k], port_node(view, port), 1.0)
        end
    end
    return nothing
end

@inline function component_outputs!(y, component::GateMultiplexer, view, point, mode)
    if component.gate_control === :ps
        for k in 1:component.pulses
            y[view.outputs[k]] = input(point, view, k)
        end
    else
        for k in 1:component.pulses
            y[view.outputs[k]] = across(point, view, component.sources[k]) - across(point, view, component.references[k])
        end
    end
    return nothing
end

# 작업 312o: Array of Electrical Nodes (Electrical), Array of Electrical Nodes Connector, Array of Thermal Nodes Connector
# (Battery). 문서: 마디 배열 여러 개를 순서대로 이어 붙여 1차원 배열 하나로 만든다 (전기 영역의 mux). Nuri에는 배열 포트가
# 없으므로 입력 배열의 원소 포트와 출력 배열의 원소 포트를 순서대로 0 저항으로 잇는다.

"""
    NodeArrayConnector(; elements=(1,), domain=:electrical)

Array of Electrical Nodes, Array of Electrical/Thermal Nodes Connector다. `elements[k]`는 입력 배열 k의 원소 수
(문서 "Number of Elements in Node k", 입력 1~50개). 포트는 입력 원소 n = Σ elements개 (배열 1의 원소, 배열 2의 원소, …)
다음 출력 원소 n개다. 입력 원소 j와 출력 원소 j는 같은 마디다 (v_j = v_{n+j}, 흐름 보존). `domain`은 `:electrical` 또는
`:thermal`.
"""
struct NodeArrayConnector{D <: Domain} <: Component
    elements::Vector{Int}
    count::Int
end

function NodeArrayConnector(; elements=(1,), domain=:electrical)
    counts = [Int(value) for value in elements]
    if isempty(counts) || length(counts) > 50 || any(value -> value < 1, counts)
        throw(ArgumentError("elements must hold 1 to 50 positive counts"))
    end
    if domain === :electrical
        return NodeArrayConnector{Electrical}(counts, sum(counts))
    elseif domain === :thermal
        return NodeArrayConnector{Thermal}(counts, sum(counts))
    end
    throw(ArgumentError("domain must be :electrical or :thermal"))
end

port_domains(component::NodeArrayConnector{D}) where {D} = ntuple(_ -> D, 2 * component.count)
component_internals(component::NodeArrayConnector) = component.count

@inline function evaluate!(residual, jacobian, component::NodeArrayConnector, view, point, mode)
    for j in 1:component.count
        ee_stamp_short!(residual, jacobian, view, point, j, component.count + j, j)
    end
    return nothing
end
