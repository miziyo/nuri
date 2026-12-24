# 작업 312o: Two-, Four-, Six-, Eight-, Twelve-Pulse Gate Multiplexer.
#
# 식 출처: MathWorks 문서 (twopulsegatemultiplexer 등, 포트 이름과 대응하는 변환기)와 Converter (Three-Phase) 게이트 순서
# (311f, Simscape로 확인). Simscape 멀티플렉서는 게이트 신호를 벡터 포트 G 하나로 묶는다. Nuri에는 벡터 포트가 없고
# 변환기 게이트가 회로망 입력 (신호)이므로, 이 블록은 게이트 값을 변환기 입력 순서로 내는 출력 부품이다. 출력을 같은
# NetworkBlock의 변환기 입력에 이으면 Simscape의 G 연결과 같다.
#
# - `gate_control=:ps`: 포트 없음. 입력 = 블록 포트 순서의 게이트 신호, 출력 = 변환기 게이트 순서.
# - `gate_control=:electrical`: 게이트 포트와 기준 포트 (전기). 출력 k = v(게이트_k) − v(기준_k). 포트에 전류는 흐르지 않는다
#   (문서: 포트 쌍은 소자의 게이트와 캐소드).

const EE_GATE_MULTIPLEXER_PULSES = (2, 4, 6, 8, 12)

"""
    GateMultiplexer(; pulses=6, gate_control=:ps)

Gate Multiplexer (`pulses` = 2, 4, 6, 8, 12)다. 출력 순서는 변환기 게이트 입력 순서다.

| pulses | PS 입력 순서 | 출력 순서 | Electrical 포트 (기준) |
|---|---|---|---|
| 2 | G1, G2 | G1, G2 | (G1, a, G2, L): G1−a, G2−L |
| 4 | G1, …, G4 | G1, …, G4 | (G1, a, G2, b, G3, G4, L): G1−a, G2−b, G3−L, G4−L |
| 6 | Ga(H), Gb(H), Gc(H), Ga(L), Gb(L), Gc(L) | aH, aL, bH, bL, cH, cL | (Ga(H), a, Gb(H), b, Gc(H), c, Ga(L), Gb(L), Gc(L), L) |
| 8 | G1, …, G8 | G1, …, G8 | (G1, a, G3, b, G5, c, G7, d, G2, G4, G6, G8, L): 홀수 − 상, 짝수 − L |
| 12 | Ga(1…4), Gb(1…4), Gc(1…4) | 같음 | (Ga(1…4), Gb(1…4), Gc(1…4), Ka(1…4), Kb(1…4), Kc(1…4)): G − K |

Six-Pulse 출력 순서 (aH, aL, …)는 Converter (Three-Phase)와 Simscape로 확인했다. Four-Pulse Electrical 기준은 문서 포트
나열 순서를 따랐다 (`FourQuadrantChopper`는 S1, S3이 위 소자라 PC 측정으로 확인 중).
"""
struct GateMultiplexer <: Component
    pulses::Int
    gate_control::Symbol
    port_count::Int
    # 출력 k의 PS 입력 번호, 또는 Electrical 게이트 포트 번호.
    sources::Vector{Int}
    # Electrical 기준 포트 번호 (PS면 비어 있음).
    references::Vector{Int}
end

function GateMultiplexer(; pulses=6, gate_control=:ps)
    count = Int(pulses)
    if count ∉ EE_GATE_MULTIPLEXER_PULSES
        throw(ArgumentError("pulses must be 2, 4, 6, 8 or 12"))
    end
    if gate_control === :ps
        sources = count == 6 ? [1, 4, 2, 5, 3, 6] : collect(1:count)
        return GateMultiplexer(count, :ps, 0, sources, Int[])
    elseif gate_control === :electrical
        if count == 2
            sources, references, ports = [1, 3], [2, 4], 4
        elseif count == 4
            sources, references, ports = [1, 3, 5, 6], [2, 4, 7, 7], 7
        elseif count == 6
            sources, references, ports = [1, 7, 3, 8, 5, 9], [2, 10, 4, 10, 6, 10], 10
        elseif count == 8
            sources, references, ports = [1, 9, 3, 10, 5, 11, 7, 12], [2, 13, 4, 13, 6, 13, 8, 13], 13
        else
            sources, references, ports = collect(1:12), collect(13:24), 24
        end
        return GateMultiplexer(count, :electrical, ports, sources, references)
    end
    throw(ArgumentError("gate_control must be :ps or :electrical"))
end

port_domains(component::GateMultiplexer) = ntuple(_ -> Electrical, component.port_count)
component_inputs(component::GateMultiplexer) = component.gate_control === :ps ? component.pulses : 0
component_outputs(component::GateMultiplexer) = component.pulses
@inline evaluate!(residual, jacobian, ::GateMultiplexer, view, point, mode) = nothing

@inline function component_outputs!(y, component::GateMultiplexer, view, point, mode)
    if component.gate_control === :ps
        for k in 1:component.pulses
            y[view.outputs[k]] = input(point, view, component.sources[k])
        end
    else
        for k in 1:component.pulses
            y[view.outputs[k]] = across(point, view, component.sources[k]) - across(point, view, component.references[k])
        end
    end
    return nothing
end
