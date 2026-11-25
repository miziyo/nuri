# 블록 사건에서 읽은 사건 전 출력을 보관한다.

"""
    SimulationEvent(time_s, block, index, terminal, outputs)

블록의 감시 함수 gᵢ = 0을 검출한 시각 [s]과 사건 번호를 기록한다.
`outputs`는 사건 전 모든 블록의 y⁻ = g(x⁻,u⁻,t)를 담은 복사본이다.
"""
struct SimulationEvent
    time_s::Float64
    block::String
    index::Int
    terminal::Bool
    outputs::Dict{String, Vector{Float64}}
end

function Base.:(==)(left::SimulationEvent, right::SimulationEvent)
    return left.time_s == right.time_s && left.block == right.block &&
        left.index == right.index && left.terminal == right.terminal && left.outputs == right.outputs
end

function Base.hash(event::SimulationEvent, seed::UInt)
    seed = hash(event.time_s + 0.0, seed)
    seed = hash(event.block, seed)
    seed = hash(event.index, seed)
    seed = hash(event.terminal, seed)
    # 이름 순서를 고정하고 ==가 구분하지 않는 부호 있는 0을 같은 값으로 해시한다.
    for name in sort!(collect(keys(event.outputs)))
        values = event.outputs[name]
        seed = hash(name, seed)
        seed = hash(length(values), seed)
        for value in values
            seed = hash(value + 0.0, seed)
        end
    end
    return seed
end
