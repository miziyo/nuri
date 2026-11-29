# V1의 블록 구성, 출력 순서와 비교용 CSV를 한곳에 둔다.
module VectorFixtures

using NuriSystem: BlockSystem, add_block!, connect!, SineWave, Constant, Concatenate,
    ThreeElementDemux, Selector, VectorNorm, DotProduct, SumOfElements, StateSpace

export build_v1, v1_outputs, vector_reference, vector_relative_error, V1_STOP_S, V1_STEPS

const V1_STOP_S = 2.0
const V1_STEPS = 100
const V1_OUTPUTS = ("demux", "sel", "norm", "dot", "sum", "colsum", "allsum", "ss")

function connect_vector!(system, source, target, offset, width)
    for i in 1:width
        connect!(system, (source, i), (target, offset + i))
    end
    return nothing
end

"""
    build_v1()

v = [a b c], w = [1 −2 0.5], M = [c a; b c]와 입력 u = [a; b]인 상태 공간 모델을
시제품 028의 블록 순서대로 연결한다. 정현파 주파수는 [Hz], 위상은 [rad]이다.
"""
function build_v1()
    system = BlockSystem()
    add_block!(system, "a", SineWave(; amplitude=1.0, bias=0.5, frequency_Hz=1.0))
    add_block!(system, "b", SineWave(; amplitude=0.7, frequency_Hz=1.7, phase_rad=0.3))
    add_block!(system, "c", SineWave(; amplitude=0.4, bias=-0.2, frequency_Hz=0.6, phase_rad=1.0))
    add_block!(system, "w1", Constant(1.0))
    add_block!(system, "w2", Constant(-2.0))
    add_block!(system, "w3", Constant(0.5))

    add_block!(system, "bc", Concatenate(; columns=true))
    connect!(system, ("b", 1), ("bc", 1))
    connect!(system, ("c", 1), ("bc", 2))
    add_block!(system, "v", Concatenate(; second_size=(1, 2), columns=true))
    connect!(system, ("a", 1), ("v", 1))
    connect_vector!(system, "bc", "v", 1, 2)
    add_block!(system, "w23", Concatenate(; columns=true))
    connect!(system, ("w2", 1), ("w23", 1))
    connect!(system, ("w3", 1), ("w23", 2))
    add_block!(system, "w", Concatenate(; second_size=(1, 2), columns=true))
    connect!(system, ("w1", 1), ("w", 1))
    connect_vector!(system, "w23", "w", 1, 2)

    add_block!(system, "demux", ThreeElementDemux())
    connect_vector!(system, "v", "demux", 0, 3)
    add_block!(system, "sel", Selector(; width=3, indices=[3, 1]))
    connect_vector!(system, "v", "sel", 0, 3)
    add_block!(system, "norm", VectorNorm())
    connect_vector!(system, "v", "norm", 0, 3)
    add_block!(system, "dot", DotProduct())
    connect_vector!(system, "v", "dot", 0, 3)
    connect_vector!(system, "w", "dot", 3, 3)
    add_block!(system, "sum", SumOfElements(; size=(1, 3)))
    connect_vector!(system, "v", "sum", 0, 3)

    add_block!(system, "M", Concatenate(; first_size=(1, 2), second_size=(1, 2)))
    connect_vector!(system, "sel", "M", 0, 2)
    connect_vector!(system, "bc", "M", 2, 2)
    add_block!(system, "colsum", SumOfElements(; size=(2, 2)))
    connect_vector!(system, "M", "colsum", 0, 4)
    add_block!(system, "allsum", SumOfElements(; size=(2, 2), all=true))
    connect_vector!(system, "M", "allsum", 0, 4)
    add_block!(system, "ab", Concatenate())
    connect!(system, ("a", 1), ("ab", 1))
    connect!(system, ("b", 1), ("ab", 2))

    state_space = StateSpace([0.0 1.0; -4.0 -0.8], [0.0 0.0; 1.0 0.5],
        [1.0 0.0; 0.0 1.0; 1.0 1.0], [0.0 0.0; 0.0 0.0; 0.2 0.0]; x0=[0.1, -0.2])
    add_block!(system, "ss", state_space)
    connect_vector!(system, "ab", "ss", 0, 2)
    return system
end

"""
    v1_outputs(result)

시제품과 같은 순서의 출력 14개를 행으로, 각 시각의 기록 yᵢ(tⱼ)를 열로 모은다.
"""
function v1_outputs(result)
    return reduce(vcat, [result.outputs[name] for name in V1_OUTPUTS])
end

"""
    vector_reference(; simscape=false)

V1 CSV의 tⱼ [s]와 yᵢ(tⱼ) [출력별 SI 단위]를 벡터와 행렬로 읽는다.
"""
function vector_reference(; simscape=false)
    filename = simscape ? "simscape_vector_V1.csv" : "vector_reference_V1.csv"
    rows = readlines(joinpath(@__DIR__, "data", filename))
    records = reduce(hcat, [parse.(Float64, split(row, ',')) for row in rows[2:end]])
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    vector_relative_error(outputs, reference)

각 출력 eᵢ = maxⱼ |yᵢⱼ − rᵢⱼ| / maxⱼ |rᵢⱼ| 중 최댓값을 구한다.
기준 출력이 계속 0이면 분모는 1이다.
"""
function vector_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        expected = view(reference, row, :)
        actual = view(outputs, row, :)
        scale = maximum(abs, expected)
        if iszero(scale)
            scale = 1.0
        end
        worst = max(worst, maximum(abs, actual .- expected) / scale)
    end
    return worst
end

end
