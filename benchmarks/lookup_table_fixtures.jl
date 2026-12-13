# 056a의 시험 모델, 출력 순서와 오차 한계를 공유한다.
module LookupTableFixtures

using NuriSystem: BlockSystem, Integrator, LookupTable, SineWave, add_block!, connect!

const LOOKUP_MODELS = ("T1", "T2", "T3", "T4", "T5", "T6")
const LOOKUP_STOP_S = 1.0
const LOOKUP_STEPS = 100

# B1 기준해는 lookup_prototype.jl에서 격자 교차 사이를 Gauss–Legendre 적분한 결과다.
# 한계는 DOPRI5, BDF, NDF 순이며, 각 방법에서 rtol 1e-6, 1e-8, 1e-10 순이다.
const LOOKUP_REFERENCE_LIMITS = (
    T1=((3e-8, 6e-8, 2e-9), (2e-5, 4e-7, 4e-9), (3e-5, 3e-7, 3e-9)),
    T2=((5e-6, 8e-8, 3e-9), (2e-5, 7e-7, 8e-9), (2e-5, 5e-7, 8e-9)),
    T3=((9e-7, 3e-7, 9e-10), (3e-5, 2e-7, 5e-9), (3e-5, 4e-7, 4e-9)),
    T4=((5e-7, 2e-7, 2e-9), (3e-5, 2e-7, 8e-9), (4e-5, 2e-7, 6e-9)),
    T5=((8e-5, 2e-6, 7e-8), (3e-5, 6e-7, 3e-9), (3e-5, 4e-7, 3e-9)),
    T6=((3e-7, 1e-7, 3e-9), (2e-4, 2e-6, 2e-8), (6e-5, 4e-7, 8e-9)),
)

# B2 기준은 simscape_lookup_tables.m에서 ode15s로 기록한 출력이다.
# rtol 1e-10에서 풀이기 세 개에 같은 한계를 쓴다.
const LOOKUP_SIMSCAPE_LIMITS = (T1=3e-9, T2=1e-8, T3=6e-9, T4=4e-9, T5=8e-8, T6=2e-8)
const LOOKUP_EVENT_COUNTS = (T1=16, T2=16, T3=10, T4=23, T5=26, T6=23)

table3(first_index, second_index, third_index) =
    sin(first_index + 2 * second_index) + 0.3 * third_index - 0.1 * first_index * third_index
table4(first_index, second_index, third_index, fourth_index) =
    cos(first_index + second_index) + 0.2 * third_index * fourth_index -
    0.1 * first_index * fourth_index + 0.05 * second_index

"""
    lookup_fixture(name)

T1~T6의 격자, 표와 입력 A sin(2πνt + φ) + b를 정의한다.
입력 매개변수는 (진폭, 편향, 주파수 [Hz], 위상 [rad]) 순이며 표 신호는 무차원이다.
"""
function lookup_fixture(name)
    if name == "T1" || name == "T2"
        grids = ([0.0, 1, 2.5, 3, 5],)
        values = [0.0, 2, 1, 1.5, 0.5]
        inputs = ((3.0, 2.4, 1.5, 0.0),)
        interpolation = name == "T1" ? :linear : :smooth
        return (; grids, values, inputs, interpolation, extrapolation=:linear)
    elseif name == "T3"
        grids = ([5.0, 4, 2.5, 2, 1],)
        values = [4.0, 1.5, 1, 3, 0]
        inputs = ((3.5, 3.1, 1.0, 0.0),)
        return (; grids, values, inputs, interpolation=:smooth, extrapolation=:nearest)
    elseif name == "T4"
        grids = ([0.0, 1, 2.5, 3, 5], [0.0, 0.5, 2, 4])
        values = [0.0 1 0 2; 1 3 2 0; 2 0 1 1; 0 1 3 2; 1 2 0 4]
        inputs = ((3.0, 2.4, 1.0, 0.0), (2.5, 2.1, 1.7, 0.3))
        return (; grids, values, inputs, interpolation=:linear, extrapolation=:linear)
    elseif name == "T5"
        grids = ([0.0, 1, 2.5, 4], [3.0, 2, 0.5, 0], [0.0, 0.7, 1.5])
        values = [table3(first_index, second_index, third_index)
            for first_index in 1:4, second_index in 1:4, third_index in 1:3]
        inputs = ((2.6, 2.1, 1.1, 0.0), (2.0, 1.4, 1.75, 0.4), (1.2, 0.8, 0.8, 0.2))
        return (; grids, values, inputs, interpolation=:linear, extrapolation=:nearest)
    elseif name == "T6"
        grids = ([0.0, 1, 2], [0.0, 0.5, 1.5], [2.0, 1, 0], [0.0, 1, 3])
        values = [table4(first_index, second_index, third_index, fourth_index)
            for first_index in 1:3, second_index in 1:3, third_index in 1:3, fourth_index in 1:3]
        inputs = ((1.3, 1.1, 1.1, 0.0), (1.0, 0.8, 1.75, 0.4),
            (1.2, 0.9, 0.8, 0.2), (1.8, 1.4, 0.6, 0.1))
        return (; grids, values, inputs, interpolation=:linear, extrapolation=:linear)
    end
    throw(ArgumentError("unknown lookup table model: $name"))
end

"""
    lookup_fixture_block(fixture)

모델의 표와 격자에서 y = f(u₁,…,u_D)를 계산하는 블록을 만든다.
"""
function lookup_fixture_block(fixture)
    return LookupTable(fixture.grids, fixture.values;
        interpolation=fixture.interpolation, extrapolation=fixture.extrapolation)
end

"""
    build_lookup_system(fixture)

정현파 입력을 표의 각 축에 연결하고 표 출력을 적분한다. d y₂/dt = y₁, y₂(0) = 0이다.
"""
function build_lookup_system(fixture)
    system = BlockSystem()
    for (axis, input) in enumerate(fixture.inputs)
        amplitude, bias, frequency_Hz, phase_rad = input
        add_block!(system, "u$axis", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "table", lookup_fixture_block(fixture))
    add_block!(system, "integral", Integrator(0.0))
    for axis in eachindex(fixture.inputs)
        connect!(system, ("u$axis", 1), ("table", axis))
    end
    connect!(system, ("table", 1), ("integral", 1))
    return system
end

"""
    lookup_output_matrix(result)

기록한 y₁과 y₂ = ∫ y₁ dt를 각각 첫째 행과 둘째 행에 모은다.
"""
function lookup_output_matrix(result)
    return vcat(result.outputs["table"], result.outputs["integral"])
end

"""
    lookup_reference(name; simscape=false)

CSV에서 기록 시각 t [s], 표 출력 y₁ [무차원], 적분 y₂ = ∫ y₁ dt [s]를 읽는다.
"""
function lookup_reference(name; simscape=false)
    prefix = simscape ? "simscape_lookup_table" : "lookup_table_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    rows = Iterators.drop(eachline(path), 1)
    records = reduce(hcat, [parse.(Float64, split(row, ',')) for row in rows])
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    lookup_relative_error(outputs, reference)

출력마다 eᵢ = maxⱼ |yᵢⱼ − rᵢⱼ| / maxⱼ |rᵢⱼ|를 구해 최대 eᵢ를 반환한다.
"""
function lookup_relative_error(outputs, reference)
    worst = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        actual = view(outputs, i, :)
        scale = maximum(abs, expected)
        worst = max(worst, maximum(abs, actual .- expected) / scale)
    end
    return worst
end

"""
    lookup_crossing_times(fixture)

각 입력에 대해 u(t) = x를 만족하는 시각 0 < t < 1 [s]를 오름차순으로 반환한다.
"""
function lookup_crossing_times(fixture)
    times_s = Float64[]
    for (grid, input) in zip(fixture.grids, fixture.inputs)
        amplitude, bias, frequency_Hz, phase_rad = input
        angular_frequency_rad_s = 2π * frequency_Hz
        for x in grid
            ratio = (x - bias) / amplitude
            if abs(ratio) > 1
                continue
            end
            angle_rad = asin(ratio)
            # 한 주기의 두 해에 2π의 정수배를 더해 기록 구간에 드는 해를 구한다.
            for base_rad in (angle_rad, π - angle_rad)
                first_cycle = floor(Int, (phase_rad - base_rad) / (2π))
                last_cycle = ceil(Int, (angular_frequency_rad_s * LOOKUP_STOP_S + phase_rad - base_rad) / (2π))
                for n in first_cycle:last_cycle
                    t = (base_rad + 2π * n - phase_rad) / angular_frequency_rad_s
                    if 0 < t < LOOKUP_STOP_S
                        push!(times_s, t)
                    end
                end
            end
        end
    end
    return sort!(times_s)
end

end
