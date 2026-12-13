# 056b의 시험 모델, 기준 CSV와 판정 한계를 공유한다.
module ScatteredLookupFixtures

using NuriSystem: BlockSystem, Integrator, ScatteredLookupTable, SineWave, add_block!, connect!

const SCATTERED_MODELS = ("S1", "S2", "S3", "S4", "S5")
const SCATTERED_STOP_S = 1.0
const SCATTERED_STEPS = 100
const SCATTERED_EVENT_COUNTS = (S1=18, S2=11, S3=8, S4=24, S5=19)

# 056b B1 한계. 방법은 DOPRI5, BDF, NDF 순, 각 방법의 rtol은 1e-6, 1e-8, 1e-10 순이다.
const SCATTERED_REFERENCE_LIMITS = (
    S1=((6e-9, 6e-9, 2e-9), (8e-5, 4e-7, 1e-8), (3e-5, 4e-7, 5e-9)),
    S2=((2e-9, 2e-9, 1e-10), (3e-5, 4e-7, 2e-9), (2e-5, 2e-7, 7e-10)),
    S3=((3e-10, 1e-10, 1e-10), (5e-7, 2e-8, 1e-10), (3e-7, 7e-9, 1e-10)),
    S4=((8e-9, 3e-9, 2e-9), (9e-5, 1e-6, 6e-9), (4e-5, 5e-7, 6e-9)),
    S5=((9e-9, 2e-8, 7e-10), (4e-5, 6e-7, 7e-9), (2e-5, 5e-7, 6e-9)),
)
const SCATTERED_SIMSCAPE_LIMITS = (S1=2e-8, S2=2e-9, S3=1e-10, S4=7e-9, S5=8e-9)

function spike2_points()
    return [
        6.0   2.0
        3.5   1.3
        3.5   2.7
        2.0   0.95
        2.0   3.05
        0.0   0.6
        0.1   3.4
       -1.0   0.5
       -1.05  3.5
        0.3   1.4
        1.2   2.6
        2.4   1.9
        0.8   2.1
        1.6   1.4
       -0.4   2.4
        2.7   2.5
    ]
end

function random2_points()
    return [
        0.31  1.15
        3.12  3.64
        1.75  0.85
        2.89  1.81
        3.91  3.72
        2.15  0.10
        2.0   2.4
        0.29  3.8
        1.07  0.92
        2.0   2.19
        2.72  3.64
        3.21  0.53
        1.52  2.09
        0.26  3.0
        0.0   0.0
        4.0   0.0
        4.0   4.0
        0.0   4.2
        2.0  -0.5
    ]
end

function random3_points()
    return [
        0.36  0.04  1.44
        0.04  0.23  1.2
        0.93  0.63  1.1
        1.45  0.32  1.9
        0.84  1.52  1.97
        0.97  1.64  0.68
        0.03  0.69  0.48
        0.97  0.64  1.59
        1.88  0.22  0.13
        1.7   0.17  0.73
        1.46  1.43  0.14
        0.22  1.2   0.64
        1.79  0.11  0.14
        1.71  0.96  0.58
        0.33  0.8   1.58
        1.26  1.7   1.81
        0.0   0.0   0.0
        2.0   0.0   0.0
        0.0   2.0   0.0
        0.0   0.0   2.0
        1.98  2.0   2.03
    ]
end

function spike3_points()
    return [
        6.0   2.0    2.0
        3.5   1.3    1.5
        3.5   2.7    1.6
        3.5   2.05   2.8
       -1.0   0.241  0.731
       -1.0   3.807  0.962
       -1.0   2.129  3.96
        1.2   0.912  1.174
        1.3   3.059  1.386
        1.1   2.087  3.29
        0.2   1.6    1.7
        0.6   2.3    2.4
        1.9   1.7    1.8
        0.9   2.0    1.5
        2.6   2.1    2.0
       -0.3   2.5    1.8
        1.2   1.5    2.4
    ]
end

"""
    scattered_fixture(name)

S1~S5의 산포 좌표, 표 값, 외삽법과 정현파 입력 u(t) = A sin(2πνt + φ) + b를
반환한다. 입력 매개변수 순서는 (A, b, ν [Hz], φ [rad])이며 표 신호는 무차원이다.
"""
function scattered_fixture(name)
    if name == "S1"
        points = spike2_points()
        inputs = ((3.3, 3.0, 1.0, 0.0), (0.3, 2.0, 1.5, 0.7))
        extrapolation = :linear
    elseif name == "S2"
        points = random2_points()
        inputs = ((3.5, 2.0, 0.6, 0.0), (3.2, 2.0, 0.85, 0.4))
        extrapolation = :nearest
    elseif name == "S3"
        points = random3_points()
        inputs = ((1.6, 1.0, 0.5, 0.0), (1.5, 1.0, 0.7, 0.3), (1.4, 1.0, 0.9, 0.6))
        extrapolation = :nearest
    elseif name == "S4"
        points = spike3_points()
        inputs = ((3.3, 3.0, 1.0, 0.0), (0.12, 2.01, 1.5, 0.7), (0.12, 1.97, 1.2, 0.2))
        extrapolation = :linear
    elseif name == "S5"
        points = spike2_points()
        inputs = ((3.4, 2.4, 1.0, 0.0), (0.2, 1.9, 1.5, 0.0))
        extrapolation = :linear
    else
        throw(ArgumentError("unknown scattered lookup table model: $name"))
    end

    coordinates = Tuple(eachcol(points))
    if length(coordinates) == 2
        values = [sin(x) + 0.5 * y^2 - 0.3 * x * y for (x, y) in eachrow(points)]
    else
        values = [sin(x) + y * third_coordinate - 0.4 * x^2 for (x, y, third_coordinate) in eachrow(points)]
    end
    return (; coordinates, values, inputs, extrapolation)
end

"""
    build_scattered_system(fixture)

각 정현파를 표에 연결하고 y₂(0) = 0, d y₂/dt = y₁로 표 출력을 적분한다.
"""
function build_scattered_system(fixture)
    system = BlockSystem()
    for (axis, input) in enumerate(fixture.inputs)
        amplitude, bias, frequency_Hz, phase_rad = input
        add_block!(system, "u$axis", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    table = ScatteredLookupTable(fixture.coordinates, fixture.values; fixture.extrapolation)
    add_block!(system, "table", table)
    add_block!(system, "integral", Integrator(0.0))
    for axis in eachindex(fixture.inputs)
        connect!(system, ("u$axis", 1), ("table", axis))
    end
    connect!(system, ("table", 1), ("integral", 1))
    return system
end

function scattered_csv_rows(prefix, name; header=true)
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    return Iterators.drop(eachline(path), Int(header))
end

"""
    scattered_reference(name; simscape=false)

기록 시각 t [s], 표 출력 y₁ [무차원]과 적분 y₂ = ∫ y₁ dt [s]를 읽는다.
"""
function scattered_reference(name; simscape=false)
    prefix = simscape ? "simscape_scattered_lookup" : "scattered_lookup_reference"
    rows = scattered_csv_rows(prefix, name)
    records = reduce(hcat, [parse.(Float64, split(row, ',')) for row in rows])
    return (times_s=records[1, :], outputs=records[2:end, :])
end

function scattered_reference_events(name)
    return parse.(Float64, collect(scattered_csv_rows("scattered_lookup_events", name)))
end

function scattered_reference_simplices(name)
    rows = scattered_csv_rows("scattered_lookup_simplices", name; header=false)
    return Set(sort(Tuple(parse.(Int, split(row, ',')))) for row in rows)
end

function scattered_output_matrix(result)
    return vcat(result.outputs["table"], result.outputs["integral"])
end

"""
    scattered_relative_error(outputs, reference)

출력마다 eᵢ = maxⱼ |yᵢⱼ − rᵢⱼ| / maxⱼ |rᵢⱼ|를 구해 최대 eᵢ를 반환한다.
"""
function scattered_relative_error(outputs, reference)
    worst = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        actual = view(outputs, i, :)
        scale = maximum(abs, expected)
        worst = max(worst, maximum(abs, actual .- expected) / scale)
    end
    return worst
end

end
