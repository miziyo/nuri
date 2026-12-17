# OpenFOAM ASCII 결과 (칸 중심 좌표 C, 속도 U, 압력 p)를 읽는다.
# 비교 스크립트에서 include 해서 쓴다. 바깥 패키지는 쓰지 않는다.

"""
    read_internal_field(path) -> Vector{Vector{Float64}}

OpenFOAM 장 파일의 internalField 목록을 읽는다. 벡터는 3개 값, 스칼라는 1개 값이다.
"""
function read_internal_field(path::AbstractString)
    lines = readlines(path)
    start = findfirst(line -> startswith(strip(line), "internalField"), lines)
    if start === nothing
        throw(ArgumentError("no internalField in $(path)"))
    end
    count = parse(Int, strip(lines[start + 1]))
    values = Vector{Vector{Float64}}(undef, count)
    for n in 1:count
        text = strip(lines[start + 2 + n], ['(', ')', ' '])
        values[n] = parse.(Float64, split(text))
    end
    return values
end

"""
    latest_time_directory(case) -> String

숫자 이름의 시각 폴더 가운데 가장 큰 것 (0 제외).
"""
function latest_time_directory(case::AbstractString)
    best = nothing
    best_value = 0.0
    for name in readdir(case)
        value = tryparse(Float64, name)
        if value !== nothing && value > best_value && isdir(joinpath(case, name))
            best = name
            best_value = value
        end
    end
    if best === nothing
        throw(ArgumentError("no result time directory in $(case)"))
    end
    return joinpath(case, best)
end
