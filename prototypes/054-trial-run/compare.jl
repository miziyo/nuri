# 054 시운전: Nuri 결과 CSV와 Simscape 기준해 CSV를 열마다 비교한다.
# 사용: julia compare.jl <nuri.csv> <reference.csv> <nuri 열 이름>...
# nuri 열 이름은 기준해 열 순서와 같은 순서로 준다. 시각은 두 파일에서 같아야 한다.
# 출력: 열마다 최대 절대 오차와 범위로 나눈 상대 오차.

function read_csv(path)
    lines = readlines(path)
    header = split(lines[1], ",")
    data = [parse.(Float64, split(line, ",")) for line in lines[2:end]]
    matrix = reduce(vcat, permutedims.(data))
    return header, matrix
end

function main(args)
    nuri_header, nuri = read_csv(args[1])
    reference_header, reference = read_csv(args[2])
    nuri_columns = args[3:end]
    if size(nuri, 1) != size(reference, 1)
        throw(ArgumentError("row counts differ: $(size(nuri, 1)) vs $(size(reference, 1))"))
    end
    time_error = maximum(abs.(nuri[:, 1] .- reference[:, 1]))
    if time_error > 1e-9
        throw(ArgumentError("output times differ by $time_error"))
    end
    for (i, column_name) in enumerate(nuri_columns)
        nuri_index = findfirst(==(column_name), nuri_header)
        nuri_values = nuri[:, nuri_index]
        reference_values = reference[:, i + 1]
        absolute_error = maximum(abs.(nuri_values .- reference_values))
        range = maximum(reference_values) - minimum(reference_values)
        scale = max(range, maximum(abs.(reference_values)) * 1e-12)
        println(rpad(reference_header[i + 1], 45), " max|err| = ", round(absolute_error; sigdigits=3),
            "   / range = ", round(absolute_error / scale; sigdigits=3))
    end
end

main(ARGS)
