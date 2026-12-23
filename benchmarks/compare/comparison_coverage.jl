# 재고표의 블록마다 무엇과 비교했는지 센다: Simscape 직접 비교, 이미 맞춘 블록과 같은 식, 기준식만, 만들지 않음.
#
# 사용: julia benchmarks/compare/comparison_coverage.jl [--list]
# `--list`는 기준식만 있는 블록의 이름도 적는다.
#
# Simscape 비교는 벤치마크가 읽는 기록 파일이 `benchmarks/data`에 실제로 있을 때만 센다. 기록이 없으면 벤치마크가
# Simscape 비교를 건너뛰고도 통과하기 때문이다. 단위 시험에 적은 Simscape 수치와 탐침은 재고표의 글로 안다.
# 벤치마크 파일 단위로 센다. 블록의 선택 사항 (열 포트, 손실 식 등)마다 비교했다는 뜻은 아니다.

const REPOSITORY = normpath(joinpath(@__DIR__, "..", ".."))
const BENCHMARKS = joinpath(REPOSITORY, "benchmarks")
const FOLDERS = ("", "lib_driveline", "lib_electrical", "lib_fluid_systems", "lib_fluid_valves")
const RECORDS = readdir(joinpath(BENCHMARKS, "data"))
const KINDS = ("Simscape 직접", "맞춘 블록과 같은 식", "기준식만", "만들지 않음")

# 따옴표로 묶은 CSV 한 줄을 칸으로 나눈다.
split_row(line) = [m.captures[1] for m in eachmatch(r"\"([^\"]*)\"|(?<=^|,)(?=,|$)", line)]

# 벤치마크 파일과 그 파일이 부르는 모델 파일의 글.
function benchmark_text(folder, file)
    text = read(joinpath(BENCHMARKS, folder, file), String)
    for found in eachmatch(r"include\([^\"]*\"([^\"]+)\"", text)
        for path in (joinpath(BENCHMARKS, folder, found.captures[1]), joinpath(BENCHMARKS, found.captures[1]))
            if isfile(path)
                text *= read(path, String)
                break
            end
        end
    end
    return text
end

# 벤치마크가 읽는 Simscape 기록 (simscape_*, 탐침 probe_*)이 하나라도 저장소에 있는가.
function has_record(name)
    for folder in FOLDERS
        isfile(joinpath(BENCHMARKS, folder, name * ".jl")) || continue
        for found in eachmatch(r"\"((?:simscape|probe)_[^\"]*)\"", benchmark_text(folder, name * ".jl"))
            # 이름의 바뀌는 부분 ($name)은 그룹의 이름이 아니라 사례의 이름 (대문자 시작)이어야 한다.
            stem = replace(first(split(found.captures[1], '$')), ".csv" => "")
            length(stem) > 12 || continue
            records = filter(record -> startswith(record, stem), RECORDS)
            if endswith(stem, "three_phase_")
                records = filter(record -> !occursin("converters", record), records)
            end
            isempty(records) || return true
        end
        return false
    end
    return false
end

function comparison_kind(block, benchmark)
    isempty(benchmark) && return "만들지 않음"
    occursin("reference only", benchmark) && startswith(block, "Loaded-Contact Rotational") && return "기준식만"
    occursin(r"Foundation .*같은 식|Foundation Resistor|국부 조임|IL과 같음", benchmark) && return "맞춘 블록과 같은 식"
    occursin(r"Simscape (수치|탐침|스윕)", benchmark) && return "Simscape 직접"
    names = [m.match for m in eachmatch(r"bench_\w+", benchmark)]
    # 절점 기준과 단위 시험만 있는 블록은 벤치마크 이름이 뒤에 붙어 있어도 기준식으로 센다.
    occursin(r"^(ground|test/|pb_translational|packages/)", benchmark) && return "기준식만"
    return any(has_record, names) ? "Simscape 직접" : "기준식만"
end

function main(arguments)
    lines = readlines(joinpath(REPOSITORY, "docs", "simscape-inventory.csv"))[2:end]
    counts = Dict{Tuple{String, String}, Int}()
    libraries = String[]
    unchecked = Dict{String, Vector{String}}()
    for line in lines
        row = String[something(value, "") for value in split_row(line)]
        library, block, benchmark = row[1], row[4], row[6]
        library in libraries || push!(libraries, library)
        kind = comparison_kind(block, benchmark)
        counts[(library, kind)] = get(counts, (library, kind), 0) + 1
        kind == "기준식만" && push!(get!(unchecked, library, String[]), block)
    end
    println("| 라이브러리 | ", join(KINDS, " | "), " |\n|---|", repeat("---|", length(KINDS)))
    for library in libraries
        println("| ", library, " | ", join((get(counts, (library, kind), 0) for kind in KINDS), " | "), " |")
    end
    totals = [sum(get(counts, (library, kind), 0) for library in libraries) for kind in KINDS]
    println("| 합계 | ", join(totals, " | "), " |")
    if "--list" in arguments
        for library in libraries
            haskey(unchecked, library) && println("\n", library, ": ", join(unchecked[library], ", "))
        end
    end
end

main(ARGS)
