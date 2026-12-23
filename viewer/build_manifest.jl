# 결과 뷰어의 목록 파일 viewer/manifest.json을 만든다.
# 실행: julia viewer/build_manifest.jl (저장소 루트에서). 표준 라이브러리만 쓴다.
#
# benchmarks/data의 CSV를 사례 (case)로 묶는다. 같은 사례의 파일은 출처만 다르다.
#   slider_crank_reference_SC1.csv, simscape_slider_crank_SC1.csv → 사례 slider_crank_SC1
#   reference_gas_basic_G1.csv → 사례 gas_basic_G1 (출처 reference)
#   electrical_c21_pwl_reference.csv → 사례 electrical_c21_pwl
# 다른 이름은 파일 이름이 곧 사례이고 출처는 data다.

const REPOSITORY_ROOT = normpath(joinpath(@__DIR__, ".."))
const DATA_DIRECTORY = joinpath(REPOSITORY_ROOT, "benchmarks", "data")
const OUTPUT_FILE = joinpath(@__DIR__, "manifest.json")

# 사례 이름에 3D 장면을 붙인다. 장면 그리기는 viewer/scenes.js에 있다.
const SCENES = Dict(
    "slider_crank_SC1" => "slider_crank",
    "slider_crank_SC2" => "slider_crank",
    "cam_follower_ab_pb_C1" => "cam_follower",
    "cam_follower_ab_pb_C2" => "cam_follower",
    "c21_bounces_linear" => "bouncing_ball",
    "c21_bounces_drag" => "bouncing_ball",
)

"""
    case_key(stem)

파일 이름 (확장자 없음)에서 (사례 이름, 출처)를 구한다. 출처는 reference, simscape, data 중 하나다.
"""
function case_key(stem)
    if startswith(stem, "simscape_")
        return (stem[(length("simscape_") + 1):end], "simscape")
    elseif startswith(stem, "reference_")
        return (stem[(length("reference_") + 1):end], "reference")
    end
    found = match(r"^(.+)_reference(?:_([A-Za-z0-9]+))?$", stem)
    if found !== nothing
        name = found.captures[2] === nothing ? found.captures[1] : found.captures[1] * "_" * found.captures[2]
        return (name, "reference")
    end
    return (stem, "data")
end

"""
    family_name(case)

사례 이름의 마지막 조각에 숫자가 있으면 (예: SC1, G2) 그 조각을 뺀 이름을 묶음 이름으로 쓴다.
"""
function family_name(case)
    parts = split(case, '_')
    if length(parts) > 1 && occursin(r"[0-9]", parts[end])
        return join(parts[1:(end - 1)], '_')
    end
    return case
end

"""
    describe_csv(path)

머리줄의 열 이름, 데이터 행 수, 첫 열이 숫자인지를 돌려준다.
"""
function describe_csv(path)
    lines = readlines(path)
    if isempty(lines)
        throw(ArgumentError("empty CSV file $path"))
    end
    columns = String.(strip.(split(lines[1], ',')))
    rows = count(line -> !isempty(strip(line)), lines[2:end])
    first_value = rows > 0 ? strip(split(lines[2], ',')[1]) : ""
    numeric = tryparse(Float64, first_value) !== nothing
    return (; columns, rows, numeric)
end

json_string(text) = "\"" * replace(String(text), "\\" => "\\\\", "\"" => "\\\"") * "\""
json_array(items) = "[" * join(items, ",") * "]"

"""
    build_manifest()

benchmarks/data의 CSV를 사례로 묶어 viewer/manifest.json을 쓰고 사례 수를 돌려준다.
"""
function build_manifest()
    cases = Dict{String, Vector{Any}}()
    for name in sort(readdir(DATA_DIRECTORY))
        if !endswith(name, ".csv")
            continue
        end
        stem = name[1:(end - 4)]
        case, source = case_key(stem)
        info = describe_csv(joinpath(DATA_DIRECTORY, name))
        push!(get!(cases, case, Any[]), (; source, file=name, info...))
    end
    # 출처 순서: 기준해, Simscape, 그 밖.
    order = Dict("reference" => 1, "simscape" => 2, "data" => 3)
    entries = String[]
    for case in sort(collect(keys(cases)))
        files = sort(cases[case]; by=item -> (order[item.source], item.file))
        file_entries = map(files) do item
            "{\"source\":$(json_string(item.source)),\"path\":$(json_string("benchmarks/data/" * item.file))," *
            "\"columns\":$(json_array(json_string.(item.columns))),\"rows\":$(item.rows),\"numeric\":$(item.numeric)}"
        end
        scene = haskey(SCENES, case) ? json_string(SCENES[case]) : "null"
        push!(entries, "{\"case\":$(json_string(case)),\"family\":$(json_string(family_name(case)))," *
            "\"scene\":$scene,\"files\":$(json_array(file_entries))}")
    end
    open(OUTPUT_FILE, "w") do io
        write(io, "{\"version\":1,\"cases\":[\n", join(entries, ",\n"), "\n]}\n")
    end
    return length(entries)
end

if abspath(PROGRAM_FILE) == @__FILE__
    count_written = build_manifest()
    println("viewer/manifest.json: 사례 $(count_written)개")
end
