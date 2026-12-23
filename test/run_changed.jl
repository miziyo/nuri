# 바뀐 파일에 닿는 시험과 벤치마크만 골라 실행한다 (작업마다 쓰는 빠른 시험).
# 전체 시험 (`test/runtests.jl`, `benchmarks/run.jl`)은 하루 한 번 main에서 따로 돌린다.
#
# 사용 (저장소 루트에서):
#   julia --project=. test/run_changed.jl                 # origin/main과 비교
#   julia --project=. test/run_changed.jl origin/main     # 비교 기준을 직접 준다
#   julia --project=. test/run_changed.jl --plan          # 실행하지 않고 고른 목록만 보인다
#
# 고르는 규칙:
# 1. 라이브러리 작업 폴더 (`lib_*`) 안의 파일이 바뀌면 그 작업 폴더의 시험 목록과 벤치마크를 돈다.
# 2. 패키지 `src/`의 기존 파일 (작업 폴더 밖)을 고치면 그 패키지의 전체 시험을 돈다.
#    NuriCore, NuriODE, NuriSystem처럼 다른 패키지가 쓰는 패키지면 그것을 쓰는 패키지 시험도 돈다.
# 3. 패키지 `test/`의 파일이 바뀌면 그 파일만 돈다 (`runtests.jl`이면 패키지 전체).
# 4. 바뀐 `bench_*.jl`과, 바뀐 고정값 파일 (`*_fixtures.jl`)을 쓰는 `bench_*.jl`을 돈다.
# 5. 정리 규칙 검사 (`test/cleanup.jl`)는 늘 돈다.
# 6. NuriNetwork `src/`의 파일 (작업 폴더와 새 파일 포함)이 바뀌면 NuriDiagram의 블록 목록 시험 (`catalog_tests.jl`)도 돈다.
#    블록 목록은 케이스 파일 등록 (`register_network_component!`)과 생성자 키워드에서 만들어지기 때문이다.

using Test

const ROOT = dirname(@__DIR__)

"""
    changed_files(base)

`base`와 지금 작업 트리 사이에서 바뀐 파일 (저장소 기준 경로)을 돌려준다.
커밋된 변경, 커밋하지 않은 변경, 새로 만든 파일을 모두 넣는다.
"""
function changed_files(base::AbstractString)
    merge_base = readchomp(Cmd(`git merge-base $base HEAD`; dir=ROOT))
    committed = readlines(Cmd(`git diff --name-only $merge_base HEAD`; dir=ROOT))
    working = readlines(Cmd(`git diff --name-only HEAD`; dir=ROOT))
    untracked = readlines(Cmd(`git ls-files --others --exclude-standard`; dir=ROOT))
    files = unique(vcat(committed, working, untracked))
    return sort!(filter(path -> isfile(joinpath(ROOT, path)), files))
end

"""
    added_files(base)

`base` 뒤에 새로 생긴 파일을 돌려준다. 새 파일만 고친 작업은 기존 시험을 깨지 않으므로 전체 시험이 필요 없다.
"""
function added_files(base::AbstractString)
    merge_base = readchomp(Cmd(`git merge-base $base HEAD`; dir=ROOT))
    committed = readlines(Cmd(`git diff --name-only --diff-filter=A $merge_base HEAD`; dir=ROOT))
    untracked = readlines(Cmd(`git ls-files --others --exclude-standard`; dir=ROOT))
    return Set(vcat(committed, untracked))
end

"""
    lane_of(path)

경로의 폴더 부분에 있는 라이브러리 작업 폴더 이름 (`lib_` 로 시작)을 돌려준다. 없으면 `nothing`.
파일 이름 자체 (`docs/lanes/lib_driveline.md`, `queue/lib_shared.txt`)는 작업 폴더로 세지 않는다.
"""
function lane_of(path::AbstractString)
    folders = splitpath(path)[1:end-1]
    for part in folders
        if startswith(part, "lib_")
            return part
        end
    end
    return nothing
end

# 패키지를 쓰는 패키지 목록. 기반 패키지를 고치면 이 패키지들의 시험도 돈다.
const DEPENDENT_PACKAGES = Dict(
    "NuriCore" => ["NuriODE", "NuriSystem", "NuriNetwork", "NuriHeat", "NuriMultibody"],
    "NuriODE" => ["NuriSystem", "NuriNetwork", "NuriMultibody"],
    "NuriSystem" => ["NuriNetwork", "NuriMultibody"],
)

"""
    select_runs(files, added)

바뀐 파일 목록에서 실행할 패키지 전체 시험, 패키지 시험 파일, 작업 폴더, 벤치마크를 고른다.
"""
function select_runs(files::Vector{String}, added::Set{String})
    full_packages = Set{String}()
    test_files = Dict{String, Set{String}}()
    lanes = Set{String}()
    benches = Set{String}()
    changed_fixtures = String[]
    for path in files
        parts = splitpath(path)
        lane = lane_of(path)
        if lane !== nothing
            push!(lanes, lane)
        end
        if length(parts) >= 3 && parts[1] == "packages"
            package = parts[2]
            if parts[3] == "src" && lane === nothing && !(path in added)
                push!(full_packages, package)
                for dependent in get(DEPENDENT_PACKAGES, package, String[])
                    push!(full_packages, dependent)
                end
            elseif parts[3] == "test" && lane === nothing
                if parts[end] == "runtests.jl"
                    push!(full_packages, package)
                elseif endswith(path, ".jl")
                    push!(get!(test_files, package, Set{String}()), joinpath(parts[4:end]...))
                end
            end
        end
        if parts[1] == "benchmarks" && endswith(path, ".jl")
            if startswith(parts[end], "bench_")
                push!(benches, path)
            elseif endswith(parts[end], "_fixtures.jl")
                push!(changed_fixtures, parts[end])
            end
        end
    end
    # 블록 등록과 생성자 키워드는 NuriDiagram 블록 목록이 된다.
    if any(path -> startswith(path, "packages/NuriNetwork/src/"), files)
        push!(get!(test_files, "NuriDiagram", Set{String}()), "catalog_tests.jl")
    end
    # 바뀐 고정값 파일을 include하는 벤치마크도 돈다.
    for (directory, _, names) in walkdir(joinpath(ROOT, "benchmarks"))
        for name in names
            if startswith(name, "bench_") && endswith(name, ".jl")
                text = read(joinpath(directory, name), String)
                for fixture in changed_fixtures
                    if occursin(fixture, text)
                        push!(benches, relpath(joinpath(directory, name), ROOT))
                    end
                end
            end
        end
    end
    # 작업 폴더의 벤치마크는 모두 돈다 (작업 폴더 하나는 작다).
    for lane in lanes
        lane_benchmarks = joinpath(ROOT, "benchmarks", lane)
        if isdir(lane_benchmarks)
            for (directory, _, names) in walkdir(lane_benchmarks)
                for name in names
                    if startswith(name, "bench_") && endswith(name, ".jl")
                        push!(benches, relpath(joinpath(directory, name), ROOT))
                    end
                end
            end
        end
    end
    # 전체 시험을 도는 패키지의 개별 시험 파일은 다시 돌지 않는다.
    for package in full_packages
        delete!(test_files, package)
    end
    return (full_packages=sort!(collect(full_packages)), test_files=test_files,
        lanes=sort!(collect(lanes)), benches=sort!(collect(benches)))
end

"""
    package_test_source(package, keep_files, keep_lanes)

패키지 `test/runtests.jl`에서 `include("파일.jl")` 줄 가운데 `keep_files`에 없는 것과,
`include("lib_*/index.jl")` 줄 가운데 `keep_lanes`에 없는 것을 지운 코드를 돌려준다.
남긴 include는 절대 경로로 바꾼다. 나머지 줄 (모듈 선언, `using`, 고정값 include)은 그대로 둔다.
"""
function package_test_source(package::AbstractString, keep_files, keep_lanes)
    path = joinpath(ROOT, "packages", package, "test", "runtests.jl")
    kept_lines = String[]
    for line in eachline(path)
        file_match = match(r"^\s*include\(\"([^\"]+\.jl)\"\)\s*$", line)
        if file_match === nothing
            push!(kept_lines, line)
            continue
        end
        included = file_match.captures[1]
        # 시험 코드는 다른 파일 이름으로 읽으므로 include 경로를 절대 경로로 바꾼다.
        absolute_line = "include(" * repr(joinpath(dirname(path), included)) * ")"
        lane = lane_of(included)
        if lane === nothing
            if included in keep_files
                push!(kept_lines, absolute_line)
            end
        elseif lane in keep_lanes
            push!(kept_lines, absolute_line)
        end
    end
    return join(kept_lines, "\n")
end

"""
    run_package_tests(package, keep_files, keep_lanes)

고른 시험 파일만 남긴 패키지 시험을 따로 모듈에서 실행한다.
"""
function run_package_tests(package::AbstractString, keep_files, keep_lanes)
    path = joinpath(ROOT, "packages", package, "test", "runtests.jl")
    source = package_test_source(package, keep_files, keep_lanes)
    sandbox = Module(Symbol(package, "SelectedTests"))
    Core.eval(sandbox, :(include(path) = Base.include($sandbox, path)))
    include_string(sandbox, source, path)
    return nothing
end

"""
    run_full_package_tests(package)

패키지 `test/runtests.jl` 전체를 따로 모듈에서 실행한다.
"""
function run_full_package_tests(package::AbstractString)
    tests = joinpath(ROOT, "packages", package, "test", "runtests.jl")
    if isfile(tests)
        sandbox = Module(Symbol(package, "Tests"))
        Core.eval(sandbox, :(include(path) = Base.include($sandbox, path)))
        Base.include(sandbox, tests)
    end
    return nothing
end

function main(arguments)
    base = "origin/main"
    plan_only = false
    for argument in arguments
        if argument == "--plan"
            plan_only = true
        else
            base = argument
        end
    end
    files = changed_files(base)
    selection = select_runs(files, added_files(base))
    lane_packages = String[]
    for package in sort(readdir(joinpath(ROOT, "packages")))
        if package in selection.full_packages
            continue
        end
        for lane in selection.lanes
            if isfile(joinpath(ROOT, "packages", package, "test", lane, "index.jl"))
                push!(lane_packages, package)
                break
            end
        end
    end
    println("비교 기준: ", base, " (바뀐 파일 ", length(files), "개)")
    println("전체 시험 패키지: ", isempty(selection.full_packages) ? "없음" : join(selection.full_packages, ", "))
    println("작업 폴더: ", isempty(selection.lanes) ? "없음" : join(selection.lanes, ", "))
    for (package, names) in sort(collect(selection.test_files))
        println("시험 파일 (", package, "): ", join(sort(collect(names)), ", "))
    end
    println("벤치마크: ", isempty(selection.benches) ? "없음" : join(selection.benches, ", "))
    if plan_only
        return nothing
    end
    @testset "바뀐 부분 시험" begin
        for package in selection.full_packages
            run_full_package_tests(package)
        end
        selected_packages = sort!(unique(vcat(collect(keys(selection.test_files)), lane_packages)))
        for package in selected_packages
            keep_files = get(selection.test_files, package, Set{String}())
            run_package_tests(package, keep_files, Set(selection.lanes))
        end
        @testset "벤치마크" begin
            if !isempty(selection.benches)
                Base.include(Main, joinpath(ROOT, "benchmarks", "integrated_cubic_loop.jl"))
            end
            for bench in selection.benches
                Base.include(Main, joinpath(ROOT, bench))
            end
        end
        Base.include(Main, joinpath(ROOT, "test", "cleanup.jl"))
    end
    return nothing
end

main(ARGS)
