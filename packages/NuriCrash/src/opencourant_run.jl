# 따로 설치한 OpenCourant를 바깥 프로그램으로 실행한다. Nuri에는 OpenCourant의 코드나 파일이 들어 있지 않다.
# 순서: 입력 쓰기 → starter (모델 검사) → engine (시간 적분) → th_to_csv, anim_to_vtk (결과 바꾸기).

"""
    AbstractCrashSolver

충돌 문제를 푸는 프로그램의 공통 형이다. 새 솔버는 이 형의 아래 형을 만들고
`solve_crash(solver, problem; ...)` 메서드를 더한다. 푸는 식은 M ü = f_ext − f_int(u)다.
"""
abstract type AbstractCrashSolver end

"""
    OpenCourant(; path=nothing, threads=min(Sys.CPU_THREADS, 8), precision="double")

OpenCourant (OpenRadioss를 이어받은 공개 솔버)를 바깥 프로그램으로 쓴다.
중앙 차분으로 M ü = f_ext − f_int(u)를 푼다: u̇(t + Δt/2) = u̇(t − Δt/2) + Δt ü(t).

# 인자
- `path`: OpenCourant 폴더 (`exec`, `extlib`, `hm_cfg_files`가 든 폴더). 없으면 `find_opencourant`가 찾는다.
- `threads`: CPU 스레드 수.
- `precision`: `"double"` 또는 `"single"`.
"""
struct OpenCourant <: AbstractCrashSolver
    path::String
    threads::Int
    precision::String
end

function OpenCourant(; path=nothing, threads::Integer=min(Sys.CPU_THREADS, 8), precision::AbstractString="double")
    if precision != "double" && precision != "single"
        throw(ArgumentError("precision must be \"double\" or \"single\", got $(repr(precision))"))
    end
    if threads < 1
        throw(ArgumentError("threads must be at least 1, got $(threads)"))
    end
    return OpenCourant(find_opencourant(path), threads, precision)
end

const OPENCOURANT_VARIABLE = "NURI_OPENCOURANT_PATH"

"""
    find_opencourant(path=nothing) -> String

OpenCourant 폴더를 찾는다. `path`, 환경 변수 `NURI_OPENCOURANT_PATH` 순서로 본다.
없거나 모자란 파일이 있으면 설치 방법을 담은 `ArgumentError`를 던진다.
"""
function find_opencourant(path=nothing)
    guide = "Install OpenCourant yourself from https://opencourant.org/downloads/ or " *
            "https://github.com/OpenCourant/OpenCourant/releases, then set the environment variable " *
            "$(OPENCOURANT_VARIABLE) or [solver] path to its folder. See docs/crash.md."
    root = path === nothing ? get(ENV, OPENCOURANT_VARIABLE, "") : String(path)
    if isempty(root)
        throw(ArgumentError("OpenCourant was not found. $(guide)"))
    end
    root = abspath(root)
    needed = [executable_path(root, "starter", "double"), executable_path(root, "engine", "double"),
              converter_path(root, "th_to_csv"), joinpath(root, "hm_cfg_files")]
    for item in needed
        if !ispath(item)
            throw(ArgumentError("OpenCourant folder $(repr(root)) has no $(relpath(item, root)). $(guide)"))
        end
    end
    return root
end

# 배포판마다 다른 이름 끝. Linux x86-64, Linux arm64, Windows를 구분한다.
function platform_name()
    if Sys.iswindows()
        return "win64"
    end
    return Sys.ARCH == :aarch64 ? "linuxa64" : "linux64"
end

function executable_path(root::AbstractString, program::AbstractString, precision::AbstractString)
    ending = precision == "single" ? "_sp" : ""
    if Sys.iswindows()
        return joinpath(root, "exec", "$(program)_win64$(ending).exe")
    end
    return joinpath(root, "exec", "$(program)_$(platform_name())_gf$(ending)")
end

function converter_path(root::AbstractString, program::AbstractString)
    ending = Sys.iswindows() ? "_win64.exe" : "_$(platform_name())_gf"
    return joinpath(root, "exec", program * ending)
end

# OpenCourant가 쓰는 환경 변수. 이 프로그램을 켤 때만 준다.
function solver_environment(solver::OpenCourant)
    platform = platform_name()
    library_variable = Sys.iswindows() ? "PATH" : "LD_LIBRARY_PATH"
    separator = Sys.iswindows() ? ";" : ":"
    folders = [joinpath(solver.path, "extlib", "hm_reader", platform)]
    if Sys.iswindows()
        push!(folders, joinpath(solver.path, "extlib", "intelOneAPI_runtime", platform))
    end
    previous = get(ENV, library_variable, "")
    if !isempty(previous)
        push!(folders, previous)
    end
    environment = copy(ENV)
    environment["OPENCOURANT_PATH"] = solver.path
    environment["RAD_CFG_PATH"] = joinpath(solver.path, "hm_cfg_files")
    environment["RAD_H3D_PATH"] = joinpath(solver.path, "extlib", "h3d", "lib", platform)
    environment["OMP_NUM_THREADS"] = string(solver.threads)
    environment["OMP_STACKSIZE"] = "400m"
    environment["KMP_STACKSIZE"] = "400m"
    environment[library_variable] = join(folders, separator)
    return environment
end

# starter가 남긴 판 번호 (CommitID) 줄
function solver_description(text::AbstractString, solver::OpenCourant)
    found = match(r"CommitID:\s*([0-9a-f]+)", text)
    commit = found === nothing ? "unknown version" : first(found.captures[1], 10)
    return "OpenCourant $(commit), $(solver.precision) precision, $(solver.threads) threads"
end

# 저장한 장면을 VTK로 바꾼다. 장면 파일은 이름A001, 이름A002, … 이다.
function convert_frames(solver::OpenCourant, directory::AbstractString, name::AbstractString, environment)
    converter = converter_path(solver.path, "anim_to_vtk")
    frames = String[]
    for file in sort(readdir(directory))
        found = match(Regex("^$(name)A([0-9]+)\$"), file)
        if found === nothing
            continue
        end
        vtk_path = joinpath(directory, "$(name)_$(found.captures[1]).vtk")
        converted, _ = run_program(`$converter $file`, directory, environment, "convert.log"; output_path=vtk_path)
        if !converted || filesize(vtk_path) == 0
            throw(ErrorException("anim_to_vtk could not convert $(file)"))
        end
        push!(frames, vtk_path)
    end
    return frames
end

"""
    solve_crash(solver, problem; directory=nothing, name="part", decisions=DecisionLog()) -> CrashResult

충돌 문제를 바깥 솔버로 푼다. 시간 간격은 솔버가 안정 조건 Δt ≤ 2/ω_max로 정한다.
`directory`를 주면 입력, 기록, VTK 장면을 그 폴더에 남긴다. 주지 않으면 임시 폴더에서 풀고 지운다.
모델 검사나 계산이 정상으로 끝나지 않으면 솔버가 적은 오류를 담은 `ErrorException`을 던진다.
"""
function solve_crash(solver::OpenCourant, problem::WallImpact; directory=nothing, name::AbstractString="part",
                     decisions=NuriCore.DecisionLog())
    if !occursin(r"^[A-Za-z][A-Za-z0-9_]*$", name)
        throw(ArgumentError("run name must use letters, digits and _ only, got $(repr(name))"))
    end
    if directory === nothing
        return mktempdir(folder -> run_opencourant(solver, problem, folder, name, decisions, false))
    end
    folder = abspath(directory)
    mkpath(folder)
    remove_old_results(folder, name)
    return run_opencourant(solver, problem, folder, name, decisions, true)
end

# 같은 폴더에서 다시 풀 때, 앞 실행의 결과가 새 결과와 섞이지 않게 지운다. 이 이름으로 만든 결과 파일만 지운다.
function remove_old_results(folder::AbstractString, name::AbstractString)
    pattern = Regex("^$(name)(A[0-9]+|T[0-9]+|T[0-9]+\\.csv|_[0-9]+\\.vtk|_[0-9]+\\.out|_[0-9]+_[0-9]+\\.rst|_000[2-9]\\.rad)\$")
    for file in readdir(folder)
        if occursin(pattern, file)
            rm(joinpath(folder, file))
        end
    end
end

function run_opencourant(solver::OpenCourant, problem::WallImpact, folder, name, decisions, save_frames::Bool)
    model_path, settings_path = write_opencourant_input(folder, problem; name=name, save_frames=save_frames)
    environment = solver_environment(solver)
    start_s = time()

    starter = executable_path(solver.path, "starter", solver.precision)
    started, starter_log = run_program(`$starter -i $(basename(model_path)) -np 1 -nt $(solver.threads)`,
                                       folder, environment, "starter.log")
    listing_path = joinpath(folder, "$(name)_0000.out")
    listing = isfile(listing_path) ? read(listing_path, String) : starter_log
    if !started || occursin("TERMINATION WITH ERROR", starter_log)
        throw(ErrorException("OpenCourant rejected the model:\n$(error_lines(listing))"))
    end

    engine_logs = String[]
    histories = CrashHistory[]
    segment_limit = problem.continue_until_stopped ? SEGMENT_LIMIT : 1
    for segment in 1:segment_limit
        if segment > 1
            settings_path = joinpath(folder, settings_file(name, segment))
            open(io -> write_run_settings(io, name, problem, save_frames, segment), settings_path, "w")
        end
        push!(engine_logs, run_engine(solver, folder, basename(settings_path), environment))
        push!(histories, read_segment_history(solver, folder, name, segment, environment, problem))
        if histories[end].mass_velocity_m_s[end] <= STOPPED_SPEED_FRACTION * impact_speed(problem)
            break
        end
    end
    run_time_s = time() - start_s
    if length(histories) > 1
        push!(decisions, NuriCore.SettingDecision("impact.segments", length(histories), :auto,
            "첫 end_time에 부품이 아직 벽 쪽으로 움직여서, 멈출 때까지 같은 길이의 구간을 이어 풂 (최대 $(SEGMENT_LIMIT)개)"))
    end
    frames = save_frames ? convert_frames(solver, folder, name, environment) : String[]
    return CrashResult(problem, join_histories(histories); decisions=decisions,
                       solver_text=solver_description(starter_log, solver),
                       added_mass_fraction=added_mass_from_log(engine_logs[end]), run_time_s=run_time_s,
                       frame_files=frames)
end

# 자동으로 이어 푸는 구간 수의 한계
const SEGMENT_LIMIT = 6

# 한 구간을 시간 적분하고 화면 출력을 돌려준다.
function run_engine(solver::OpenCourant, folder, settings_name, environment)
    engine = executable_path(solver.path, "engine", solver.precision)
    finished, engine_log = run_program(`$engine -i $settings_name`, folder, environment, "engine.log")
    if !finished || !occursin("NORMAL TERMINATION", engine_log)
        throw(ErrorException("OpenCourant stopped before the end:\n$(error_lines(engine_log))"))
    end
    return engine_log
end

function read_segment_history(solver::OpenCourant, folder, name, segment::Integer, environment, problem::WallImpact)
    converter = converter_path(solver.path, "th_to_csv")
    record_name = "$(name)T$(lpad(segment, 2, '0'))"
    converted, converter_log = run_program(`$converter $record_name`, folder, environment, "history.log")
    history_path = joinpath(folder, record_name * ".csv")
    if !converted || !isfile(history_path)
        throw(ErrorException("th_to_csv could not convert the history:\n$(converter_log)"))
    end
    return read_opencourant_history(history_path, problem)
end
