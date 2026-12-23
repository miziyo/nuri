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

# 프로그램 하나를 작업 폴더에서 실행하고 (성공 여부, 화면 출력)을 돌려준다.
# `output_path`를 주면 표준 출력을 그 파일에 담고, 오류 출력만 돌려준다.
function run_program(command::Cmd, directory::AbstractString, environment, log_name::AbstractString; output_path=nothing)
    log_path = joinpath(directory, log_name)
    prepared = ignorestatus(setenv(command, environment; dir=directory))
    standard_output = output_path === nothing ? log_path : output_path
    process = run(pipeline(prepared, stdout=standard_output, stderr=log_path))
    return success(process), read(log_path, String)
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
    solve_crash(solver, problem; directory=nothing, name="tube", decisions=DecisionLog()) -> CrashResult

충돌 문제를 바깥 솔버로 푼다. 시간 간격은 솔버가 안정 조건 Δt ≤ 2/ω_max로 정한다.
`directory`를 주면 입력, 기록, VTK 장면을 그 폴더에 남긴다. 주지 않으면 임시 폴더에서 풀고 지운다.
모델 검사나 계산이 정상으로 끝나지 않으면 솔버가 적은 오류를 담은 `ErrorException`을 던진다.
"""
function solve_crash(solver::OpenCourant, problem::TubeImpact; directory=nothing, name::AbstractString="tube",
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
    pattern = Regex("^$(name)(A[0-9]+|T[0-9]+|T[0-9]+\\.csv|_[0-9]+\\.vtk|_[0-9]+\\.out|_[0-9]+_[0-9]+\\.rst)\$")
    for file in readdir(folder)
        if occursin(pattern, file)
            rm(joinpath(folder, file))
        end
    end
end

function run_opencourant(solver::OpenCourant, problem::TubeImpact, folder, name, decisions, save_frames::Bool)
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

    engine = executable_path(solver.path, "engine", solver.precision)
    finished, engine_log = run_program(`$engine -i $(basename(settings_path))`, folder, environment, "engine.log")
    if !finished || !occursin("NORMAL TERMINATION", engine_log)
        throw(ErrorException("OpenCourant stopped before the end:\n$(error_lines(engine_log))"))
    end
    run_time_s = time() - start_s

    converter = converter_path(solver.path, "th_to_csv")
    converted, converter_log = run_program(`$converter $(name)T01`, folder, environment, "history.log")
    history_path = joinpath(folder, "$(name)T01.csv")
    if !converted || !isfile(history_path)
        throw(ErrorException("th_to_csv could not convert the history:\n$(converter_log)"))
    end
    history = read_opencourant_history(history_path, problem)
    frames = save_frames ? convert_frames(solver, folder, name, environment) : String[]
    return CrashResult(problem, history; decisions=decisions, solver_text=solver_description(starter_log, solver),
                       added_mass_fraction=added_mass_from_log(engine_log), run_time_s=run_time_s, frame_files=frames)
end
