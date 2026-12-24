# 형상 엔진 OpenCASCADE를 따로 켠 프로그램으로 쓴다. 저장소에는 OpenCASCADE가 없고 사용자가 설치한다.
# Nuri는 만드는 순서를 파일로 넘기고, Python 프로그램 (worker/)이 쓴 STEP과 잰 값만 읽는다.

const CAD_PYTHON_VARIABLE = "NURI_CAD_PYTHON"
const OPEN_CASCADE_WORKER = joinpath(dirname(@__DIR__), "worker", "open_cascade_worker.py")

"""
    find_cad_python(path=nothing) -> String

OpenCASCADE (`cadquery-ocp-novtk`)를 설치한 Python을 찾는다. `path`, 환경 변수 `NURI_CAD_PYTHON`,
`python3`, `python` 순서로 본다.
"""
function find_cad_python(path=nothing)
    guide = "Install it once: python3 -m venv nuri-cad, then nuri-cad/bin/pip install cadquery-ocp-novtk==7.9.3.1.1, " *
            "then set $(CAD_PYTHON_VARIABLE) to nuri-cad/bin/python (Windows: nuri-cad\\Scripts\\python.exe). See docs/cad.md."
    requested = path === nothing ? get(ENV, CAD_PYTHON_VARIABLE, "") : String(path)
    if !isempty(requested)
        if !isfile(requested)
            throw(ModelError("no_engine", "no Python at $(repr(requested))"; hint=guide))
        end
        return abspath(requested)
    end
    for name in ("python3", "python")
        found = Sys.which(name)
        if found !== nothing && success(pipeline(`$(found) -c "import OCP.BRepAlgoAPI, tomllib"`, stdout=devnull, stderr=devnull))
            return found
        end
    end
    throw(ModelError("no_engine", "OpenCASCADE was not found"; hint=guide))
end

"""
    OpenCascade(; python=nothing)

OpenCASCADE 7.9를 Python 묶음 (OCP)으로 부르는 형상 엔진.
"""
struct OpenCascade <: AbstractShapeEngine
    python::String
end

OpenCascade(; python=nothing) = OpenCascade(find_cad_python(python))

run_engine(engine::OpenCascade, plan::BuildPlan, step_path::AbstractString) =
    engine_report(run_worker(engine, Dict("name" => plan.name, "steps" => plan.steps), step_path))

function run_engine(engine::OpenCascade, plan::AssemblyPlan, step_path::AbstractString; find_overlaps::Bool=true)
    parts = [Dict("id" => part.id, "path" => part.step_path, "faces" => part.faces, "names" => part.face_names,
                  "turn" => [part.pose.turn[row, :] for row in 1:3], "shift_mm" => part.pose.shift_mm) for part in placed_pieces(plan)]
    table = run_worker(engine, Dict("name" => plan.name, "parts" => parts, "find_overlaps" => find_overlaps), step_path)
    report = engine_report(table)
    return report, [PartOverlap(Tuple(entry["parts"]), entry["volume_mm3"]) for entry in table["overlaps"]]
end

# 만들 것을 적은 표를 엔진 프로그램에 넘기고, 잰 값의 표를 받는다.
function run_worker(engine::OpenCascade, plan_table::AbstractDict, step_path::AbstractString)
    return mktempdir() do directory
        plan_path = joinpath(directory, "plan.toml")
        report_path = joinpath(directory, "report.toml")
        log_path = joinpath(directory, "log.txt")
        open(io -> TOML.print(io, plan_table), plan_path, "w")
        command = `$(engine.python) $(OPEN_CASCADE_WORKER) $(plan_path) $(step_path) $(report_path)`
        process = run(pipeline(ignorestatus(command), stdout=log_path, stderr=log_path))
        if !isfile(report_path)
            last_lines = join(last(split(strip(read(log_path, String)), "\n"), 5), "\n")
            throw(ModelError("engine_crash", "the shape engine stopped (exit code $(process.exitcode)): $(last_lines)"))
        end
        table = TOML.parsefile(report_path)
        if table["status"] != "ok"
            throw(ModelError(table["code"], table["message"]; where=table["where"], hint=table["hint"]))
        end
        return table
    end
end

function engine_report(table::AbstractDict)
    faces = [ModelFace(face["name"], face["area_mm2"], Tuple(Float64.(face["center_mm"]))) for face in table["faces"]]
    return EngineReport(table["volume_mm3"], Tuple(Float64.(table["lower_mm"])), Tuple(Float64.(table["upper_mm"])),
                        table["solid_count"], faces)
end
