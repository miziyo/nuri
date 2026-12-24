# 모델 파일에서 STEP을 만들고, Nuri의 STEP 읽기로 다시 읽어 면 이름과 부피를 검사한다.

"""
    ModelBuild

만든 결과.

- `step_path`: STEP 파일 (단위 mm).
- `volume_mm3`, `lower_mm`, `upper_mm`: 부피와 상자의 두 모퉁이.
- `faces`: STEP의 면 번호 순서대로 적은 면.
- `warnings`: 사용자가 알아야 할 것.
"""
struct ModelBuild
    name::String
    step_path::String
    volume_mm3::Float64
    lower_mm::NTuple{3, Float64}
    upper_mm::NTuple{3, Float64}
    faces::Vector{ModelFace}
    warnings::Vector{String}
end

"""
    build_model(path; step_path=nothing, engine=OpenCascade(), find_file=find_step_file) -> ModelBuild

모델 파일로 STEP을 만든다. `step_path`가 없으면 모델 파일 옆에 같은 이름의 `.step`을 쓴다.
모델이 가져오는 STEP의 경로는 `find_file`이 찾는다 (`plan_model`과 같다).
실패하면 앞에 만든 STEP 파일을 그대로 두고 `ModelError`를 던진다.
"""
function build_model(path::AbstractString; step_path=nothing, engine::Union{Nothing, AbstractShapeEngine}=nothing,
                     find_file=find_step_file)
    model = read_model(path)
    plan = plan_model(model; find_file=find_file)
    if !has_shape(plan.steps)
        throw(ModelError("no_shape", "the model has no solid yet"; hint="Add an extrude, a revolve or an import."))
    end
    target = step_path === nothing ? splitext(path)[1] * ".step" : String(step_path)
    imports = filter(step -> step["type"] == "import", plan.steps)
    for step in imports
        protect_input(step["path"], target, "feature.$(step["id"]).step")
    end
    shape_engine = engine === nothing ? OpenCascade() : engine
    # 같은 폴더에 새 파일로 만들고, 검사를 통과한 뒤에 바꾼다.
    temporary = tempname(dirname(abspath(target))) * ".step"
    try
        report = with_finer_reading("import_differs") do tolerance_ratio
            for step in imports
                step["faces"] = numbered_faces(read_part_step(step["path"], "feature.$(step["id"]).step"; tolerance_ratio=tolerance_ratio))
            end
            return run_engine(shape_engine, plan, temporary)
        end
        check_step_file(temporary, report)
        mv(temporary, target; force=true)
        warnings = String[]
        if report.solid_count > 1
            push!(warnings, "the shape has $(report.solid_count) separate solids")
        end
        return ModelBuild(model.name, target, report.volume_mm3, report.lower_mm, report.upper_mm, report.faces, warnings)
    finally
        rm(temporary; force=true)
    end
end

# 가져온 파일 위에 결과를 쓰면 원본이 사라진다.
function protect_input(path, target::AbstractString, where)
    if ispath(target) && samefile(path, target)
        throw(ModelError("overwrites_input", "the result would replace the imported file $(repr(path))"; where=where,
                         hint="Give the model file another name than the STEP file."))
    end
end

# 엔진이 잰 값과 Nuri가 읽은 값의 차이 한계. Nuri는 곡면을 삼각형으로 재므로 정확히 같지는 않다.
const AREA_TOLERANCE = 0.01
const VOLUME_TOLERANCE = 0.01
const CENTER_TOLERANCE = 0.01

# 곡면과 삼각형 사이의 거리 (상자 대각선에 대한 비). 큰 부품의 작은 둥글기는 처음 값에서 넓이가 1% 넘게 틀릴 수 있다.
const READING_TOLERANCES = (1e-4, 2e-5)

# work(tolerance_ratio)가 code의 오류를 내면 STEP을 더 촘촘히 읽어 한 번 더 한다. 그래도 다르면 처음 오류를 낸다.
function with_finer_reading(work, code::AbstractString)
    try
        return work(READING_TOLERANCES[1])
    catch exception
        if !isa(exception, ModelError) || exception.code != code
            rethrow()
        end
        try
            return work(READING_TOLERANCES[2])
        catch second
            throw(second isa ModelError ? exception : second)
        end
    end
end

"""
    check_step_file(step_path, report)

STEP을 다시 읽어 면마다 이름, 넓이, 중심이 엔진의 값과 같은지, 전체 부피가 같은지 확인한다.
다르면 더 촘촘히 읽어 다시 본다. 이름이 빠지거나 다른 면에 붙으면 해석 조건이 틀린 자리에 걸리므로, 이때는 오류를 낸다.
"""
check_step_file(step_path::AbstractString, report::EngineReport) =
    with_finer_reading(tolerance_ratio -> compare_step_file(step_path, report, tolerance_ratio), "step_check")

function compare_step_file(step_path, report::EngineReport, tolerance_ratio)
    model = try
        read_step_model(step_path; tolerance_ratio=tolerance_ratio)
    catch exception
        if !isa(exception, Union{ArgumentError, ErrorException})
            rethrow()
        end
        throw(ModelError("step_check", "Nuri cannot read the STEP file that the engine wrote: $(sprint(showerror, exception))";
                         hint="Turn the last features off one by one to find the feature that makes this shape."))
    end
    catalog = boundary_faces(step_shape(model))
    diagonal_mm = sqrt(sum(abs2, report.upper_mm .- report.lower_mm))
    if length(catalog.faces) != length(report.faces)
        throw(ModelError("step_check", "the STEP file has $(length(catalog.faces)) faces, the engine made $(length(report.faces))"))
    end
    for (read_face, made_face) in zip(catalog.faces, report.faces)
        area_mm2 = 1e6 * read_face.area_m2
        distance_mm = sqrt(sum(abs2, 1e3 .* Tuple(read_face.center) .- made_face.center_mm))
        same_area = isapprox(area_mm2, made_face.area_mm2; rtol=AREA_TOLERANCE)
        if read_face.name != made_face.name || !same_area || distance_mm > CENTER_TOLERANCE * diagonal_mm
            throw(ModelError("step_check", "face $(read_face.number) of the STEP file is $(repr(read_face.name)) with $(area_mm2) mm², " *
                                           "expected $(repr(made_face.name)) with $(made_face.area_mm2) mm²"))
        end
    end
    volume_mm3 = 1e9 * sum(enclosed_volume, model.solids)
    if !isapprox(volume_mm3, report.volume_mm3; rtol=VOLUME_TOLERANCE)
        throw(ModelError("step_check", "the STEP file has a volume of $(volume_mm3) mm³, the engine made $(report.volume_mm3) mm³"))
    end
    return nothing
end
