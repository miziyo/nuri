# 조립품 파일에서 부품마다 입체가 하나씩 있는 STEP을 만든다.

"""
    AssemblyBuild

- `plan`: 부품의 자리와 남은 움직임 (`AssemblyPlan`).
- `step_path`, `volume_mm3`, `lower_mm`, `upper_mm`, `faces`: `ModelBuild`와 같다. 면의 이름은 `"부품/면 이름"`이다.
- `overlaps`: 서로 파고든 부품의 쌍. 확인하지 않았으면 `nothing`이다.
"""
struct AssemblyBuild
    plan::AssemblyPlan
    step_path::String
    volume_mm3::Float64
    lower_mm::NTuple{3, Float64}
    upper_mm::NTuple{3, Float64}
    faces::Vector{ModelFace}
    overlaps::Union{Nothing, Vector{PartOverlap}}
end

"""
    build_assembly(path; step_path=nothing, engine=OpenCascade(), find_file=find_part_file, find_overlaps=true) -> AssemblyBuild

조립품 파일로 STEP을 만든다. 경로와 실패했을 때의 약속은 `build_model`과 같다.
"""
function build_assembly(path::AbstractString; step_path=nothing, engine::Union{Nothing, AbstractShapeEngine}=nothing,
                        find_file=find_part_file, find_overlaps::Bool=true)
    assembly = read_assembly(path)
    target = step_path === nothing ? splitext(path)[1] * ".step" : String(step_path)
    shape_engine = engine === nothing ? OpenCascade() : engine
    plan = place_parts(assembly; engine=shape_engine, find_file=find_file)
    for part in plan.parts
        protect_input(part.step_path, target, "part.$(part.id).file")
    end
    temporary = tempname(dirname(abspath(target))) * ".step"
    try
        report, overlaps = run_engine(shape_engine, plan, temporary; find_overlaps=find_overlaps)
        check_step_file(temporary, report)
        mv(temporary, target; force=true)
        return AssemblyBuild(plan, target, report.volume_mm3, report.lower_mm, report.upper_mm, report.faces, find_overlaps ? overlaps : nothing)
    finally
        rm(temporary; force=true)
    end
end
