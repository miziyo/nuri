# 형상 엔진을 바꿔 끼우는 자리다. 나중에 만들 자체 Julia 엔진도 이 약속을 따른다.

"""
    AbstractShapeEngine

`BuildPlan`으로 형상을 만드는 엔진. 새 엔진은 `run_engine(engine, plan, step_path)` 하나를 정의한다.
"""
abstract type AbstractShapeEngine end

"""
    ModelFace(name, area_mm2, center_mm)

만든 형상의 면 하나. 이름은 `"bolt.1.wall"`처럼 만든 작업과 자리다. 둘로 나뉜 면은 같은 이름을 쓴다.
"""
struct ModelFace
    name::String
    area_mm2::Float64
    center_mm::NTuple{3, Float64}
end

"""
    EngineReport(volume_mm3, lower_mm, upper_mm, solid_count, faces)

엔진이 잰 값. `faces`의 순서는 STEP 파일의 면 순서와 같다.
"""
struct EngineReport
    volume_mm3::Float64
    lower_mm::NTuple{3, Float64}
    upper_mm::NTuple{3, Float64}
    solid_count::Int
    faces::Vector{ModelFace}
end

"""
    run_engine(engine, plan::BuildPlan, step_path) -> EngineReport
    run_engine(engine, plan::AssemblyPlan, step_path; find_overlaps=true) -> (EngineReport, Vector{PartOverlap})

`plan`대로 형상을 만들어, 면마다 이름을 적은 STEP 파일 (단위 mm)을 `step_path`에 쓴다.
조립품이면 부품을 정한 자리에 놓고, 부품마다 입체를 하나씩 쓴다. 입체의 이름은 부품의 id, 면의 이름은 `"부품/면 이름"`이다.
만들 수 없으면 실패한 작업의 자리를 담은 `ModelError`를 던진다.
"""
function run_engine end

"""
    PartOverlap(parts, volume_mm3)

서로 파고든 부품 두 개와 겹친 부피.
"""
struct PartOverlap
    parts::NTuple{2, String}
    volume_mm3::Float64
end
