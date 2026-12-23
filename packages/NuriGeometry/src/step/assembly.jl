# STEP 조립품을 입체마다 나누고 입체의 이름과 번호를 다룬다. 접촉 해석과 충돌 해석이 함께 쓴다.

"""
    assembly_solids(shape) -> Vector{Shape}

STEP 파일에서 읽은 도형 S = ∪ Sᵢ의 입체 목록 (파일 순서)이다. 기본 도형이나 STL이 섞여 있으면 `ArgumentError`.
"""
assembly_solids(shape::Union{StepSolid, PlacedSolid}) = Shape[shape]

function assembly_solids(shape::Shape)
    is_step_assembly = shape isa ShapeUnion && all(solid -> solid isa Union{StepSolid, PlacedSolid}, shape.shapes)
    if !is_step_assembly
        throw(ArgumentError("[geometry] must be a STEP file alone to use its solids as parts"))
    end
    return copy(shape.shapes)
end

step_solid(solid::StepSolid) = solid
step_solid(placed::PlacedSolid) = placed.solid

# 입체 이름 (`nuri.jl faces`가 보이는 이름). 같은 이름이 여럿이면 "bolt 1", "bolt 2"처럼 번호를 붙인다.
function unique_solid_names(solids)
    raw = [step_solid(solid).name for solid in solids]
    names = String[]
    for (number, name) in enumerate(raw)
        if count(==(name), raw) == 1
            push!(names, name)
        else
            push!(names, "$(name) $(count(==(name), raw[1:number]))")
        end
    end
    return names
end

function solid_number(solid, names)
    number = solid isa Integer ? Int(solid) : findfirst(==(solid), names)
    if number === nothing || number ∉ eachindex(names)
        throw(ArgumentError("no solid $(repr(solid)) in the STEP file; solids: $(join(["$(k) = $(repr(name))" for (k, name) in enumerate(names)], ", "))"))
    end
    return number
end
