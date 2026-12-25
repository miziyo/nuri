# 형상을 매끄러운 조각 함수 (원자)와 논리식 (그리고, 또는, 아니다)으로 나눈다.
# 잘린 칸 적분에서 φ 하나를 1차 보간하면 뾰족한 모서리가 깎여 (모따기) 경계 넓이에 O(h) 오차가 생긴다.
# 원자마다 따로 자르면 평면 모서리는 정확히, 곡면은 O(h²)으로 남는다.

"""
    ImplicitAtom

매끄러운 조각 함수 ψ(x) (안 ≤ 0). 형상 경계는 원자들의 0 등위면 조각으로 이루어진다.
"""
abstract type ImplicitAtom end

"""
    PlaneAtom(normal, offset_m)

평면 ψ(x) = n·x − d. n은 단위 바깥 법선이다.
"""
struct PlaneAtom <: ImplicitAtom
    normal::Point3
    offset_m::Float64
end

atom_value(atom::PlaneAtom, x) = dot3(atom.normal, x) - atom.offset_m

"""
    CylinderSideAtom(center, axis, radius_m)

무한 원기둥 옆면 ψ(x) = |x − c − ((x − c)·a) a| − R.
"""
struct CylinderSideAtom <: ImplicitAtom
    center::Point3
    axis::Point3
    radius_m::Float64
end

function atom_value(atom::CylinderSideAtom, x)
    offset = sub3(x, atom.center)
    axial = dot3(offset, atom.axis)
    radial = sub3(offset, scale3(atom.axis, axial))
    return norm3(radial) - atom.radius_m
end

"""
    ShapeAtom(shape)

나눌 수 없는 도형 (구, 표본 도형) 전체를 원자 하나로 쓴다: ψ = φ_shape.
"""
struct ShapeAtom{S <: Shape} <: ImplicitAtom
    shape::S
end

atom_value(atom::ShapeAtom, x) = signed_distance(atom.shape, x)

translate_atom(atom::PlaneAtom, offset) = PlaneAtom(atom.normal, atom.offset_m + dot3(atom.normal, offset))
translate_atom(atom::CylinderSideAtom, offset) = CylinderSideAtom(add3(atom.center, offset), atom.axis, atom.radius_m)
translate_atom(atom::ShapeAtom, offset) = ShapeAtom(Translated(atom.shape, offset))

"""
    ImplicitFormula

원자 번호 위의 논리식. `FormulaAtom(id)`: ψ_id ≤ 0, `FormulaAnd`, `FormulaOr`, `FormulaNot`.
"""
abstract type ImplicitFormula end

struct FormulaAtom <: ImplicitFormula
    id::Int
end

struct FormulaAnd <: ImplicitFormula
    parts::Vector{ImplicitFormula}
end

struct FormulaOr <: ImplicitFormula
    parts::Vector{ImplicitFormula}
end

struct FormulaNot <: ImplicitFormula
    part::ImplicitFormula
end

"""
    FormulaSplit(id, inside_part, outside_part)

원자 하나로 공간을 나눈다: ψ_id ≤ 0이면 `inside_part`, 아니면 `outside_part`.
"""
struct FormulaSplit <: ImplicitFormula
    id::Int
    inside_part::ImplicitFormula
    outside_part::ImplicitFormula
end

"""
    ImplicitRegion(shape)

형상 Ω를 원자 ψ_1..ψ_m과 논리식으로 나타낸다. `shape`는 빠른 안·밖 판정용으로 같이 둔다.

- 상자: 평면 6개의 그리고.
- 원기둥: 옆면과 끝 평면 2개의 그리고.
- 합집합 → 또는, 교집합 → 그리고, 차집합 A \\ B → A 그리고 (B 아니다), 이동 → 원자 이동.
- STL, STEP: `MeshAtom` 하나. 칸마다 `localize_region`이 매끄러운 조각들로 바꾼다 (`mesh_region.jl`).
- 그 밖 (구, 표본 도형): 원자 하나.
"""
struct ImplicitRegion{S <: Shape}
    shape::S
    atoms::Vector{ImplicitAtom}
    formula::ImplicitFormula
end

function ImplicitRegion(shape::Shape)
    atoms = ImplicitAtom[]
    formula = build_formula!(atoms, shape, (0.0, 0.0, 0.0))
    return ImplicitRegion(shape, atoms, formula)
end

"""
    region_atom_value(region, atom_id, x) -> Float64

`region`의 원자 값 ψ_id(x). 자주 나오는 평면과 원기둥은 타입을 먼저 가려서, 실행 중에 함수를 찾는 시간을 줄인다.
"""
function region_atom_value(region::ImplicitRegion, atom_id::Int, x::Point3)
    atom = region.atoms[atom_id]
    if atom isa PlaneAtom
        return atom_value(atom, x)
    elseif atom isa CylinderSideAtom
        return atom_value(atom, x)
    end
    return atom_value(atom, x)::Float64
end

function add_atom!(atoms::Vector{ImplicitAtom}, atom::ImplicitAtom)
    push!(atoms, atom)
    return FormulaAtom(length(atoms))
end

function build_formula!(atoms, shape::Shape, offset)
    return add_atom!(atoms, translate_atom(ShapeAtom(shape), offset))
end

function build_formula!(atoms, shape::Box, offset)
    center = add3(shape.center, offset)
    parts = ImplicitFormula[]
    for axis in 1:3
        for side in (-1.0, 1.0)
            normal = ntuple(index -> index == axis ? side : 0.0, 3)
            # n·x ≤ n·c + s/2
            push!(parts, add_atom!(atoms, PlaneAtom(normal, side * center[axis] + shape.half_size[axis])))
        end
    end
    return FormulaAnd(parts)
end

function build_formula!(atoms, shape::Cylinder, offset)
    center = add3(shape.center, offset)
    axis = shape.axis
    parts = ImplicitFormula[]
    push!(parts, add_atom!(atoms, CylinderSideAtom(center, axis, shape.radius_m)))
    push!(parts, add_atom!(atoms, PlaneAtom(axis, dot3(axis, center) + shape.half_length_m)))
    push!(parts, add_atom!(atoms, PlaneAtom(scale3(axis, -1.0), -dot3(axis, center) + shape.half_length_m)))
    return FormulaAnd(parts)
end

function build_formula!(atoms, shape::Translated, offset)
    return build_formula!(atoms, shape.shape, add3(offset, shape.offset))
end

function build_formula!(atoms, shape::ShapeUnion, offset)
    return FormulaOr(ImplicitFormula[build_formula!(atoms, part, offset) for part in shape.shapes])
end

function build_formula!(atoms, shape::ShapeIntersection, offset)
    return FormulaAnd(ImplicitFormula[build_formula!(atoms, part, offset) for part in shape.shapes])
end

function build_formula!(atoms, shape::ShapeDifference, offset)
    base = build_formula!(atoms, shape.base, offset)
    removed = build_formula!(atoms, shape.removed, offset)
    return FormulaAnd(ImplicitFormula[base, FormulaNot(removed)])
end

"""
    FormulaConstant(value)

참 또는 거짓 상수 (`simplify_formula`의 결과에만 나온다).
"""
struct FormulaConstant <: ImplicitFormula
    value::Bool
end

"""
    simplify_formula(formula, atom_status) -> ImplicitFormula

작은 칸에서 상태가 정해진 원자 (`:inside` → 참, `:outside` → 거짓)를 상수로 바꾸고 논리식을 줄인다.
`:mixed`와 `:touching`, `:touching_outside` (칸 면에 안쪽이나 바깥쪽에서 닿은 평면) 원자는 남긴다. 걸친 원자로만 자르면 계산이 크게 준다.
"""
function simplify_formula(formula::FormulaAtom, atom_status)
    status = atom_status[formula.id]
    if status == :inside
        return FormulaConstant(true)
    elseif status == :outside
        return FormulaConstant(false)
    end
    return formula
end

simplify_formula(formula::FormulaConstant, atom_status) = formula

function simplify_formula(formula::FormulaNot, atom_status)
    inner = simplify_formula(formula.part, atom_status)
    if inner isa FormulaConstant
        return FormulaConstant(!inner.value)
    end
    return FormulaNot(inner)
end

function simplify_formula(formula::Union{FormulaAnd, FormulaOr}, atom_status)
    # 그리고: 거짓 하나면 거짓, 참은 뺀다. 또는: 참 하나면 참, 거짓은 뺀다.
    absorbing = formula isa FormulaOr
    parts = ImplicitFormula[]
    for part in formula.parts
        simplified = simplify_formula(part, atom_status)
        if simplified isa FormulaConstant
            if simplified.value == absorbing
                return FormulaConstant(absorbing)
            end
            continue
        end
        push!(parts, simplified)
    end
    if isempty(parts)
        return FormulaConstant(!absorbing)
    end
    if length(parts) == 1
        return parts[1]
    end
    return formula isa FormulaAnd ? FormulaAnd(parts) : FormulaOr(parts)
end

function simplify_formula(formula::FormulaSplit, atom_status)
    status = atom_status[formula.id]
    if status == :inside
        return simplify_formula(formula.inside_part, atom_status)
    elseif status == :outside
        return simplify_formula(formula.outside_part, atom_status)
    end
    return FormulaSplit(formula.id, simplify_formula(formula.inside_part, atom_status),
                        simplify_formula(formula.outside_part, atom_status))
end

"""
    formula_holds(formula, atom_signs) -> Bool

원자 안·밖 표시 (`atom_signs[id]`가 참이면 ψ_id ≤ 0)로 논리식을 계산한다.
"""
formula_holds(formula::FormulaAtom, atom_signs) = atom_signs[formula.id]
formula_holds(formula::FormulaConstant, atom_signs) = formula.value
formula_holds(formula::FormulaSplit, atom_signs) =
    formula_holds(atom_signs[formula.id] ? formula.inside_part : formula.outside_part, atom_signs)::Bool
formula_holds(formula::FormulaNot, atom_signs) = !(formula_holds(formula.part, atom_signs)::Bool)

function formula_holds(formula::FormulaAnd, atom_signs)
    for part in formula.parts
        holds::Bool = formula_holds(part, atom_signs)
        if !holds
            return false
        end
    end
    return true
end

function formula_holds(formula::FormulaOr, atom_signs)
    for part in formula.parts
        if formula_holds(part, atom_signs)::Bool
            return true
        end
    end
    return false
end

"""
    BoxedSampledShape(shape)

표본 도형 (`SampledShape`, defeaturing이 만든다)을 감싸 상자 밖에서 계산을 줄인다.
형상의 안 점은 모두 `shape.box` 안에 있다. 점이 상자에서 표본 간격 2개보다 멀면
상자까지의 거리 (참 거리 이하, 양수)를 돌려준다. 부호와 0 등위면은 바뀌지 않는다.
"""
struct BoxedSampledShape <: Shape
    shape::SampledShape
    margin_m::Float64
end

BoxedSampledShape(shape::SampledShape) = BoxedSampledShape(shape, 2 * shape.grid.spacing_m)

NuriGeometry.bounding_box(shape::BoxedSampledShape) = bounding_box(shape.shape)
# 면 조각 수와 곡률 (형상 기준 세분화가 쓴다)은 감싼 표본 도형에 맡긴다.
NuriGeometry.surface_patch_count(shape::BoxedSampledShape, x, tolerance_m::Real) = surface_patch_count(shape.shape, x, tolerance_m)
NuriGeometry.patch_curvature(shape::BoxedSampledShape, x, tolerance_m::Real) = patch_curvature(shape.shape, x, tolerance_m)

function NuriGeometry.signed_distance(shape::BoxedSampledShape, x)
    box = shape.shape.box
    gap = (max(box.lo[1] - x[1], x[1] - box.hi[1], 0.0),
           max(box.lo[2] - x[2], x[2] - box.hi[2], 0.0),
           max(box.lo[3] - x[3], x[3] - box.hi[3], 0.0))
    distance_to_box = norm3(gap)
    if distance_to_box > shape.margin_m
        return distance_to_box
    end
    return signed_distance(shape.shape, x)
end

"""
    accelerate_shape(shape) -> Shape

CSG 나무 안의 `SampledShape`를 `BoxedSampledShape`로 바꾼다. 형상은 같고 계산만 빨라진다.
"""
accelerate_shape(shape::Shape) = shape
accelerate_shape(shape::SampledShape) = BoxedSampledShape(shape)
accelerate_shape(shape::Translated) = Translated(accelerate_shape(shape.shape), shape.offset)
accelerate_shape(shape::ShapeUnion) = ShapeUnion(Shape[accelerate_shape(part) for part in shape.shapes])
accelerate_shape(shape::ShapeIntersection) = ShapeIntersection(Shape[accelerate_shape(part) for part in shape.shapes])
accelerate_shape(shape::ShapeDifference) = ShapeDifference(accelerate_shape(shape.base), accelerate_shape(shape.removed))
