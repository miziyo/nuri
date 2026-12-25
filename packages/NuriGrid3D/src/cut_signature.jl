# 단면이 같은 부품 (긴 축, 판, 형강)에서는 축을 따라 놓인 칸들이 똑같이 잘린다. 칸에서 본 경계의 모양을 정수 목록으로 적어 같은 칸을 찾는다.

# 좌표는 칸 크기의 이 비율로 반올림해서 비교한다. 적분점도 이 정도까지만 다르다.
const SIGNATURE_STEP = 1e-10

"""
    cut_signature(region, corner, h) -> Union{Nothing, Vector{Int}}

칸 (아래 모서리 `corner`, 변 `h`)을 지나는 경계의 모양. 크기가 같은 두 칸의 값이 같으면 `element_quadrature`의 결과도 같다.
칸을 지나는 원자가 모두 평면이나 원기둥이면, 칸 모서리에서 잰 원자의 위치와 줄인 논리식을 적는다. 그 밖의 원자가 있으면 `nothing`이다.
"""
function cut_signature(region::ImplicitRegion, corner::Point3, h::Float64)
    local_region = localize_region(region, corner, h)
    if !holds_in_children(local_region)
        return nothing
    end
    _, _, atom_status = cube_status(local_region, corner, h)
    signature = Int[]
    is_complete = add_signature!(signature, simplify_formula(local_region.formula, atom_status), local_region, corner, h)
    return is_complete ? signature : nothing
end

signature_number(value::Real) = round(Int, value / SIGNATURE_STEP)

# `signature`에 논리식을 적는다. 적을 수 없는 원자가 있으면 거짓을 돌려준다.
function add_signature!(signature, formula::FormulaAtom, region, corner, h)
    return add_atom_signature!(signature, region.atoms[formula.id], corner, h)
end

function add_signature!(signature, formula::FormulaConstant, region, corner, h)
    push!(signature, formula.value ? 1 : 2)
    return true
end

function add_signature!(signature, formula::FormulaNot, region, corner, h)
    push!(signature, 3)
    return add_signature!(signature, formula.part, region, corner, h)
end

function add_signature!(signature, formula::Union{FormulaAnd, FormulaOr}, region, corner, h)
    push!(signature, formula isa FormulaAnd ? 4 : 5, length(formula.parts))
    return all(part -> add_signature!(signature, part, region, corner, h), formula.parts)
end

function add_signature!(signature, formula::FormulaSplit, region, corner, h)
    push!(signature, 8)
    return add_atom_signature!(signature, region.atoms[formula.id], corner, h) &&
           add_signature!(signature, formula.inside_part, region, corner, h) &&
           add_signature!(signature, formula.outside_part, region, corner, h)
end

add_atom_signature!(signature, atom::ImplicitAtom, corner, h) = false

function add_atom_signature!(signature, atom::PlaneAtom, corner, h)
    push!(signature, 6, signature_number.(atom.normal)..., signature_number(atom_value(atom, corner) / h))
    return true
end

# 원기둥은 축 방향으로 옮겨도 같으므로 축까지의 수직 거리만 적는다.
function add_atom_signature!(signature, atom::CylinderSideAtom, corner, h)
    offset = sub3(corner, atom.center)
    radial = sub3(offset, scale3(atom.axis, dot3(offset, atom.axis)))
    push!(signature, 7, signature_number.(atom.axis)..., signature_number.(scale3(radial, 1 / h))..., signature_number(atom.radius_m / h))
    return true
end
