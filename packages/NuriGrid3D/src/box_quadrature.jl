# 축에 나란한 평면만 지나는 칸의 적분점. 남는 부분이 상자이므로 사면체로 나누지 않고 가우스 점만으로 정확히 적분한다.
# 상자나 판처럼 평평한 부품에서는 잘린 칸의 대부분이 이런 칸이다.

# 평면의 법선이 한 축에서 이만큼 기울어도 축에 나란하다고 본다 (STEP 좌표의 반올림).
const AXIS_ALIGNED_TILT = 1e-12

"""
    AxisAlignedPart

칸에서 형상 안에 남는 상자 [lo, hi] (칸 기준 좌표). `lower_atoms`, `upper_atoms`는 축마다 그 면을 만든 평면 원자의 번호이고, 칸의 면이면 0이다.
"""
struct AxisAlignedPart
    lo::Point3
    hi::Point3
    lower_atoms::NTuple{3, Int}
    upper_atoms::NTuple{3, Int}
end

"""
    axis_aligned_part(region, formula, corner, h, sub_corner, sub_size) -> Union{Nothing, AxisAlignedPart}

작은 칸에서 `formula`가 축에 나란한 반공간들의 교집합이면 남는 상자, 아니면 `nothing`이다.
반공간 n·x ≤ d는 n = +e_i이면 x_i ≤ d, n = −e_i이면 x_i ≥ −d다.
"""
function axis_aligned_part(region::ImplicitRegion, formula::ImplicitFormula, corner::Point3, h::Float64, sub_corner, sub_size::Float64)
    whole = AxisAlignedPart(sub_corner, sub_corner .+ sub_size, (0, 0, 0), (0, 0, 0))
    return cut_box(whole, region, formula, true, corner, h, SNAP_FRACTION * sub_size)
end

# `sense`가 거짓이면 논리식의 반대쪽을 남긴다. 상자로 남지 않는 논리식이면 `nothing`이다.
cut_box(part::AxisAlignedPart, region, formula::ImplicitFormula, sense::Bool, corner, h, snap) = nothing
cut_box(part::AxisAlignedPart, region, formula::FormulaNot, sense::Bool, corner, h, snap) =
    cut_box(part, region, formula.part, !sense, corner, h, snap)
cut_box(part::AxisAlignedPart, region, formula::FormulaConstant, sense::Bool, corner, h, snap) = formula.value == sense ? part : nothing

function cut_box(part::AxisAlignedPart, region, formula::Union{FormulaAnd, FormulaOr}, sense::Bool, corner, h, snap)
    if (formula isa FormulaAnd) != sense
        return nothing
    end
    for piece in formula.parts
        part = cut_box(part, region, piece, sense, corner, h, snap)
        if part === nothing
            return nothing
        end
    end
    return part
end

function cut_box(part::AxisAlignedPart, region, formula::FormulaSplit, sense::Bool, corner, h, snap)
    is_dropped(side) = side isa FormulaConstant && side.value != sense
    if is_dropped(formula.outside_part)
        kept_side, kept_part = true, formula.inside_part
    elseif is_dropped(formula.inside_part)
        kept_side, kept_part = false, formula.outside_part
    else
        return nothing
    end
    part = cut_box(part, region, FormulaAtom(formula.id), kept_side, corner, h, snap)
    return part === nothing ? nothing : cut_box(part, region, kept_part, sense, corner, h, snap)
end

function cut_box(part::AxisAlignedPart, region, formula::FormulaAtom, sense::Bool, corner, h, snap)
    atom = region.atoms[formula.id]
    if atom isa PlaneAtom
        return cut_box_by_plane(part, atom, formula.id, sense, corner, h, snap)
    end
    return nothing
end

function cut_box_by_plane(part::AxisAlignedPart, atom::PlaneAtom, atom_id::Int, sense::Bool, corner, h, snap)
    normal = atom.normal
    axis = argmax(abs.(normal))
    if any(other -> other != axis && abs(normal[other]) > AXIS_ALIGNED_TILT, 1:3)
        return nothing
    end
    position = (atom.offset_m / normal[axis] - corner[axis]) / h
    keeps_lower_side = (normal[axis] > 0) == sense
    # 상자의 면과 반올림 수준으로 겹치는 평면은 그 면에 놓는다.
    for edge in (part.lo[axis], part.hi[axis])
        if abs(position - edge) <= snap
            position = edge
        end
    end
    replace_axis(values, value) = Base.setindex(values, value, axis)
    if keeps_lower_side && position <= part.hi[axis]
        return AxisAlignedPart(part.lo, replace_axis(part.hi, max(position, part.lo[axis])), part.lower_atoms, replace_axis(part.upper_atoms, atom_id))
    elseif !keeps_lower_side && position >= part.lo[axis]
        return AxisAlignedPart(replace_axis(part.lo, min(position, part.hi[axis])), part.hi, replace_axis(part.lower_atoms, atom_id), part.upper_atoms)
    end
    return part
end

# 남은 상자의 부피 적분점과, 평면이 만든 면의 적분점을 더한다.
function add_box_part!(quadrature::ElementQuadrature, region::ImplicitRegion, part::AxisAlignedPart, settings)
    sizes = part.hi .- part.lo
    # 두께가 반올림 수준인 조각은 버린다 (`add_tetrahedron!`의 문턱과 같은 크기).
    if prod(sizes) <= 1e-14
        return quadrature
    end
    add_gauss_box!(quadrature, part.lo, sizes, settings.h, settings.box_gauss == 3 ? GAUSS_RULE_3 : GAUSS_RULE_2)
    if !settings.with_surface
        return quadrature
    end
    for axis in 1:3, (side, atoms) in ((-1, part.lower_atoms), (1, part.upper_atoms))
        if atoms[axis] != 0
            # 이 면에 바깥에서 닿은 다른 입체가 있을 수 있으므로 논리식을 줄이지 않는다.
            add_gauss_face!(quadrature, region, region.formula, settings.partitions, atoms[axis], axis, side, settings.corner, part.lo, sizes, settings.h)
        end
    end
    return quadrature
end

# 기준 좌표의 상자 (모서리 lo, 변 sizes)에 방향마다 `rule`의 가우스 점을 놓는다.
function add_gauss_box!(quadrature::ElementQuadrature, lo::Point3, sizes::Point3, h::Float64, rule)
    points, weights = rule
    volume_m3 = h^3 * prod(sizes)
    for k in eachindex(points), j in eachindex(points), i in eachindex(points)
        push!(quadrature.volume_points, lo .+ sizes .* (points[i], points[j], points[k]))
        push!(quadrature.volume_weights, volume_m3 * weights[i] * weights[j] * weights[k])
    end
    return quadrature
end

"""
    box_quadrature(region, corner, h; box_gauss, with_surface=true) -> Union{Nothing, ElementQuadrature}

칸에서 형상 안에 남는 부분이 상자이거나 칸 전체이거나 비어 있으면 그 정확한 적분점, 아니면 `nothing`이다.
"""
function box_quadrature(region::ImplicitRegion, corner::Point3, h::Float64; box_gauss::Integer, with_surface::Bool=true)
    local_region = localize_region(region, corner, h)
    status, _, atom_status = cube_status(local_region, corner, h)
    if status == :mixed && axis_aligned_part(local_region, simplify_formula(local_region.formula, atom_status), corner, h, (0.0, 0.0, 0.0), 1.0) === nothing
        return nothing
    end
    return element_quadrature(local_region, corner, h; subdivisions=0, with_surface=with_surface, box_gauss=box_gauss)
end
