# 영역 경계 조건: 속도 지정 (벽, 유입), 미끄럼 벽, 유출.
# 속도는 유령 칸 한 겹으로 경계 조건을 맞춘다. 압력 보정은 모든 경계에서 Neumann이다.

"""
    BoundaryCondition

영역 경계 면 하나의 속도 조건. `VelocityBC`, `SlipBC`, `OutflowBC`가 있다.
"""
abstract type BoundaryCondition end

"""
    VelocityBC(velocity)

경계 속도를 지정한다 (점착 벽, 움직이는 벽, 유입).
`velocity`는 상수 3성분 튜플 (m/s)이거나 함수 `(x, t) -> (u₁, u₂, u₃)`이다.

- 수직 성분: 경계 면의 값을 그대로 둔다.
- 접선 성분, 유체가 지나는 면 (유입): 유령 칸 값 u_g = 2 u_b − u_c로 경계 위 평균이 u_b가 되게 한다.
- 접선 성분, 막힌 면 (벽): u_g = (8 u_b − 6 u₁ + u₂) / 3. 경계값과 안쪽 두 칸 u₁, u₂를 지나는 2차식의 값이다.
  벽의 마찰 ν (u₁ − u_g) / h가 2차 정확도가 된다. 앞의 식은 벽 옆에서 속도가 휘는 흐름 (부력, 압력 기울기)의 마찰을 작게 셈한다.
"""
struct VelocityBC{F} <: BoundaryCondition
    velocity::F
end

VelocityBC(velocity::Tuple) = VelocityBC(ConstantVelocity((Float64(velocity[1]), Float64(velocity[2]), Float64(velocity[3]))))

struct ConstantVelocity
    value::NTuple{3, Float64}
end

(constant::ConstantVelocity)(x, t) = constant.value

"""
    SlipBC()

미끄럼 벽 (대칭면): 수직 속도 u_n = 0, 접선 속도의 수직 미분 ∂u_t/∂n = 0.
"""
struct SlipBC <: BoundaryCondition end

"""
    OutflowBC()

유출: 수직 미분 ∂u/∂n = 0. 그 뒤 유출 면 전체에 같은 값을 더해 질량 보존 Σ u_n A = 0을 맞춘다.
"""
struct OutflowBC <: BoundaryCondition end

"""
    PeriodicBC()

되풀이되는 경계: 한 면으로 나간 유체가 마주 보는 면으로 들어온다. 마주 보는 두 면에 함께 준다. 상자 유동 (`FlowSimulation`)에서만 쓴다.
"""
struct PeriodicBC <: BoundaryCondition end

"""
    LiquidInflowBC(speed, window_lower, window_upper; follow_surface=false)

자유 수면 유동의 액체 유입. 경계 면 가운데 창 (두 모서리 `window_lower`, `window_upper`, m)으로 액체가
속도 `speed` (m/s, 영역 안쪽이 양수)로 들어온다. 경계 면 하나의 수직 속도는 `speed` × (창에 덮인 넓이 비율)이다.
그래서 유량은 칸 크기와 관계없이 speed × 창 넓이다. 창 밖은 벽이다. 들어오는 유체는 모두 액체다.
`follow_surface`가 참이면 창의 위쪽 끝이 경계 옆의 수면을 따라 움직인다 (`follow_inflow_surface!`). 유량은 처음 값 그대로다.
"""
mutable struct LiquidInflowBC <: BoundaryCondition
    speed::Float64
    const window_lower::NTuple{3, Float64}
    window_upper::NTuple{3, Float64}
    const follow_surface::Bool
end

LiquidInflowBC(speed, window_lower, window_upper; follow_surface::Bool=false) =
    LiquidInflowBC(speed, window_lower, window_upper, follow_surface)

"""
    OpenBC(liquid_level=-Inf)

자유 수면 유동의 열린 경계: 면의 압력을 대기 상태로 정하고 유체가 자유롭게 드나든다.

    p_b(z) = ρ_g |g| (z_top − z) + (ρ_l − ρ_g) |g| max(z_level − z, 0)

z는 중력 반대 방향 좌표, z_top은 영역의 위쪽 끝이다. `liquid_level` z_level (m)은 바깥 액체의 수면 높이다.
기본값은 바깥에 액체가 없는 경우 (물이 허공으로 떨어짐)다. 거꾸로 들어오는 유체는 z_level 아래에서 액체, 위에서 기체다.
"""
struct OpenBC <: BoundaryCondition
    liquid_level::Float64
end

OpenBC() = OpenBC(-Inf)

"""
    DomainBoundaries(lower, upper)

여섯 경계 면의 조건. `lower[a]`는 a 방향 아래 면 (x_a = origin), `upper[a]`는 위 면이다.
"""
struct DomainBoundaries
    lower::NTuple{3, BoundaryCondition}
    upper::NTuple{3, BoundaryCondition}
end

"""
    closed_box_boundaries(; lid_axis=0, lid_velocity=(0, 0, 0)) -> DomainBoundaries

모든 면이 점착 벽인 상자. `lid_axis`가 1~3이면 그 방향 위 면이 `lid_velocity`로 움직인다 (뚜껑 공동).
"""
function closed_box_boundaries(; lid_axis::Integer=0, lid_velocity=(0.0, 0.0, 0.0))
    wall = VelocityBC((0.0, 0.0, 0.0))
    lower = (wall, wall, wall)
    upper_list = BoundaryCondition[wall, wall, wall]
    if lid_axis != 0
        upper_list[lid_axis] = VelocityBC(Tuple(Float64.(lid_velocity)))
    end
    return DomainBoundaries(lower, Tuple(upper_list))
end

# 되풀이되는 축의 목록. 마주 보는 두 면이 모두 `PeriodicBC`여야 한다.
function periodic_axes(boundaries::DomainBoundaries)
    axes = Int[]
    for axis in 1:3
        sides = (boundaries.lower[axis] isa PeriodicBC, boundaries.upper[axis] isa PeriodicBC)
        if sides[1] != sides[2]
            throw(ArgumentError("a periodic boundary needs both sides of axis $(axis)"))
        elseif sides[1]
            push!(axes, axis)
        end
    end
    return axes
end

"""
    check_single_layers(grid, boundaries)

칸이 하나뿐인 방향은 두 끝이 모두 미끄럼 벽 (대칭면)이어야 한다. 그러면 그 방향으로 흐름이 변하지 않는 2D 문제다.
"""
function check_single_layers(grid::StaggeredGrid, boundaries::DomainBoundaries)
    for axis in 1:3
        if grid.dims[axis] == 1 && !(boundaries.lower[axis] isa SlipBC && boundaries.upper[axis] isa SlipBC)
            throw(ArgumentError("a grid with one cell along axis $(axis) needs slip boundaries on both sides of that axis"))
        end
    end
    return nothing
end

"""
    wrap_layers!(field, grid, axis) -> field

되풀이되는 축의 양 끝 층 (번호 1과 N+2)에 반대쪽 안쪽 층 (N+1과 2)을 옮긴다. 면 값이면 N+2는 면 2와 같은 면이다.
"""
wrap_layers!(field, grid::StaggeredGrid, axis::Integer) = wrap_layers!(field, grid.dims, axis)

function wrap_layers!(field, dims::NTuple{3, Int}, axis::Integer)
    count = dims[axis]
    selectdim(field, axis, 1) .= selectdim(field, axis, count + 1)
    selectdim(field, axis, count + 2) .= selectdim(field, axis, 2)
    return field
end

# 경계 면 번호 (속도 성분 a의 면 번호)와 안쪽 칸, 유령 칸 번호.
boundary_face_index(grid::StaggeredGrid, axis::Integer, side::Symbol) = side == :lower ? 2 : grid.dims[axis] + 2
ghost_cell_index(grid::StaggeredGrid, axis::Integer, side::Symbol) = side == :lower ? 1 : grid.dims[axis] + 2
adjacent_cell_index(grid::StaggeredGrid, axis::Integer, side::Symbol) = side == :lower ? 2 : grid.dims[axis] + 1

# 축 a의 번호를 `index`로 바꾼 칸 번호.
function replace_index(cell::CartesianIndex{3}, axis::Integer, index::Integer)
    return CartesianIndex(axis == 1 ? index : cell[1], axis == 2 ? index : cell[2], axis == 3 ? index : cell[3])
end

# 축 a에 수직인 면 하나 위의 모든 (유령 포함) 번호.
function boundary_plane(grid::StaggeredGrid, axis::Integer)
    first = axis == 1 ? (1:1) : (1:grid.dims[1] + 2)
    second = axis == 2 ? (1:1) : (1:grid.dims[2] + 2)
    third = axis == 3 ? (1:1) : (1:grid.dims[3] + 2)
    return CartesianIndices((first, second, third))
end

"""
    apply_velocity_bc!(u, grid, boundaries, t) -> u

여섯 경계 면에 속도 조건을 적용하고 유출 면의 질량 보존을 맞춘다.
"""
function apply_velocity_bc!(u::AbstractArray{Float64, 4}, grid::StaggeredGrid, boundaries::DomainBoundaries, t::Real)
    for axis in 1:3
        apply_side!(u, grid, boundaries.lower[axis], axis, :lower, t)
        apply_side!(u, grid, boundaries.upper[axis], axis, :upper, t)
    end
    correct_outflow_mass!(u, grid, boundaries)
    return u
end

# 되풀이되는 축은 두 면을 한 번에 옮기므로 아래 면에서만 한다.
function apply_side!(u, grid::StaggeredGrid, condition::PeriodicBC, axis::Integer, side::Symbol, t::Real)
    return side == :lower ? wrap_layers!(u, grid, axis) : u
end

apply_tangential_side!(u, grid::StaggeredGrid, condition::PeriodicBC, axis::Integer, side::Symbol, t::Real) = apply_side!(u, grid, condition, axis, side, t)

# z 대칭면에서 격자와 크기가 꼭 맞는 배열만 평면 단위로 처리한다.
function can_use_slip_plane(u, grid, condition, axis)
    return false
end

function can_use_slip_plane(u::Array{Float64, 4}, grid, condition::SlipBC, axis)
    if axis != 3
        return false
    end
    return size(u) == (array_size(grid)..., 3)
end

function apply_side!(u, grid::StaggeredGrid, condition::BoundaryCondition, axis::Integer, side::Symbol, t::Real)
    face_index = boundary_face_index(grid, axis, side)
    if can_use_slip_plane(u, grid, condition, axis)
        # 아래쪽은 경계 면과 바깥 유령 면의 수직 속도를 함께 채운다.
        first_plane = side == :lower ? 1 : face_index
        fill!(view(u, :, :, first_plane:face_index, 3), 0.0)
        return apply_tangential_side!(u, grid, condition, axis, side, t)
    end
    # 수직 성분이 바깥 유령 면에 필요하다: 아래 경계에서는 번호 1의 면.
    outer_face_index = side == :lower ? 1 : grid.dims[axis] + 2
    for plane_cell in boundary_plane(grid, axis)
        # 수직 성분 (d = axis)
        face = replace_index(plane_cell, axis, face_index)
        set_normal_component!(u, grid, condition, face, axis, side, t)
        if side == :lower
            # 아래 바깥 면 (번호 1)은 계산에 쓰이지 않지만 경계값으로 채워 둔다.
            u[replace_index(plane_cell, axis, outer_face_index), axis] = u[face, axis]
        end
    end
    return apply_tangential_side!(u, grid, condition, axis, side, t)
end

# 접선 성분 (d ≠ axis)의 유령 칸 값만 채운다. 수직 성분과 유출 유량은 바꾸지 않는다.
function apply_tangential_side!(u, grid::StaggeredGrid, condition::BoundaryCondition, axis::Integer, side::Symbol, t::Real)
    ghost_index = ghost_cell_index(grid, axis, side)
    inner_index = adjacent_cell_index(grid, axis, side)
    if can_use_slip_plane(u, grid, condition, axis)
        # 두 접선 성분은 모서리까지 xy 평면을 그대로 복사한다.
        places = LinearIndices(u)
        plane_size = size(u, 1) * size(u, 2)
        for component in 1:2
            ghost = places[1, 1, ghost_index, component]
            inner = places[1, 1, inner_index, component]
            copyto!(u, ghost, u, inner, plane_size)
        end
        return u
    end
    boundary_coordinate = side == :lower ? grid.origin[axis] : domain_upper(grid)[axis]
    for plane_cell in boundary_plane(grid, axis)
        ghost = replace_index(plane_cell, axis, ghost_index)
        inner = replace_index(plane_cell, axis, inner_index)
        for d in 1:3
            if d == axis
                continue
            end
            u[ghost, d] = tangential_ghost_value(u, grid, condition, inner, d, axis, boundary_coordinate, t)
        end
    end
    return u
end

"""
    apply_tangential_bc!(u, grid, boundaries, t) -> u

여섯 경계 면의 접선 속도 조건만 다시 맞춘다. 압력 투영은 안쪽 속도를 바꾸므로 투영 뒤에 부른다.
부르지 않으면 벽의 점성력이 투영 앞의 유령 칸 값을 쓰고, 정상 해가 시간 간격에 따라 달라진다.
"""
function apply_tangential_bc!(u::AbstractArray{Float64, 4}, grid::StaggeredGrid, boundaries::DomainBoundaries, t::Real)
    for axis in 1:3
        apply_tangential_side!(u, grid, boundaries.lower[axis], axis, :lower, t)
        apply_tangential_side!(u, grid, boundaries.upper[axis], axis, :upper, t)
    end
    return u
end

function set_normal_component!(u, grid, condition::VelocityBC, face, axis, side, t)
    position = face_center(grid, face, axis)
    u[face, axis] = condition.velocity(position, t)[axis]
    return nothing
end

function set_normal_component!(u, grid, condition::SlipBC, face, axis, side, t)
    u[face, axis] = 0.0
    return nothing
end

function set_normal_component!(u, grid, condition::OutflowBC, face, axis, side, t)
    # ∂u_n/∂n = 0: 경계 면 값 = 안쪽 바로 옆 면 값.
    inner_face = face - (side == :lower ? -1 : 1) * unit_offset(axis)
    u[face, axis] = u[inner_face, axis]
    return nothing
end

# 액체 유입: 창에 덮인 넓이만큼의 수직 속도, 접선 속도 0.
function set_normal_component!(u, grid, condition::LiquidInflowBC, face, axis, side, t)
    direction = side == :lower ? 1.0 : -1.0
    u[face, axis] = direction * condition.speed * window_share(condition, face_center(grid, face, axis), axis, grid.h)
    return nothing
end

# 열린 경계의 수직 속도는 압력 투영이 정한다. 여기서는 바꾸지 않는다.
set_normal_component!(u, grid, condition::OpenBC, face, axis, side, t) = nothing

# 경계 면 하나 (가운데 `position`, 폭 h)가 유입 창에 덮인 넓이 비율.
function window_share(condition::LiquidInflowBC, position, axis::Integer, h::Float64)
    share = 1.0
    for d in 1:3
        if d == axis
            continue
        end
        overlap = min(position[d] + h / 2, condition.window_upper[d]) - max(position[d] - h / 2, condition.window_lower[d])
        share *= clamp(overlap / h, 0.0, 1.0)
    end
    return share
end

function tangential_ghost_value(u, grid, condition::VelocityBC, inner, d, axis, boundary_coordinate, t)
    position = face_center(grid, inner, d)
    on_boundary = (axis == 1 ? boundary_coordinate : position[1],
                   axis == 2 ? boundary_coordinate : position[2],
                   axis == 3 ? boundary_coordinate : position[3])
    boundary_velocity = condition.velocity(on_boundary, t)
    boundary_value = boundary_velocity[d]
    if boundary_velocity[axis] != 0
        return 2 * boundary_value - u[inner, d]
    end
    second = replace_index(inner, axis, inner[axis] == 2 ? 3 : inner[axis] - 1)
    return (8 * boundary_value - 6 * u[inner, d] + u[second, d]) / 3
end

tangential_ghost_value(u, grid, condition::SlipBC, inner, d, axis, boundary_coordinate, t) = u[inner, d]
tangential_ghost_value(u, grid, condition::OutflowBC, inner, d, axis, boundary_coordinate, t) = u[inner, d]
tangential_ghost_value(u, grid, condition::LiquidInflowBC, inner, d, axis, boundary_coordinate, t) = -u[inner, d]
tangential_ghost_value(u, grid, condition::OpenBC, inner, d, axis, boundary_coordinate, t) = u[inner, d]

"""
    boundary_net_outflow(u, grid; only_outflow=nothing, boundaries=nothing) -> Float64

경계 면 전체의 바깥 방향 부피 유량 Σ u_n A (m³/s).
"""
function boundary_net_outflow(u, grid::StaggeredGrid)
    area = grid.h^2
    total = 0.0
    for axis in 1:3
        for side in (:lower, :upper)
            face_index = boundary_face_index(grid, axis, side)
            sign = side == :lower ? -1.0 : 1.0
            for cell in boundary_face_cells(grid, axis, face_index)
                total += sign * u[cell, axis] * area
            end
        end
    end
    return total
end

# 축 a의 면 번호 `face_index` 위, 안쪽 칸에 닿는 면들.
function boundary_face_cells(grid::StaggeredGrid, axis::Integer, face_index::Integer)
    first = axis == 1 ? (face_index:face_index) : (2:grid.dims[1] + 1)
    second = axis == 2 ? (face_index:face_index) : (2:grid.dims[2] + 1)
    third = axis == 3 ? (face_index:face_index) : (2:grid.dims[3] + 1)
    return CartesianIndices((first, second, third))
end

"""
    correct_outflow_mass!(u, grid, boundaries)

유출 면이 있으면 유출 면 수직 속도에 같은 값 δ를 더해 Σ u_n A = 0으로 만든다:
δ = −(Σ u_n A) / A_out.
"""
function correct_outflow_mass!(u, grid::StaggeredGrid, boundaries::DomainBoundaries)
    outflow_area = 0.0
    for axis in 1:3
        for side in (:lower, :upper)
            condition = side == :lower ? boundaries.lower[axis] : boundaries.upper[axis]
            if condition isa OutflowBC
                other = [grid.dims[1], grid.dims[2], grid.dims[3]]
                other[axis] = 1
                outflow_area += prod(other) * grid.h^2
            end
        end
    end
    if outflow_area == 0
        return u
    end
    imbalance = boundary_net_outflow(u, grid)
    for axis in 1:3
        for side in (:lower, :upper)
            condition = side == :lower ? boundaries.lower[axis] : boundaries.upper[axis]
            condition isa OutflowBC || continue
            sign = side == :lower ? -1.0 : 1.0
            face_index = boundary_face_index(grid, axis, side)
            for cell in boundary_face_cells(grid, axis, face_index)
                u[cell, axis] -= sign * imbalance / outflow_area
            end
        end
    end
    return u
end
