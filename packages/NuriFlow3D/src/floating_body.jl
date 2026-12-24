# 떠 있는 강체: 물이 몸을 밀고 몸이 물을 민다 (양방향 연성).
#   M dV_c/dt = M g − ∮ p n dA,   I dω/dt + ω × I ω = −∮ (x − x_c) × p n dA
# 면 유량 속도는 U = A u + s V, V = V_c + ω × (x − x_c)다. A는 열린 비율, s는 이 몸이 덮은 비율이다.
# 압력과 몸 속도를 한 방정식에서 함께 푼다. 그래서 물보다 훨씬 가벼운 몸도 안정하다.

const BODY_SAMPLES = 64
const FREE_DIRECTIONS = ("x", "y", "z", "rx", "ry", "rz")
const FILL_LAYERS = 3

"""
    BodyContactError(message)

떠 있는 몸이 영역 경계에 닿았다. 충돌은 풀지 않으므로 해석을 멈춘다.
"""
struct BodyContactError <: Exception
    message::String
end

Base.showerror(io::IO, problem::BodyContactError) = print(io, problem.message)

"""
    PlacedShape(shape, reference, position, rotation)

처음 자세의 도형을 강체 운동으로 옮긴 도형: φ(x) = φ₀(c₀ + Rᵀ (x − c)).
`reference` c₀는 처음 무게 중심, `position` c는 지금 무게 중심 (m), `rotation` R은 회전 행렬 (열 우선 9개)이다.
"""
struct PlacedShape{S <: Shape} <: Shape
    shape::S
    reference::NTuple{3, Float64}
    position::NTuple{3, Float64}
    rotation::NTuple{9, Float64}
end

function NuriGeometry.signed_distance(placed::PlacedShape, x)
    relative = ntuple(a -> x[a] - placed.position[a], 3)
    turn = placed.rotation
    local_point = ntuple(3) do a
        placed.reference[a] + turn[3 * a - 2] * relative[1] + turn[3 * a - 1] * relative[2] + turn[3 * a] * relative[3]
    end
    return signed_distance(placed.shape, local_point)
end

# 처음 상자의 여덟 모서리를 옮겨 감싼 상자.
function NuriGeometry.bounding_box(placed::PlacedShape)
    inner = bounding_box(placed.shape)
    turn = placed.rotation
    lo = [Inf, Inf, Inf]
    hi = [-Inf, -Inf, -Inf]
    for corner in CartesianIndices((1:2, 1:2, 1:2))
        arm = ntuple(a -> (corner[a] == 1 ? inner.lo[a] : inner.hi[a]) - placed.reference[a], 3)
        for a in 1:3
            value = placed.position[a] + turn[a] * arm[1] + turn[a + 3] * arm[2] + turn[a + 6] * arm[3]
            lo[a] = min(lo[a], value)
            hi[a] = max(hi[a], value)
        end
    end
    return BoundingBox(Tuple(lo), Tuple(hi))
end

"""
    solid_properties(shape; samples=64) -> (volume, center, unit_inertia)

도형의 부피 (m³), 도심 (m), 밀도 1로 잰 도심 둘레 관성 모멘트 (m⁵, 3 × 3 행렬).
상자의 가장 긴 변을 `samples`개로 나눈 칸마다 표면을 평면으로 보고 부피 비율을 잰다.
"""
function solid_properties(shape::Shape; samples::Integer=BODY_SAMPLES)
    box = bounding_box(shape)
    extent = box_extent(box)
    spacing = maximum(extent) / samples
    counts = ntuple(a -> max(1, ceil(Int, extent[a] / spacing - 1e-9)), 3)
    start = ntuple(a -> 0.5 * (box.lo[a] + box.hi[a]) - 0.5 * counts[a] * spacing, 3)
    volume = 0.0
    first_moment = zeros(3)
    second_moment = zeros(3, 3)
    for index in CartesianIndices(counts)
        point = ntuple(a -> start[a] + (index[a] - 0.5) * spacing, 3)
        share = solid_cell_share(shape, point, spacing)
        if share == 0.0
            continue
        end
        volume += share
        for a in 1:3
            first_moment[a] += share * point[a]
            second_moment[a, a] += share * spacing^2 / 12
            for b in 1:3
                second_moment[a, b] += share * point[a] * point[b]
            end
        end
    end
    if volume == 0.0
        throw(ArgumentError("the floating body has no volume"))
    end
    center = first_moment ./ volume
    central = second_moment .- volume .* (center * center')
    inertia = tr(central) * Matrix(1.0I, 3, 3) - central
    return (volume * spacing^3, Tuple(center), inertia .* spacing^3)
end

# 칸 (중심 point, 한 변 spacing) 가운데 도형이 차지한 부피 비율.
function solid_cell_share(shape::Shape, point, spacing::Float64)
    distance = signed_distance(shape, point)
    if distance >= spacing
        return 0.0
    elseif distance <= -spacing
        return 1.0
    end
    normal = distance_gradient(shape, point, spacing / 100)
    if normal == (0.0, 0.0, 0.0)
        return distance < 0 ? 1.0 : 0.0
    end
    return plane_volume(normal, (normal[1] + normal[2] + normal[3]) / 2 - distance / spacing)
end

# 몸 표면이 지나는 칸을 2 × 2 × 2로 나눠 더 정확히 잰 비율 (모서리와 꼭짓점).
function refined_cell_share(shape::Shape, point, spacing::Float64)
    distance = signed_distance(shape, point)
    if distance >= spacing
        return 0.0
    elseif distance <= -spacing
        return 1.0
    end
    total = 0.0
    for part in CartesianIndices((1:2, 1:2, 1:2))
        total += solid_cell_share(shape, ntuple(a -> point[a] + (part[a] - 1.5) * spacing / 2, 3), spacing / 2)
    end
    return total / 8
end

"""
    FloatingBody(shape; density=nothing, mass=nothing, center_of_mass=nothing, inertia=nothing,
                 free=("x", "y", "z", "rx", "ry", "rz"), pivot=nothing, velocity=(0, 0, 0), angular_velocity=(0, 0, 0))

물에 떠 있는 강체. `density` (kg/m³, 속이 찬 균일한 몸의 평균 밀도)와 `mass` (kg) 가운데 하나를 준다.
`center_of_mass` (m)의 기본값은 도심이다. `inertia` (kg m², 무게 중심 둘레 3 × 3)의 기본값은 질량이 고르게 퍼진 몸의 값이다.
`free`는 움직일 수 있는 방향이다: 이동 x, y, z와 `pivot`을 지나는 공간 축 둘레 회전 rx, ry, rz.
`pivot` (m)은 몸에 붙은 축의 처음 자리다. 기본값은 무게 중심이다. 축을 주면 이동 방향은 이 축이 움직이는 방향이다.

면마다 `solid_share` s와 정지한 몸만 잰 열린 비율 `fixed_share`를, 칸마다 이 몸 바깥의 부피 비율 `open_volume` θ를 둔다.
`pending_liquid`와 `initial_liquid`는 몸에 잘린 칸의 물 부피를 맞추는 데 쓴다 (`settle_liquid!`).
"""
mutable struct FloatingBody
    shape::Shape
    volume::Float64
    mass::Float64
    inertia::Matrix{Float64}
    reference::NTuple{3, Float64}
    free::NTuple{6, Bool}
    lever::NTuple{3, Float64}
    position::NTuple{3, Float64}
    rotation::Matrix{Float64}
    velocity::NTuple{3, Float64}
    angular_velocity::NTuple{3, Float64}
    force::NTuple{3, Float64}
    moment::NTuple{3, Float64}
    solid_share::Array{Float64, 4}
    fixed_share::Array{Float64, 4}
    region::CartesianIndices{3, NTuple{3, UnitRange{Int}}}
    coupling_cells::Vector{CartesianIndex{3}}
    coupling::Vector{NTuple{6, Float64}}
    inverse_mass::Matrix{Float64}
    open_volume::Array{Float64, 3}
    pending_liquid::Array{Float64, 3}
    initial_liquid::Float64
end

function FloatingBody(shape::Shape; density=nothing, mass=nothing, center_of_mass=nothing, inertia=nothing,
                      free=FREE_DIRECTIONS, pivot=nothing, velocity=(0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, 0.0))
    if (density === nothing) == (mass === nothing)
        throw(ArgumentError("a floating body needs exactly one of density or mass"))
    end
    for name in free
        if !in(name, FREE_DIRECTIONS)
            throw(ArgumentError("unknown free direction $(repr(name)); available: $(join(FREE_DIRECTIONS, ", "))"))
        end
    end
    volume, centroid, unit_inertia = solid_properties(shape)
    total_mass = mass === nothing ? Float64(density) * volume : Float64(mass)
    if total_mass <= 0
        throw(ArgumentError("floating body mass must be positive, got $(total_mass)"))
    end
    center = center_of_mass === nothing ? centroid : Tuple(Float64.(center_of_mass))
    if inertia === nothing
        # 평행축 정리: 무게 중심이 도심에서 벗어난 만큼 더한다.
        shift = collect(center .- centroid)
        body_inertia = total_mass / volume * unit_inertia + total_mass * (sum(abs2, shift) * Matrix(1.0I, 3, 3) - shift * shift')
    else
        body_inertia = Matrix{Float64}(inertia)
    end
    if !isposdef(Symmetric(body_inertia))
        throw(ArgumentError("floating body inertia must be symmetric positive definite"))
    end
    lever = pivot === nothing ? (0.0, 0.0, 0.0) : center .- Tuple(Float64.(pivot))
    start_velocity = Tuple(Float64.(velocity)) .+ cross_product(Tuple(Float64.(angular_velocity)), lever)
    empty_region = CartesianIndices((1:0, 1:0, 1:0))
    no_field = zeros(0, 0, 0, 0)
    return FloatingBody(shape, volume, total_mass, body_inertia, center, Tuple(name in free for name in FREE_DIRECTIONS),
                        lever, center, Matrix(1.0I, 3, 3), start_velocity, Tuple(Float64.(angular_velocity)),
                        (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), no_field, no_field, empty_region, CartesianIndex{3}[],
                        NTuple{6, Float64}[], zeros(6, 6), zeros(0, 0, 0), zeros(0, 0, 0), 0.0)
end

# 지금 자세에서 축부터 무게 중심까지의 벡터 (m).
current_lever(body::FloatingBody) = Tuple(body.rotation * collect(body.lever))

current_shape(body::FloatingBody) = PlacedShape(body.shape, body.reference, body.position, Tuple(body.rotation))

cross_product(a, b) = (a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1])

"""
    body_displacement(body::FloatingBody) -> NTuple{3, Float64}

무게 중심이 처음 자리에서 움직인 거리 (m).
"""
body_displacement(body::FloatingBody) = body.position .- body.reference

"""
    rotation_vector_deg(body) -> NTuple{3, Float64}

처음 자세에서 돈 각도를 회전축 × 각도 (도)로 나타낸 값. 한 축으로만 돌면 그 성분이 회전각이다.
"""
function rotation_vector_deg(body::FloatingBody)
    turn = body.rotation
    skew = (turn[3, 2] - turn[2, 3], turn[1, 3] - turn[3, 1], turn[2, 1] - turn[1, 2])
    sine = 0.5 * sqrt(skew[1]^2 + skew[2]^2 + skew[3]^2)
    angle = atan(sine, 0.5 * (tr(turn) - 1))
    if sine < 1e-12
        return (0.0, 0.0, 0.0)
    end
    return ntuple(a -> rad2deg(angle) * skew[a] / (2 * sine), 3)
end

# 면 중심에서 몸 속도의 d 성분: V_d + (ω × r)_d.
function body_face_velocity(body::FloatingBody, position, d::Integer)
    arm = position .- body.position
    return body.velocity[d] + cross_product(body.angular_velocity, arm)[d]
end

# 면이 받는 단위 힘 (d 방향)의 일반화 힘: (e_d, r × e_d).
function face_direction(body::FloatingBody, position, d::Integer)
    arm = position .- body.position
    unit = (d == 1 ? 1.0 : 0.0, d == 2 ? 1.0 : 0.0, d == 3 ? 1.0 : 0.0)
    turning = cross_product(arm, unit)
    return (unit[1], unit[2], unit[3], turning[1], turning[2], turning[3])
end

"""
    attach_floating_body!(coefficients, floating, grid)

해석을 시작할 때 몸의 배열을 만들고 처음 자리의 넓이 비율을 잰다. `coefficients`는 정지한 몸만 잰 값이다.
"""
function attach_floating_body!(coefficients::BodyCoefficients, floating::FloatingBody, grid::StaggeredGrid)
    floating.solid_share = vector_field(grid)
    floating.fixed_share = copy(coefficients.fluid_fraction)
    floating.open_volume = ones(array_size(grid))
    floating.pending_liquid = scalar_field(grid)
    return measure_floating_body!(coefficients, floating, grid)
end

"""
    measure_floating_body!(coefficients, floating, grid)

지금 자리에서 몸 근처의 넓이 비율을 다시 잰다.

- s: 면을 가운데 둔 한 칸 크기의 정육면체에서 몸이 차지한 부피 비율. 영역 경계 면은 0이다.
  Σ s h³이 몸 부피와 같으므로 부력이 몸 위치와 관계없이 아르키메데스 원리와 맞는다. 정지한 몸처럼 면의 넓이로 재면
  평평한 바닥이 면을 지날 때 s가 0에서 1로 뛰어 부력이 칸 높이 단위로 변했다 (뜬 상자의 잠긴 깊이 오차 4%).
- A = max(0, A_정지 − s): 열린 비율. V: 면 중심의 몸 속도.
- 칸마다 K = Σ_d [(s N)(I + e_d) − (s N)(I)], N = (e_d, r × e_d). 몸 속까지 잠긴 칸은 K = 0이다.
"""
function measure_floating_body!(coefficients::BodyCoefficients, floating::FloatingBody, grid::StaggeredGrid)
    share = floating.solid_share
    for cell in floating.region
        floating.open_volume[cell] = 1.0
        for d in 1:3
            share[cell, d] = 0.0
            coefficients.fluid_fraction[cell, d] = floating.fixed_share[cell, d]
            coefficients.body_velocity[cell, d] = 0.0
        end
    end
    shape = current_shape(floating)
    check_wall_distance(floating, bounding_box(shape), grid)
    floating.region = body_region(grid, shape, 2 * grid.h)
    h = grid.h
    threaded_slabs(floating.region) do cell
        floating.open_volume[cell] = 1 - refined_cell_share(shape, cell_center(grid, cell), h)
        for d in 1:3
            if cell[d] <= 2 || cell[d] >= grid.dims[d] + 2
                continue
            end
            position = face_center(grid, cell, d)
            covered = refined_cell_share(shape, position, h)
            if covered == 0.0
                continue
            end
            share[cell, d] = covered > 1 - SMALLEST_OPEN_SHARE ? 1.0 : covered
            coefficients.fluid_fraction[cell, d] = max(0.0, floating.fixed_share[cell, d] - share[cell, d])
        end
    end
    measure_coupling!(floating, grid)
    return coefficients
end

# 움직일 수 있는 방향의 벽까지 한 칸이 남지 않으면 멈춘다. 충돌은 풀지 않는다.
function check_wall_distance(floating::FloatingBody, box::BoundingBox, grid::StaggeredGrid)
    upper = domain_upper(grid)
    turns = any(floating.free[4:6])
    for axis in 1:3
        if !turns && !floating.free[axis]
            continue
        end
        if box.lo[axis] < grid.origin[axis] + grid.h || box.hi[axis] > upper[axis] - grid.h
            place = round.(floating.position; sigdigits=4)
            throw(BodyContactError("the floating body reached the domain boundary normal to $("xyz"[axis]) at position $(place) m; " *
                                   "contact is not supported, use a larger domain or lock that direction with `free`"))
        end
    end
    return nothing
end

function measure_coupling!(floating::FloatingBody, grid::StaggeredGrid)
    empty!(floating.coupling_cells)
    empty!(floating.coupling)
    share = floating.solid_share
    small = 1e-12 * max(1.0, maximum(box_extent(bounding_box(floating.shape))))
    for cell in intersect(floating.region, interior_cells(grid))
        total = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        for d in 1:3
            next = cell + unit_offset(d)
            if share[next, d] != 0
                total = total .+ share[next, d] .* face_direction(floating, face_center(grid, next, d), d)
            end
            if share[cell, d] != 0
                total = total .- share[cell, d] .* face_direction(floating, face_center(grid, cell, d), d)
            end
        end
        if maximum(abs, total) > small
            push!(floating.coupling_cells, cell)
            push!(floating.coupling, total)
        end
    end
    floating.inverse_mass = free_inverse_mass(floating)
    return floating
end

# 지금 자세의 질량 행렬 M (질량 3개와 관성 모멘트 R I₀ Rᵀ)에서 움직일 수 있는 방향만 푼 역행렬 J (Jᵀ M J)⁻¹ Jᵀ.
# J는 축의 이동 속도와 각속도를 무게 중심의 속도와 각속도로 바꾼다: V_c = V_축 + ω × r, r = `current_lever`.
# 축이 무게 중심이면 막은 방향의 행과 열이 0인 역행렬이다.
function free_inverse_mass(floating::FloatingBody)
    mass_matrix = zeros(6, 6)
    for a in 1:3
        mass_matrix[a, a] = floating.mass
    end
    mass_matrix[4:6, 4:6] = floating.rotation * floating.inertia * floating.rotation'
    directions = findall(collect(floating.free))
    if isempty(directions)
        return zeros(6, 6)
    end
    motion = Matrix(1.0I, 6, 6)
    lever = current_lever(floating)
    for a in 1:3
        unit = (a == 1 ? 1.0 : 0.0, a == 2 ? 1.0 : 0.0, a == 3 ? 1.0 : 0.0)
        motion[1:3, 3 + a] .= cross_product(unit, lever)
    end
    free_motion = motion[:, directions]
    return free_motion * inv(free_motion' * mass_matrix * free_motion) * free_motion'
end

"""
    RigidCoupling(floating, scale)

압력 행렬에 더하는 6계수 항: (A φ)(I) += `scale` K(I)·M⁻¹ w, w = −Σ_I K(I) φ(I).
몸 속도가 압력 때문에 바뀌는 양을 발산 식에 넣은 것이다. `scale` = h³ ρ_g (φ = Δt p/ρ_g일 때).
A가 음의 준정부호이고 이 항도 −`scale` wᵀ M⁻¹ w ≤ 0이라 켤레 기울기법을 그대로 쓴다.
"""
struct RigidCoupling
    floating::FloatingBody
    scale::Float64
end

add_coupling!(result, coupling::Nothing, field) = result

function add_coupling!(result, coupling::RigidCoupling, field)
    floating = coupling.floating
    change = coupling.scale .* (floating.inverse_mass * coupling_sum(floating, field))
    for (cell, weight) in zip(floating.coupling_cells, floating.coupling)
        result[cell] += sum(weight[n] * change[n] for n in 1:6)
    end
    return result
end

# w = Σ_면 s N (φ(I) − φ(I − e_d)) = −Σ_칸 K φ. 압력 힘은 −h² w다 (φ가 압력일 때).
function coupling_sum(floating::FloatingBody, field)
    total = zeros(6)
    for (cell, weight) in zip(floating.coupling_cells, floating.coupling)
        for n in 1:6
            total[n] -= weight[n] * field[cell]
        end
    end
    return total
end

"""
    combine_body_velocity!(u, coefficients, floating, grid)

유체 속도 u를 면 유량 속도 U = A u + s V로 바꾼다.
"""
function combine_body_velocity!(u, coefficients::BodyCoefficients, floating::FloatingBody, grid::StaggeredGrid)
    threaded_slabs(floating.region) do cell
        for d in 1:3
            solid = floating.solid_share[cell, d]
            if solid > 0
                velocity = body_face_velocity(floating, face_center(grid, cell, d), d)
                coefficients.body_velocity[cell, d] = velocity
                u[cell, d] = coefficients.fluid_fraction[cell, d] * u[cell, d] + solid * velocity
            end
        end
    end
    return u
end

"""
    separate_body_velocity!(u, coefficients, floating, grid)

면 유량 속도 U에서 유체 속도 u = (U − s V)/A를 꺼낸다. 다 덮인 면 (A = 0)은 옆의 열린 면 평균을 몸 안쪽으로
`FILL_LAYERS`층 채운다. 몸 속도로 채우면 몸이 물 쪽으로 움직일 때 벽을 따라가는 물이 몸에 끌려간다.
"""
function separate_body_velocity!(u, coefficients::BodyCoefficients, floating::FloatingBody, grid::StaggeredGrid)
    known = falses(size(floating.solid_share))
    for cell in floating.region
        for d in 1:3
            solid = floating.solid_share[cell, d]
            open_share = coefficients.fluid_fraction[cell, d]
            known[cell, d] = open_share > 0
            if solid > 0 && open_share > 0
                u[cell, d] = (u[cell, d] - solid * coefficients.body_velocity[cell, d]) / open_share
            end
        end
    end
    for d in 1:3
        fill_covered!(view(u, :, :, :, d), view(known, :, :, :, d), cell -> floating.solid_share[cell, d] > 0, floating.region)
    end
    return u
end

"""
    fill_covered!(field, known, covered, region)

`covered` 칸의 모르는 값을 여섯 이웃 가운데 아는 값의 평균으로 채운다. 한 번에 한 층씩 `FILL_LAYERS`번 한다.
"""
function fill_covered!(field, known, covered, region)
    pending = Tuple{CartesianIndex{3}, Float64}[]
    for layer in 1:FILL_LAYERS
        empty!(pending)
        for cell in region
            if known[cell] || !covered(cell)
                continue
            end
            total = 0.0
            count = 0
            for axis in 1:3
                for side in (-1, 1)
                    neighbor = replace_index(cell, axis, cell[axis] + side)
                    if checkbounds(Bool, known, neighbor) && known[neighbor]
                        total += field[neighbor]
                        count += 1
                    end
                end
            end
            if count > 0
                push!(pending, (cell, total / count))
            end
        end
        for (cell, value) in pending
            field[cell] = value
            known[cell] = true
        end
    end
    return field
end

# 칸 여섯 면이 모두 몸에 덮였는지.
function is_covered_cell(coefficients::BodyCoefficients, cell::CartesianIndex{3})
    for d in 1:3
        if coefficients.fluid_fraction[cell, d] > 0 || coefficients.fluid_fraction[cell + unit_offset(d), d] > 0
            return false
        end
    end
    return true
end

# 몸 안 칸의 부피 비율을 바깥 유체 값으로 채운다.
function fill_covered_fraction!(fraction, coefficients::BodyCoefficients, floating::FloatingBody, grid::StaggeredGrid)
    known = falses(size(fraction))
    region = intersect(floating.region, interior_cells(grid))
    for cell in region
        known[cell] = !is_covered_cell(coefficients, cell)
    end
    covered = cell -> maximum(floating.solid_share[cell, d] for d in 1:3) > 0
    fill_covered!(fraction, known, covered, region)
    return fill_scalar_ghosts!(fraction, grid)
end

"""
    advance_body!(floating, dt)

위치와 자세를 dt만큼 옮긴다: 축 p ← p + dt V_축, R ← exp(dt ω×) R, x_c = p + R r₀. 축이 없으면 p = x_c다. 속도는 간격의 가운데 값이다 (`velocity_lead`).
"""
function advance_body!(floating::FloatingBody, dt::Float64)
    omega = floating.angular_velocity
    lever = current_lever(floating)
    pivot_velocity = floating.velocity .- cross_product(omega, lever)
    pivot = floating.position .- lever .+ dt .* pivot_velocity
    rate = sqrt(omega[1]^2 + omega[2]^2 + omega[3]^2)
    if rate > 0
        axis = omega ./ rate
        for column in 1:3
            floating.rotation[:, column] .= rotate_about(Tuple(floating.rotation[:, column]), axis, rate * dt)
        end
        # 반올림 오차로 회전 행렬이 틀어지지 않게 가장 가까운 직교 행렬로 바꾼다.
        factors = svd(floating.rotation)
        floating.rotation = factors.U * factors.Vt
    end
    lever = current_lever(floating)
    floating.position = pivot .+ lever
    floating.velocity = pivot_velocity .+ cross_product(omega, lever)
    return floating
end

# 압력을 뺀 힘: 중력, 자이로 모멘트 −ω × I ω, 축 둘레로 도는 무게 중심의 구심 가속도 ω × (ω × r)에 드는 힘.
function push_body!(floating::FloatingBody, gravity, dt::Float64)
    world_inertia = floating.rotation * floating.inertia * floating.rotation'
    spin = Tuple(world_inertia * collect(floating.angular_velocity))
    turning = cross_product(spin, floating.angular_velocity)
    omega = floating.angular_velocity
    inward = cross_product(omega, cross_product(omega, current_lever(floating)))
    impulse = [(floating.mass .* (Tuple(gravity) .- inward))..., turning...] .* dt
    return kick_body!(floating, impulse)
end

function kick_body!(floating::FloatingBody, impulse)
    change = floating.inverse_mass * impulse
    floating.velocity = floating.velocity .+ (change[1], change[2], change[3])
    floating.angular_velocity = floating.angular_velocity .+ (change[4], change[5], change[6])
    return floating
end

# 몸 바깥 액체 부피를 칸 부피로 나눈 값: Σ θ f.
function outer_liquid_cells(fraction, floating::FloatingBody, grid::StaggeredGrid)
    total = 0.0
    for cell in interior_cells(grid)
        total += floating.open_volume[cell] * fraction[cell]
    end
    return total
end

# 수송 전: 칸의 실제 액체 θ f를 적어 둔다.
function start_liquid_account!(floating::FloatingBody, fraction, grid::StaggeredGrid)
    floating.pending_liquid .= 0.0
    for cell in intersect(floating.region, interior_cells(grid))
        floating.pending_liquid[cell] = floating.open_volume[cell] * fraction[cell]
    end
    return floating
end

# 한 방향 수송 뒤: 열린 넓이로 지난 액체만 더한다. 면 유량 U 가운데 몸이 옮긴 몫은 s V다.
function count_open_flux!(floating::FloatingBody, coefficients::BodyCoefficients, transport_u, volume_flux,
                          grid::StaggeredGrid, axis::Integer, dt::Float64)
    function open_flux(cell)
        flux = volume_flux[cell]
        solid = floating.solid_share[cell, axis]
        speed = transport_u[cell, axis]
        if solid == 0 || flux == 0
            return flux
        end
        carried = solid * coefficients.body_velocity[cell, axis]
        # 유량이 거의 0인 면에서는 액체 비율을 알 수 없다. 유량 전체에 액체 비율 flux/(U Δt/h)를 쓴다.
        share = clamp(flux / (speed * dt / grid.h), 0.0, 1.0)
        return flux - share * carried * dt / grid.h
    end
    for cell in intersect(floating.region, interior_cells(grid))
        floating.pending_liquid[cell] += open_flux(cell) - open_flux(cell + unit_offset(axis))
    end
    return floating
end

"""
    settle_liquid!(fraction, floating, grid, target)

몸에 잘린 수면 칸의 물 부피를 맞춘다. 수송은 칸 전체에 액체가 드나든다고 센다. 그래서 몸이 내려가면 잘린 칸의
몸 쪽 부분도 물을 담은 것으로 세고, 밀려난 물이 (둘레 × h/2 × 이동 거리)만큼 사라진다.

1. 칸마다 있어야 할 액체 (열린 넓이로 지난 양)와 지금 θ f의 차이를 구한다.
2. 수면 근처 칸이면 그 차이를 둘레 3 × 3 × 3칸의 수면 칸에 나눈다. 나누는 비율은 남은 자리 (θ (1 − f) 또는 θ f)다.
3. 나누지 못한 몫과 반올림 차이는 몸 근처 수면 칸 전체에 나눈다. 전체 부피 `target` (칸 수)이 그대로 남는다.
"""
function settle_liquid!(fraction, floating::FloatingBody, grid::StaggeredGrid, target::Float64)
    region = intersect(floating.region, interior_cells(grid))
    differences = Tuple{CartesianIndex{3}, Float64}[]
    for cell in region
        value = fraction[cell]
        if value > PURE_CELL_TOLERANCE && value < 1 - PURE_CELL_TOLERANCE
            difference = floating.pending_liquid[cell] - floating.open_volume[cell] * value
            if difference != 0
                push!(differences, (cell, difference))
            end
        end
    end
    one = CartesianIndex(1, 1, 1)
    for (cell, difference) in differences
        deposit_liquid!(fraction, floating, intersect(cell - one:cell + one, region), difference)
    end
    deposit_liquid!(fraction, floating, region, target - outer_liquid_cells(fraction, floating, grid))
    return fill_scalar_ghosts!(fraction, grid)
end

# `amount` (칸 부피 단위)를 `cells`의 수면 칸에 남은 자리만큼 비례해 나눈다. 비율은 0과 1을 넘지 않는다.
function deposit_liquid!(fraction, floating::FloatingBody, cells, amount::Float64)
    room(cell) = amount > 0 ? 1 - fraction[cell] : fraction[cell]
    is_surface(cell) = PURE_CELL_TOLERANCE < fraction[cell] < 1 - PURE_CELL_TOLERANCE
    capacity = 0.0
    for cell in cells
        if is_surface(cell)
            capacity += floating.open_volume[cell] * room(cell)
        end
    end
    if amount == 0 || capacity <= 0
        return fraction
    end
    ratio = min(1.0, abs(amount) / capacity)
    for cell in cells
        if is_surface(cell)
            fraction[cell] += sign(amount) * ratio * room(cell)
        end
    end
    return fraction
end
