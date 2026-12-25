# 절점 9개의 굽은 껍질 요소 (MITC9, Bucalem–Bathe 1993). 절점마다 이동 셋과 회전 셋의 자유도가 있다.
#
# 자리와 변위 (ζ는 두께 방향 좌표, V_i는 절점의 단위 법선, h_i는 2차 형상 함수):
#     x = Σ h_i (x_i + ζ t/2 V_i),   u = Σ h_i (u_i + ζ t/2 θ_i × V_i)
# 얇은 껍질에서 요소가 가짜로 뻣뻣해지지 않도록 (잠김), 공변 변형률을 정한 점에서만 재고 그 사이를 잇는다.

const SHELL_NODES = 9
const SHELL_DOFS = SHELL_NODES * NODE_DOFS
const SHEAR_CORRECTION = 5 / 6
# 법선 둘레의 회전은 껍질 이론에 없다. 면의 회전 ½ n·(∇×u)를 따라가게 이 비율의 전단 강성으로 묶는다.
const DRILLING_STIFFNESS = 1e-3
# 절점의 차례: 꼭짓점 넷 (반시계), 변의 가운데 넷, 가운데
const SHELL_NODE_PLACES = ((-1, -1), (1, -1), (1, 1), (-1, 1), (0, -1), (1, 0), (0, 1), (-1, 0), (0, 0))

"""
    ShellElement

껍질 요소. `nodes`는 아홉 절점, `part`는 `ShellPart`의 번호, `normals`는 절점마다의 단위 법선이다.
"""
struct ShellElement
    nodes::NTuple{9, Int}
    part::Int
    normals::NTuple{9, Point3}
end

shell_dofs(shell::ShellElement) = [NODE_DOFS * (node - 1) + dof for node in shell.nodes for dof in 1:NODE_DOFS]

# 1차원 2차 함수 (자리 −1, 0, 1)의 값과 기울기
quadratic_value(place, x) = place == 0 ? 1 - x^2 : x * (x + place) / 2
quadratic_slope(place, x) = place == 0 ? -2 * x : x + place / 2

# (r, s)에서 아홉 형상 함수의 값과 r, s 기울기
function shell_shape(r::Real, s::Real)
    values = [quadratic_value(a, r) * quadratic_value(b, s) for (a, b) in SHELL_NODE_PLACES]
    slopes_r = [quadratic_slope(a, r) * quadratic_value(b, s) for (a, b) in SHELL_NODE_PLACES]
    slopes_s = [quadratic_value(a, r) * quadratic_slope(b, s) for (a, b) in SHELL_NODE_PLACES]
    return (values=values, slopes_r=slopes_r, slopes_s=slopes_s)
end

const TWO_POINTS = (-1 / sqrt(3), 1 / sqrt(3))
const THREE_POINTS = (-sqrt(3 / 5), 0.0, sqrt(3 / 5))
const THREE_WEIGHTS = (5 / 9, 8 / 9, 5 / 9)

# 공변 변형률을 재는 점: rr과 rt는 r로 2점, s로 3점. ss와 st는 그 반대. rs는 2 × 2점.
const TIES_R = [(r, s) for r in TWO_POINTS for s in THREE_POINTS]
const TIES_S = [(r, s) for r in THREE_POINTS for s in TWO_POINTS]
const TIES_RS = [(r, s) for r in TWO_POINTS for s in TWO_POINTS]
const TIE_SHAPES = map(ties -> [shell_shape(r, s) for (r, s) in ties], (r=TIES_R, s=TIES_S, rs=TIES_RS))

# 점들을 지나는 Lagrange 다항식의 값
lagrange_values(places, x) = [prod(((x - other) / (place - other) for other in places if other != place); init=1.0) for place in places]

function tie_weights(r::Real, s::Real)
    two_r, two_s = lagrange_values(TWO_POINTS, r), lagrange_values(TWO_POINTS, s)
    three_r, three_s = lagrange_values(THREE_POINTS, r), lagrange_values(THREE_POINTS, s)
    return (r=[a * b for a in two_r for b in three_s], s=[a * b for a in three_r for b in two_s], rs=[a * b for a in two_r for b in two_s])
end

# (r, s)마다 미리 셈한 형상 함수와 잇는 비율
struct ShellPoint
    weight::Float64
    shape::@NamedTuple{values::Vector{Float64}, slopes_r::Vector{Float64}, slopes_s::Vector{Float64}}
    ties::@NamedTuple{r::Vector{Float64}, s::Vector{Float64}, rs::Vector{Float64}}
end

ShellPoint(r::Real, s::Real, weight::Real=0.0) = ShellPoint(weight, shell_shape(r, s), tie_weights(r, s))
const SHELL_POINTS = [ShellPoint(r, s, a * b) for (r, a) in zip(THREE_POINTS, THREE_WEIGHTS) for (s, b) in zip(THREE_POINTS, THREE_WEIGHTS)]

# 공변 기저 g_r, g_s, g_ζ
function covariant_base(places, shell::ShellElement, thickness_m::Real, shape, zeta::Real)
    g_r = g_s = g_t = (0.0, 0.0, 0.0)
    for i in 1:SHELL_NODES
        lever = scale3(shell.normals[i], thickness_m / 2)
        place = add3(places[i], scale3(lever, zeta))
        g_r = add3(g_r, scale3(place, shape.slopes_r[i]))
        g_s = add3(g_s, scale3(place, shape.slopes_s[i]))
        g_t = add3(g_t, scale3(lever, shape.values[i]))
    end
    return g_r, g_s, g_t
end

# 행 `row`에 `factor` g·∂u/∂a를 더한다. `slopes`는 ∂h_i/∂a, `arm`은 회전의 팔의 길이다: ∂u/∂a = Σ slopes_i u_i + arm_i θ_i × V_i.
function add_strain_row!(matrix, row::Integer, factor::Real, g::Point3, slopes, arms, normals, moves::Bool)
    for i in 1:SHELL_NODES
        first_dof = NODE_DOFS * (i - 1)
        turning = cross3(normals[i], g)
        for k in 1:3
            if moves
                matrix[row, first_dof + k] += factor * slopes[i] * g[k]
            end
            matrix[row, first_dof + 3 + k] += factor * arms[i] * turning[k]
        end
    end
    return matrix
end

"""
    shell_strain_matrix!(strain, covariant, places, shell, thickness_m, point, zeta) -> (volume, axes)

(r, s, ζ)에서 변형률 (ε₁₁, ε₂₂, γ₁₂, γ₂₃, γ₁₃) = `strain` u_e의 5×54 행렬을 채운다. 축 1, 2는 면 안, 3은 면의 법선이다 (`axes`의 열).

1. 공변 변형률 ε_ij = ½ (g_i·∂u/∂j + g_j·∂u/∂i)를 정한 점에서 재고 (r, s)로 잇는다.
2. 반변 기저 gⁱ로 축에 옮긴다: ε_ab = Σ ε_ij (gⁱ·e_a)(gʲ·e_b).
"""
function shell_strain_matrix!(strain::Matrix{Float64}, covariant::Matrix{Float64}, places, shell::ShellElement, thickness_m::Real,
                              point::ShellPoint, zeta::Real)
    fill!(covariant, 0.0)
    half_m = thickness_m / 2
    normals = shell.normals
    # 행: rr, ss, rs, sζ, rζ (텐서 성분)
    for (rows, shapes, weights) in (((1, 5), TIE_SHAPES.r, point.ties.r), ((2, 4), TIE_SHAPES.s, point.ties.s))
        for (shape, weight) in zip(shapes, weights)
            g_r, g_s, g_t = covariant_base(places, shell, thickness_m, shape, zeta)
            along, slopes = rows[1] == 1 ? (g_r, shape.slopes_r) : (g_s, shape.slopes_s)
            add_strain_row!(covariant, rows[1], weight, along, slopes, zeta * half_m .* slopes, normals, true)
            add_strain_row!(covariant, rows[2], weight / 2, g_t, slopes, zeta * half_m .* slopes, normals, true)
            add_strain_row!(covariant, rows[2], weight / 2, along, slopes, half_m .* shape.values, normals, false)
        end
    end
    for (shape, weight) in zip(TIE_SHAPES.rs, point.ties.rs)
        g_r, g_s, _ = covariant_base(places, shell, thickness_m, shape, zeta)
        add_strain_row!(covariant, 3, weight / 2, g_r, shape.slopes_s, zeta * half_m .* shape.slopes_s, normals, true)
        add_strain_row!(covariant, 3, weight / 2, g_s, shape.slopes_r, zeta * half_m .* shape.slopes_r, normals, true)
    end
    g_r, g_s, g_t = covariant_base(places, shell, thickness_m, point.shape, zeta)
    normal = cross3(g_r, g_s)
    volume = dot3(normal, g_t)
    e_3 = scale3(normal, 1 / norm3(normal))
    e_1 = scale3(g_r, 1 / norm3(g_r))
    e_2 = cross3(e_3, e_1)
    axes = (e_1, e_2, e_3)
    dual = (scale3(cross3(g_s, g_t), 1 / volume), scale3(cross3(g_t, g_r), 1 / volume), scale3(normal, 1 / volume))
    c = [dot3(dual[i], axes[a]) for i in 1:3, a in 1:3]
    turn = zeros(5, 5)
    for (row, (a, b)) in enumerate(((1, 1), (2, 2), (1, 2), (2, 3), (1, 3)))
        scale = a == b ? 1.0 : 2.0
        for (column, (i, j)) in enumerate(((1, 1), (2, 2), (1, 2), (2, 3), (1, 3)))
            turn[row, column] = scale * (i == j ? c[i, a] * c[i, b] : c[i, a] * c[j, b] + c[j, a] * c[i, b])
        end
    end
    mul!(strain, turn, covariant)
    return volume, axes
end

# 두께 방향의 적분점: 탄성 층은 2점, 한쪽으로만 버티는 층은 6점 (버티는 높이가 층 안에서 끝날 수 있다).
const LAYER_RULES = Dict(false => (collect(TWO_POINTS), [1.0, 1.0]),
                         true => ([-0.932469514203152, -0.661209386466265, -0.238619186083197, 0.238619186083197, 0.661209386466265, 0.932469514203152],
                                  [0.171324492379170, 0.360761573048139, 0.467913934572691, 0.467913934572691, 0.360761573048139, 0.171324492379170]))

"""
    ShellSample

요소 안의 적분점 하나: 층의 번호, 부피 (적분의 무게를 곱한 값, m³), 변형률 행렬 B (5×54). 작은 변형이므로 푸는 동안 바뀌지 않는다.
"""
struct ShellSample
    layer::Int
    volume_m3::Float64
    strain::Matrix{Float64}
end

function shell_samples(places, shell::ShellElement, layers::Vector{ShellLayer})
    thickness_m = total_thickness(layers)
    covariant = zeros(5, SHELL_DOFS)
    samples = ShellSample[]
    for point in SHELL_POINTS, (index, (lower, upper)) in enumerate(layer_bounds(layers))
        for (place, weight) in zip(LAYER_RULES[layers[index].behavior != :elastic]...)
            strain = zeros(5, SHELL_DOFS)
            volume, _ = shell_strain_matrix!(strain, covariant, places, shell, thickness_m, point, (lower + upper) / 2 + place * (upper - lower) / 2)
            push!(samples, ShellSample(index, volume * point.weight * weight * (upper - lower) / 2, strain))
        end
    end
    return samples
end

"""
    shell_response(samples, drilling, layers, u) -> (stiffness, forces)

변위 `u` (54)에서 요소의 접선 강성 K = ∫ Bᵀ D B dV와 안쪽 힘 f = ∫ Bᵀ σ dV. 탄성이면 f = K u다. `drilling`은 `drilling_stiffness`의 값이다.
"""
function shell_response(samples::Vector{ShellSample}, drilling::Matrix{Float64}, layers::Vector{ShellLayer}, u::AbstractVector)
    stiffness, forces = copy(drilling), drilling * u
    values, stress = zeros(5), zeros(5)
    stressed, tangent = zeros(5, SHELL_DOFS), zeros(5, 5)
    for sample in samples
        rows = sample_stress!(stress, values, sample, layers, u)
        for row in 1:3, column in 1:3
            tangent[row, column] = rows[row][column]
        end
        tangent[4, 4] = tangent[5, 5] = SHEAR_CORRECTION * layers[sample.layer].material.shear_modulus_pa
        mul!(stressed, tangent, sample.strain)
        mul!(stiffness, transpose(sample.strain), stressed, sample.volume_m3, 1.0)
        mul!(forces, transpose(sample.strain), stress, sample.volume_m3, 1.0)
    end
    return stiffness, forces
end

function shell_forces(samples::Vector{ShellSample}, drilling::Matrix{Float64}, layers::Vector{ShellLayer}, u::AbstractVector)
    forces = drilling * u
    values, stress = zeros(5), zeros(5)
    for sample in samples
        sample_stress!(stress, values, sample, layers, u)
        mul!(forces, transpose(sample.strain), stress, sample.volume_m3, 1.0)
    end
    return forces
end

# 적분점의 응력을 `stress`에 채우고, 면 안의 접선 (행 셋)을 돌려준다. `values`는 변형률을 놓을 자리다.
function sample_stress!(stress::Vector{Float64}, values::Vector{Float64}, sample::ShellSample, layers::Vector{ShellLayer}, u::AbstractVector)
    layer = layers[sample.layer]
    mul!(values, sample.strain, u)
    in_plane, rows = membrane_state(layer, values[1], values[2], values[3])
    shear_pa = SHEAR_CORRECTION * layer.material.shear_modulus_pa
    stress .= (in_plane..., shear_pa * values[4], shear_pa * values[5])
    return rows
end

# 법선 둘레의 회전을 면의 회전에 묶는다: 에너지 ½ ∫ c G t (θ·n − ½ n·(∇×u))² dA
function drilling_stiffness(places, shell::ShellElement, layers::Vector{ShellLayer})
    membrane_n_m = DRILLING_STIFFNESS * sum(layer.material.shear_modulus_pa * layer.thickness_m for layer in layers)
    stiffness = zeros(SHELL_DOFS, SHELL_DOFS)
    row = zeros(SHELL_DOFS)
    for point in SHELL_POINTS
        g_r, g_s, _ = covariant_base(places, shell, 1.0, point.shape, 0.0)
        normal = cross3(g_r, g_s)
        area = norm3(normal)
        n = scale3(normal, 1 / area)
        dual_r, dual_s = scale3(cross3(g_s, n), 1 / area), scale3(cross3(n, g_r), 1 / area)
        for i in 1:SHELL_NODES
            slope = add3(scale3(dual_r, point.shape.slopes_r[i]), scale3(dual_s, point.shape.slopes_s[i]))
            turning = cross3(n, slope)
            for k in 1:3
                row[NODE_DOFS * (i - 1) + k] = -turning[k] / 2
                row[NODE_DOFS * (i - 1) + 3 + k] = point.shape.values[i] * n[k]
            end
        end
        mul!(stiffness, row, transpose(row), membrane_n_m * area * point.weight, 1.0)
    end
    return stiffness
end

"""
    shell_surface_load(places, shell, load_at) -> Vector{Float64} (54)

면에 고르게 준 힘 (N/m²)의 절점 힘 f_i = ∫ h_i p dA. `load_at(n)`은 단위 법선 n에서의 힘이다.
"""
function shell_surface_load(places, shell::ShellElement, load_at)
    forces = zeros(SHELL_DOFS)
    for point in SHELL_POINTS
        g_r, g_s, _ = covariant_base(places, shell, 1.0, point.shape, 0.0)
        normal = cross3(g_r, g_s)
        area = norm3(normal)
        load = load_at(scale3(normal, 1 / area))
        for i in 1:SHELL_NODES, k in 1:3
            forces[NODE_DOFS * (i - 1) + k] += point.shape.values[i] * load[k] * area * point.weight
        end
    end
    return forces
end

shell_area(places, shell::ShellElement) = sum(point -> begin
    g_r, g_s, _ = covariant_base(places, shell, 1.0, point.shape, 0.0)
    return norm3(cross3(g_r, g_s)) * point.weight
end, SHELL_POINTS)

"""
    shell_stress(places, shell, layers, layer_number, zeta, point, u) -> Matrix (3×3)

(r, s, ζ)의 응력 텐서 (전체 좌표). 가로 전단 응력은 두께에서 고른 값이다 (실제로는 가운데가 1.5배이고 겉면은 0이다). 그래서 겉면에서는 0으로 둔다.
"""
function shell_stress(places, shell::ShellElement, layers::Vector{ShellLayer}, layer_number::Integer, zeta::Real, point::ShellPoint, u::AbstractVector)
    strain, covariant = zeros(5, SHELL_DOFS), zeros(5, SHELL_DOFS)
    _, axes = shell_strain_matrix!(strain, covariant, places, shell, total_thickness(layers), point, zeta)
    values = strain * u
    layer = layers[layer_number]
    stress, _ = membrane_response(layer, values[1:3])
    shear_pa = abs(zeta) > 1 - 1e-9 ? 0.0 : SHEAR_CORRECTION * layer.material.shear_modulus_pa
    local_stress = [stress[1] stress[3] shear_pa*values[5]; stress[3] stress[2] shear_pa*values[4]; shear_pa*values[5] shear_pa*values[4] 0.0]
    turn = [axes[a][k] for k in 1:3, a in 1:3]
    return turn * local_stress * transpose(turn)
end
