# 껍질의 단면: 층마다의 두께와 재료, 한쪽으로만 버티는 재료의 응력.

const LAYER_BEHAVIORS = (:elastic, :tension_only, :compression_only)
# 한쪽으로만 버티는 재료에 남기는 탄성 강성의 비율. 0이면 힘을 잃은 자리의 절점이 움직여도 버티는 것이 없다.
const RESIDUAL_STIFFNESS = 1e-6

"""
    ShellLayer(thickness_m, material; behavior=:elastic)

껍질의 층 하나. `behavior`는 `:elastic` (탄성), `:tension_only` (당길 때만 버팀, 얇은 막), `:compression_only` (밀 때만 버팀, 금 간 콘크리트)이다.
"""
struct ShellLayer
    thickness_m::Float64
    material::LinearElastic
    behavior::Symbol
end

function ShellLayer(thickness_m::Real, material::LinearElastic; behavior::Symbol=:elastic)
    if thickness_m <= 0
        throw(ArgumentError("shell thickness must be positive, got $(thickness_m) m"))
    end
    if behavior ∉ LAYER_BEHAVIORS
        throw(ArgumentError("shell behavior must be one of $(join(LAYER_BEHAVIORS, ", ")), got $(behavior)"))
    end
    return ShellLayer(Float64(thickness_m), material, behavior)
end

total_thickness(layers::Vector{ShellLayer}) = sum(layer.thickness_m for layer in layers)
is_nonlinear(layers::Vector{ShellLayer}) = any(layer -> layer.behavior != :elastic, layers)

"""
    layer_bounds(layers) -> Vector{(lower, upper)}

층마다 두께 방향 좌표 ζ의 범위. ζ = 1은 법선 쪽 면, ζ = −1은 반대쪽 면이다. 첫 층이 법선 쪽에 있다.
"""
function layer_bounds(layers::Vector{ShellLayer})
    total_m = total_thickness(layers)
    upper = 1.0
    return map(layers) do layer
        lower = upper - 2 * layer.thickness_m / total_m
        bounds = (lower, upper)
        upper = lower
        return bounds
    end
end

"""
    membrane_response(layer, strain) -> (stress, tangent)

면 안의 변형률 (ε₁₁, ε₂₂, γ₁₂)에 대한 응력 (σ₁₁, σ₂₂, σ₁₂)과 접선 D = ∂σ/∂ε. 두께 방향 응력은 0이다.

- 탄성: σ = E / (1 − ν²) [ε₁₁ + ν ε₂₂, ν ε₁₁ + ε₂₂, (1 − ν)/2 γ₁₂].
- 당길 때만 버팀: 주변형률 e₁ ≥ e₂로 세 상태를 가른다. 에너지가 볼록하므로 답이 하나다.
  - 팽팽함 (e₂ + ν e₁ > 0): 탄성과 같다.
  - 주름 (e₂ + ν e₁ ≤ 0 < e₁): σ₁ = E e₁, σ₂ = 0.
  - 처짐 (e₁ ≤ 0): σ = 0.
- 밀 때만 버팀: 변형률과 응력의 부호를 바꿔 같은 식을 쓴다.
"""
function membrane_response(layer::ShellLayer, strain)
    stress, tangent = membrane_state(layer, Tuple(strain)...)
    return collect(stress), [tangent[row][column] for row in 1:3, column in 1:3]
end

# 응력과 접선의 행을 짝으로 돌려준다. 적분점마다 부르므로 배열을 만들지 않는다.
function membrane_state(layer::ShellLayer, strain_x::Float64, strain_y::Float64, shear::Float64)
    E, nu = layer.material.youngs_modulus_pa, layer.material.poisson_ratio
    factor = E / (1 - nu^2)
    elastic = ((factor, factor * nu, 0.0), (factor * nu, factor, 0.0), (0.0, 0.0, factor * (1 - nu) / 2))
    elastic_stress = (factor * (strain_x + nu * strain_y), factor * (nu * strain_x + strain_y), factor * (1 - nu) / 2 * shear)
    # 아직 변형하지 않았으면 어느 쪽으로도 버틴다고 본다 (뉴턴 방법의 첫 걸음).
    if layer.behavior == :elastic || (strain_x == 0 && strain_y == 0 && shear == 0)
        return elastic_stress, elastic
    end
    sign = layer.behavior == :tension_only ? 1.0 : -1.0
    mean, half_difference, half_shear = sign * (strain_x + strain_y) / 2, sign * (strain_x - strain_y) / 2, sign * shear / 2
    radius = hypot(half_difference, half_shear)
    first_strain, second_strain = mean + radius, mean - radius
    if second_strain + nu * first_strain > 0
        return elastic_stress, elastic
    end
    residual_stress, residual = scale3(elastic_stress, RESIDUAL_STIFFNESS), scale3.(elastic, RESIDUAL_STIFFNESS)
    if first_strain <= 0
        return residual_stress, residual
    end
    # 주름: 첫 주축 n = (c, s)의 방향으로만 당긴다. σ = E e₁ n⊗n이고 e₁과 n이 함께 바뀐다.
    double_angle = atan(half_shear, half_difference)
    c, s = cos(double_angle / 2), sin(double_angle / 2)
    share = 1 - RESIDUAL_STIFFNESS
    stress_pa = share * E * first_strain
    along = (c^2, s^2, c * s)
    # 축이 도는 몫: σ₁ / (2 (e₁ − e₂))이 주축에서 본 전단 강성이다.
    across = (-2 * c * s, 2 * c * s, c^2 - s^2)
    turning_pa = stress_pa / (2 * (first_strain - second_strain))
    rows = ntuple(k -> add3(residual[k], add3(scale3(along, share * E * along[k]), scale3(across, turning_pa * across[k]))), 3)
    return add3(residual_stress, scale3(along, sign * stress_pa)), rows
end
