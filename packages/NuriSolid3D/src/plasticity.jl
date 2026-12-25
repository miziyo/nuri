# 금속의 소성: von Mises 항복, 결합 흐름, 등방 경화. 큰 변형은 로그 변형률에서 같은 식을 쓴다.

"""
    YieldCurve(points)

항복 응력 σ_y와 누적 소성 변형률 p의 표. `points`는 (σ_y (Pa), p)의 목록이고, 첫 점은 p = 0이다. 점 사이는 직선으로 잇고, 마지막 점 뒤에서는 σ_y가 일정하다.
큰 변형에서는 진응력과 로그 소성 변형률로 읽는다. 점이 하나면 경화가 없다 (완전 소성).
"""
struct YieldCurve
    stresses_pa::Vector{Float64}
    plastic_strains::Vector{Float64}

    function YieldCurve(points)
        if isempty(points) || any(point -> length(point) != 2, points)
            throw(ArgumentError("a yield curve needs points [stress in Pa, plastic strain]"))
        end
        stresses_pa = [Float64(point[1]) for point in points]
        plastic_strains = [Float64(point[2]) for point in points]
        if plastic_strains[1] != 0
            throw(ArgumentError("the first point of a yield curve must have plastic strain 0, got $(plastic_strains[1])"))
        elseif any(<=(0), stresses_pa) || !all(isfinite, stresses_pa) || !all(isfinite, plastic_strains)
            throw(ArgumentError("yield stresses must be positive and finite"))
        elseif any(<=(0), diff(plastic_strains)) || any(<(0), diff(stresses_pa))
            throw(ArgumentError("plastic strain must increase and the yield stress must not decrease along the curve"))
        end
        return new(stresses_pa, plastic_strains)
    end
end

# 누적 소성 변형률 p에서 항복 응력 σ_y(p)와 기울기 dσ_y/dp.
function yield_stress(curve::YieldCurve, plastic_strain::Real)
    segment = searchsortedlast(curve.plastic_strains, plastic_strain)
    if segment == length(curve.stresses_pa)
        return curve.stresses_pa[end], 0.0
    end
    slope = (curve.stresses_pa[segment + 1] - curve.stresses_pa[segment]) / (curve.plastic_strains[segment + 1] - curve.plastic_strains[segment])
    return curve.stresses_pa[segment] + slope * (plastic_strain - curve.plastic_strains[segment]), slope
end

"""
    plastic_increment(curve, shear_modulus_pa, trial_stress_pa, plastic_strain) -> Float64

항복 조건 q − 3μ Δp = σ_y(p + Δp)의 해 Δp. q는 소성이 없다고 보고 구한 von Mises 응력이다. σ_y가 직선 조각이므로 조각을 차례로 보면 정확히 풀린다.
"""
function plastic_increment(curve::YieldCurve, shear_modulus_pa::Real, trial_stress_pa::Real, plastic_strain::Real)
    segment = searchsortedlast(curve.plastic_strains, plastic_strain)
    while true
        start = max(curve.plastic_strains[segment], plastic_strain)
        stress_pa, slope = yield_stress(curve, start)
        increment = (trial_stress_pa - stress_pa + slope * (start - plastic_strain)) / (3 * shear_modulus_pa + slope)
        if segment == length(curve.stresses_pa) || plastic_strain + increment <= curve.plastic_strains[segment + 1]
            return increment
        end
        segment += 1
    end
end

"""
    PlasticState

재료 점의 이력: 소성 변형률 텐서 (11, 22, 33, 23, 13, 12 성분)와 누적 소성 변형률 p.
"""
struct PlasticState
    strain::NTuple{6, Float64}
    accumulated::Float64
end

PlasticState() = PlasticState(ntuple(_ -> 0.0, 6), 0.0)

# Voigt 순서 (11, 22, 33, 23, 13, 12)
const VOIGT_PAIRS = ((1, 1), (2, 2), (3, 3), (2, 3), (1, 3), (1, 2))
const Tensor3 = NTuple{3, NTuple{3, Float64}}

tensor3(components::NTuple{6, Float64}) = ((components[1], components[6], components[5]), (components[6], components[2], components[4]), (components[5], components[4], components[3]))
tensor3(matrix::AbstractMatrix) = ntuple(i -> ntuple(j -> Float64(matrix[i, j]), 3), 3)
tensor_matrix(tensor::Tensor3) = [tensor[i][j] for i in 1:3, j in 1:3]
trace3(tensor::Tensor3) = tensor[1][1] + tensor[2][2] + tensor[3][3]
contract3(first::Tensor3, second::Tensor3) = first[1][1] * second[1][1] + first[1][2] * second[1][2] + first[1][3] * second[1][3] +
                                             first[2][1] * second[2][1] + first[2][2] * second[2][2] + first[2][3] * second[2][3] +
                                             first[3][1] * second[3][1] + first[3][2] * second[3][2] + first[3][3] * second[3][3]
combine3(f, first::Tensor3, second::Tensor3) = ntuple(i -> ntuple(j -> f(first[i][j], second[i][j]), Val(3)), Val(3))
scale_tensor(tensor::Tensor3, factor::Real) = ntuple(i -> ntuple(j -> factor * tensor[i][j], Val(3)), Val(3))
add_identity(tensor::Tensor3, value::Real) = ntuple(i -> ntuple(j -> tensor[i][j] + (i == j ? value : 0.0), Val(3)), Val(3))
deviator3(tensor::Tensor3) = add_identity(tensor, -trace3(tensor) / 3)

"""
    PlasticResponse

응력 T와, 변형률이 조금 변할 때의 응력의 변화를 정하는 값들:

    dT = K tr(dε) I + 2μ θ dev(dε) − 2μ θ̄ n (n : dε),   n = s / |s|.

탄성이면 θ = 1, θ̄ = 0이다.
"""
struct PlasticResponse
    stress_pa::Tensor3
    direction::Tensor3
    bulk_modulus_pa::Float64
    shear_modulus_pa::Float64
    deviator_factor::Float64
    direction_factor::Float64
end

function stress_change(response::PlasticResponse, strain::Tensor3)
    along = 2 * response.shear_modulus_pa * response.direction_factor * contract3(response.direction, strain)
    spread = 2 * response.shear_modulus_pa * response.deviator_factor
    changed = combine3((change, direction) -> spread * change - along * direction, deviator3(strain), response.direction)
    return add_identity(changed, response.bulk_modulus_pa * trace3(strain))
end

"""
    return_to_yield(material, curve, strain, state, mean_stress_pa=nothing; volume_ratio=1.0) -> (PlasticResponse, PlasticState)

변형률 ε (열 변형을 뺀 것)에서의 응력과 새 이력 (후진 오일러, 반지름 방향으로 되돌리기):

    s* = 2μ dev(ε − ε_p),  q* = √(3/2 s*:s*).
    q* ≤ σ_y(p)이면 탄성이다. 아니면 q* − 3μ Δp = σ_y(p + Δp),  s = (1 − 3μ Δp / q*) s*,  ε_p ← ε_p + (3/2) Δp s* / q*.

큰 변형에서 이 응력은 Kirchhoff 응력 τ = J σ (J = `volume_ratio`)이고 항복은 진응력 σ로 보므로, σ_y와 그 기울기에 J를 곱한다.
평균 응력은 K tr ε이다. `mean_stress_pa`를 주면 그 값을 쓰고, 접선에서 부피 항 (K)을 뺀다 (`plastic_element`가 따로 더한다).
"""
function return_to_yield(material::LinearElastic, curve::YieldCurve, strain::Tensor3, state::PlasticState, mean_stress_pa=nothing;
                         volume_ratio::Real=1.0)
    shear_modulus_pa = material.shear_modulus_pa
    bulk_modulus_pa = mean_stress_pa === nothing ? bulk_modulus(material) : 0.0
    old_strain = tensor3(state.strain)
    trial = scale_tensor(deviator3(combine3(-, strain, old_strain)), 2 * shear_modulus_pa)
    pressure_pa = mean_stress_pa === nothing ? bulk_modulus_pa * trace3(strain) : Float64(mean_stress_pa)
    trial_stress_pa = sqrt(1.5 * contract3(trial, trial))
    if trial_stress_pa <= volume_ratio * yield_stress(curve, state.accumulated)[1]
        return PlasticResponse(add_identity(trial, pressure_pa), scale_tensor(trial, 0.0), bulk_modulus_pa, shear_modulus_pa, 1.0, 0.0), state
    end
    increment = plastic_increment(curve, shear_modulus_pa / volume_ratio, trial_stress_pa / volume_ratio, state.accumulated)
    accumulated = state.accumulated + increment
    slope = volume_ratio * yield_stress(curve, accumulated)[2]
    kept = 1 - 3 * shear_modulus_pa * increment / trial_stress_pa
    direction = scale_tensor(trial, sqrt(1.5) / trial_stress_pa)
    new_strain = combine3((old, flow) -> old + 1.5 * increment / trial_stress_pa * flow, old_strain, trial)
    response = PlasticResponse(add_identity(scale_tensor(trial, kept), pressure_pa), direction, bulk_modulus_pa, shear_modulus_pa, kept,
                               1 / (1 + slope / (3 * shear_modulus_pa)) - (1 - kept))
    return response, PlasticState(map(pair -> new_strain[pair[1]][pair[2]], VOIGT_PAIRS), accumulated)
end

bulk_modulus(material::LinearElastic) = material.lame_lambda_pa + 2 * material.shear_modulus_pa / 3

# e(λ) = ln(λ) / 2의 첫째 나눗셈 차 e[a, b] = (e(a) − e(b)) / (a − b). a = b이면 1 / (2a)다.
function log_difference(a::Real, b::Real)
    ratio = (a - b) / b
    return ratio == 0 ? 1 / (2 * b) : log1p(ratio) / (2 * ratio * b)
end

# 둘째 나눗셈 차 e[a, b, c]. 세 값이 비슷하면 반올림 오차가 커지므로 e″(m) / 2 = −1 / (4 m²)의 전개를 쓴다.
function log_second_difference(a::Real, b::Real, c::Real)
    low, middle, high = minmax3(a, b, c)
    mean = (low + middle + high) / 3
    if high - low < 1e-3 * mean
        squares = (low - mean)^2 + (middle - mean)^2 + (high - mean)^2
        return -1 / (4 * mean^2) - squares / (16 * mean^4)
    end
    return (log_difference(high, middle) - log_difference(middle, low)) / (high - low)
end

function minmax3(a::Real, b::Real, c::Real)
    low, high = min(a, b, c), max(a, b, c)
    return low, max(min(a, b), min(max(a, b), c)), high
end

# 단위 변형률: Voigt 성분 J (전단은 공학 변형률)가 1인 텐서를 기저 `basis` (열이 축)로 본 것.
unit_strains(basis::Tensor3) = map(VOIGT_PAIRS) do (i, j)
    ntuple(a -> ntuple(b -> (basis[i][a] * basis[j][b] + basis[j][a] * basis[i][b]) / 2, Val(3)), Val(3))
end

multiply3(first::Tensor3, second::Tensor3)::Tensor3 =
    ntuple(i -> ntuple(j -> first[i][1] * second[1][j] + first[i][2] * second[2][j] + first[i][3] * second[3][j], Val(3)), Val(3))
function determinant_and_inverse(tensor::Tensor3)
    # 여인수 행렬. 다음과 그다음 번호를 돌려 쓰면 부호가 맞는다.
    cofactors = ntuple(i -> ntuple(j -> tensor[mod1(i + 1, 3)][mod1(j + 1, 3)] * tensor[mod1(i + 2, 3)][mod1(j + 2, 3)] -
                                        tensor[mod1(i + 1, 3)][mod1(j + 2, 3)] * tensor[mod1(i + 2, 3)][mod1(j + 1, 3)], Val(3)), Val(3))
    determinant = tensor[1][1] * cofactors[1][1] + tensor[1][2] * cofactors[1][2] + tensor[1][3] * cofactors[1][3]
    return determinant, scale_tensor(transpose3(cofactors), 1 / determinant)
end

transpose3(tensor::Tensor3)::Tensor3 = ntuple(i -> ntuple(j -> tensor[j][i], Val(3)), Val(3))

# 대각이 아닌 성분이 이 비율보다 작으면 대각 행렬로 본다. 야코비 방법은 2차로 수렴하므로 몇 바퀴면 된다.
const DIAGONAL_TOLERANCE = 1e-16
const JACOBI_SWEEPS = 12

"""
    symmetric_eigen(tensor) -> (values, basis)

대칭 3×3 텐서의 고윳값과 고유 벡터 (`basis`의 열). 야코비 회전으로 구한다. 배열을 만들지 않아서 적분점마다 부르기에 LAPACK보다 빠르다.
유한하지 않은 텐서면 고윳값이 NaN이다.
"""
function symmetric_eigen(tensor::Tensor3)
    basis = tensor3(IDENTITY3)
    for _ in 1:JACOBI_SWEEPS
        if max(abs(tensor[1][2]), abs(tensor[1][3]), abs(tensor[2][3])) <= DIAGONAL_TOLERANCE * max(abs(tensor[1][1]), abs(tensor[2][2]), abs(tensor[3][3]))
            break
        end
        for (p, q) in ((1, 2), (1, 3), (2, 3))
            if tensor[p][q] == 0
                continue
            end
            # tan 2θ = 2 a_pq / (a_qq − a_pp)의 작은 쪽 θ
            half = (tensor[q][q] - tensor[p][p]) / (2 * tensor[p][q])
            tangent = copysign(1.0, half) / (abs(half) + sqrt(half^2 + 1))
            cosine = 1 / sqrt(tangent^2 + 1)
            sine = tangent * cosine
            rotation::Tensor3 = ntuple(i -> ntuple(j -> i == j ? (i == p || i == q ? cosine : 1.0) : (i == p && j == q ? sine : (i == q && j == p ? -sine : 0.0)), Val(3)), Val(3))
            tensor = multiply3(transpose3(rotation), multiply3(tensor, rotation))
            basis = multiply3(basis, rotation)
        end
    end
    return (tensor[1][1], tensor[2][2], tensor[3][3]), basis
end

# 부피의 비 J = exp(p / K + 3 α ΔT). 소성 변형은 부피를 바꾸지 않는다. 평균 응력 p가 없으면 그 점의 변형률에서 얻는다.
function elastic_volume_ratio(material::LinearElastic, elastic_strain::Tensor3, thermal_strain::Real, mean_stress_pa)
    volume_strain = mean_stress_pa === nothing ? trace3(elastic_strain) : mean_stress_pa / bulk_modulus(material)
    return exp(volume_strain + 3 * thermal_strain)
end

const IDENTITY3 = [1.0 0.0 0.0; 0.0 1.0 0.0; 0.0 0.0 1.0]

"""
    plastic_stress(material, curve, H, nonlinear, thermal_strain, state, mean_stress_pa=nothing) -> (S, D, state)

변위 기울기 H에서 응력 (3×3), 접선 (6×6, Voigt), 새 이력. 열 변형률은 α ΔT다. `mean_stress_pa`는 `return_to_yield`의 것이다.

작은 변형: ε = sym(H)에 `return_to_yield`를 쓴다.
큰 변형 (Miehe, Apel, Lambrecht 2002의 로그 변형률 방법): C = FᵀF = Σ λ_a N_a ⊗ N_a, E_log = ln(C) / 2에 같은 식을 써서 응력 T를 얻고, 2차 Piola–Kirchhoff 응력으로 바꾼다.

    S = T : ∂E_log/∂E,   D = (∂E_log/∂E)ᵀ : dT/dE_log : ∂E_log/∂E + T : ∂²E_log/∂E²

N_a를 기저로 쓰면, e[…]이 ln(λ)/2의 나눗셈 차일 때 (∂E_log)_ab = 2 e[λ_a, λ_b] ∂E_ab이고, 둘째 항은 8 Σ_abc T_ab e[λ_a, λ_c, λ_b] ∂E_ac ∂E_cb다.
등방 재료에서 T의 주값은 Kirchhoff 응력 J σ의 주값과 같다. 항복은 진응력 σ로 본다 (CalculiX와 같다). J는 평균 응력에서 얻고 (`elastic_volume_ratio`),
J가 변해서 항복 응력이 변하는 항 (탄성 변형률만큼 작다)은 접선에서 뺀다.
"""
function plastic_stress(material::LinearElastic, curve::YieldCurve, displacement_grad::AbstractMatrix, nonlinear::Bool,
                        thermal_strain::Real, state::PlasticState, mean_stress_pa=nothing)
    tangent = zeros(6, 6)
    slope = tensor3(displacement_grad)
    if !nonlinear
        strain = combine3((a, b) -> (a + b) / 2, slope, transpose3(slope))
        response, state = return_to_yield(material, curve, add_identity(strain, -thermal_strain), state, mean_stress_pa)
        strains = unit_strains(tensor3(IDENTITY3))
        for column in 1:6
            change = stress_change(response, strains[column])
            for row in 1:6
                tangent[row, column] = contract3(strains[row], change)
            end
        end
        return tensor_matrix(response.stress_pa), tangent, state
    end
    deformation = add_identity(slope, 1.0)
    squares, basis = symmetric_eigen(multiply3(transpose3(deformation), deformation))
    if !all(>(0), squares)
        return fill(NaN, 3, 3), fill(NaN, 6, 6), state
    end
    logs = map(square -> log(square) / 2, squares)
    log_strain = add_identity(ntuple(i -> ntuple(j -> basis[i][1] * logs[1] * basis[j][1] + basis[i][2] * logs[2] * basis[j][2] + basis[i][3] * logs[3] * basis[j][3],
                                                 Val(3)), Val(3)), -thermal_strain)
    response, state = return_to_yield(material, curve, log_strain, state, mean_stress_pa;
                                      volume_ratio=elastic_volume_ratio(material, log_strain, thermal_strain, mean_stress_pa))
    rotated(tensor) = multiply3(transpose3(basis), multiply3(tensor, basis))
    stress = rotated(response.stress_pa)
    in_basis = PlasticResponse(stress, rotated(response.direction), response.bulk_modulus_pa, response.shear_modulus_pa, response.deviator_factor, response.direction_factor)
    differences = ntuple(a -> ntuple(b -> 2 * log_difference(squares[a], squares[b]), Val(3)), Val(3))
    strains = unit_strains(basis)
    log_changes = map(strain -> combine3(*, strain, differences), strains)
    # T_ab e[λ_a, λ_c, λ_b]
    curvature = ntuple(c -> ntuple(a -> ntuple(b -> 8 * stress[a][b] * log_second_difference(squares[a], squares[c], squares[b]), Val(3)), Val(3)), Val(3))
    for column in 1:6
        change = stress_change(in_basis, log_changes[column])
        for row in 1:6
            value = contract3(log_changes[row], change)
            for c in 1:3, a in 1:3, b in 1:3
                value += curvature[c][a][b] * strains[row][a][c] * strains[column][c][b]
            end
            tangent[row, column] = value
        end
    end
    components = map(change -> contract3(stress, change), log_changes)
    return tensor_matrix(tensor3(components)), tangent, state
end
