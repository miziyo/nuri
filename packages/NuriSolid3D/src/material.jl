# 등방 선형 탄성 재료와 St. Venant–Kirchhoff 응력이다.
# 작은 변형에서는 Hooke 법칙, 큰 변형에서는 같은 상수로 Green–Lagrange 변형률과 2차 Piola–Kirchhoff 응력을 잇는다.

"""
    LinearElastic(youngs_modulus_pa, poisson_ratio; density_kg_m3=0.0, thermal_expansion_1_K=0.0)

등방 선형 탄성 재료. Lamé 상수는

    λ = E ν / ((1 + ν)(1 − 2ν)),   μ = E / (2(1 + ν))

이다. 큰 변형 해석에서는 같은 상수로 St. Venant–Kirchhoff 모델 S = λ tr(E) I + 2 μ E를 쓴다
(회전은 크고 변형률은 작은 경우에 맞는다).

`thermal_expansion_1_K`는 선팽창 계수 α다. 온도가 ΔT만큼 오르면 응력 없이 α ΔT I만큼 늘어난다 (`thermal_pressure`).
"""
struct LinearElastic
    youngs_modulus_pa::Float64
    poisson_ratio::Float64
    density_kg_m3::Float64
    lame_lambda_pa::Float64
    shear_modulus_pa::Float64
    thermal_expansion_1_K::Float64
end

function LinearElastic(youngs_modulus_pa::Real, poisson_ratio::Real; density_kg_m3::Real=0.0, thermal_expansion_1_K::Real=0.0)
    if youngs_modulus_pa <= 0
        throw(ArgumentError("Young's modulus must be positive, got $(youngs_modulus_pa)"))
    end
    if isnan(poisson_ratio) || poisson_ratio <= -1 || poisson_ratio >= 0.5
        throw(ArgumentError("Poisson ratio must be in (-1, 0.5), got $(poisson_ratio)"))
    end
    if density_kg_m3 < 0
        throw(ArgumentError("density must be nonnegative, got $(density_kg_m3)"))
    end
    if !isfinite(thermal_expansion_1_K)
        throw(ArgumentError("thermal expansion must be finite, got $(thermal_expansion_1_K)"))
    end
    E = Float64(youngs_modulus_pa)
    nu = Float64(poisson_ratio)
    lame_lambda = E * nu / ((1 + nu) * (1 - 2 * nu))
    shear_modulus = E / (2 * (1 + nu))
    return LinearElastic(E, nu, Float64(density_kg_m3), lame_lambda, shear_modulus, Float64(thermal_expansion_1_K))
end

"""
    thermal_pressure(material, temperature_rise_K) -> Float64

온도가 ΔT만큼 오를 때 늘어나지 못하게 막으면 생기는 압력 (Pa):

    p_T = (3λ + 2μ) α ΔT = E α ΔT / (1 − 2ν).

응력은 σ = λ tr(ε) I + 2μ ε − p_T I다.
"""
thermal_pressure(material::LinearElastic, temperature_rise_K::Real) =
    (3 * material.lame_lambda_pa + 2 * material.shear_modulus_pa) * material.thermal_expansion_1_K * temperature_rise_K

"""
    second_piola_stress(material, strain) -> Matrix{Float64}

S = λ tr(E) I + 2 μ E (Pa). `strain`은 3×3 대칭 변형률 (선형 해석에서는 ε, 큰 변형에서는 Green–Lagrange E).
"""
function second_piola_stress(material::LinearElastic, strain::AbstractMatrix)
    trace_strain = strain[1, 1] + strain[2, 2] + strain[3, 3]
    stress = 2 * material.shear_modulus_pa .* strain
    for i in 1:3
        stress[i, i] += material.lame_lambda_pa * trace_strain
    end
    return stress
end

# 온도가 만든 압력 p_T (`thermal_pressure`)를 뺀 응력 S − p_T I.
function second_piola_stress(material::LinearElastic, strain::AbstractMatrix, thermal_pressure_pa::Real)
    stress = second_piola_stress(material, strain)
    for i in 1:3
        stress[i, i] -= thermal_pressure_pa
    end
    return stress
end

"""
    von_mises_stress(stress) -> Float64

σ_vm = √(3/2 s:s), s = σ − (tr σ / 3) I (Pa).
응력이 복소수면 흔들리는 응력 Re(σ e^{iθ})의 한 주기 최대 σ_vm = √(3/4 (Σ|s_ij|² + |Σ s_ij²|))이다.
"""
function von_mises_stress(stress::AbstractMatrix{<:Complex})
    deviator = stress - sum(diag(stress)) / 3 * I
    return sqrt(0.75 * (sum(abs2, deviator) + abs(sum(value -> value^2, deviator))))
end

function von_mises_stress(stress::AbstractMatrix)
    mean_stress = (stress[1, 1] + stress[2, 2] + stress[3, 3]) / 3
    sum_squares = 0.0
    for j in 1:3
        for i in 1:3
            deviator = stress[i, j] - (i == j ? mean_stress : 0.0)
            sum_squares += deviator^2
        end
    end
    return sqrt(1.5 * sum_squares)
end
