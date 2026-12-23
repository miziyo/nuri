# 충돌 해석에 쓰는 금속의 탄소성 재료다.

"""
    PowerLawPlastic(; density_kg_m3, youngs_modulus_Pa, poisson_ratio, yield_stress_Pa, ...)

거듭제곱 경화와 변형률 속도 효과가 있는 탄소성 재료 (Johnson-Cook 식에서 온도 항을 뺀 것)다.

σ_y = (A + B ε_pⁿ) (1 + C ln(max(ε̇, ε̇₀) / ε̇₀))

# 인자
- `density_kg_m3`, `youngs_modulus_Pa`, `poisson_ratio`: 밀도, 영률, 푸아송 비.
- `yield_stress_Pa`: A.
- `hardening_coefficient_Pa`, `hardening_exponent`: B (기본 0), n (기본 1).
- `rate_coefficient`, `reference_strain_rate_per_s`: C (기본 0, 속도 효과 없음), ε̇₀ (기본 1).
- `failure_strain`: 이 소성 변형률에서 요소를 지운다. 0이면 (기본) 깨지지 않는다.
"""
struct PowerLawPlastic
    density_kg_m3::Float64
    youngs_modulus_Pa::Float64
    poisson_ratio::Float64
    yield_stress_Pa::Float64
    hardening_coefficient_Pa::Float64
    hardening_exponent::Float64
    rate_coefficient::Float64
    reference_strain_rate_per_s::Float64
    failure_strain::Float64
end

function PowerLawPlastic(; density_kg_m3, youngs_modulus_Pa, poisson_ratio, yield_stress_Pa,
                         hardening_coefficient_Pa=0.0, hardening_exponent=1.0,
                         rate_coefficient=0.0, reference_strain_rate_per_s=1.0, failure_strain=0.0)
    if min(density_kg_m3, youngs_modulus_Pa, yield_stress_Pa) <= 0
        throw(ArgumentError("density, youngs_modulus and yield_stress must be positive"))
    end
    if poisson_ratio < 0 || poisson_ratio >= 0.5
        throw(ArgumentError("poisson_ratio must be in [0, 0.5), got $(poisson_ratio)"))
    end
    if min(hardening_coefficient_Pa, rate_coefficient, failure_strain) < 0
        throw(ArgumentError("hardening_coefficient, rate_coefficient and failure_strain must not be negative"))
    end
    if hardening_exponent <= 0 || hardening_exponent > 1
        throw(ArgumentError("hardening_exponent must be in (0, 1], got $(hardening_exponent)"))
    end
    if reference_strain_rate_per_s <= 0
        throw(ArgumentError("reference_strain_rate must be positive"))
    end
    return PowerLawPlastic(density_kg_m3, youngs_modulus_Pa, poisson_ratio, yield_stress_Pa,
                           hardening_coefficient_Pa, hardening_exponent, rate_coefficient,
                           reference_strain_rate_per_s, failure_strain)
end

"""
    plastic_stress(material, plastic_strain) -> Pa

느린 변형에서의 항복 응력 A + B ε_pⁿ이다.
"""
function plastic_stress(material::PowerLawPlastic, plastic_strain::Real)
    return material.yield_stress_Pa + material.hardening_coefficient_Pa * plastic_strain^material.hardening_exponent
end

"""
    mean_flow_stress(material; largest_strain=0.2) -> Pa

경화하는 재료를 완전 소성으로 바꿔 볼 때의 평균 응력이다. 속도 효과는 넣지 않는다.

σ₀ = (1/ε) ∫₀^ε (A + B eⁿ) de = A + B εⁿ / (n + 1)

`largest_strain`을 0.2로 둔 것은 접힌 자리의 대표값으로 고른 가정이다. 이론식의 어림값에만 쓴다.
"""
function mean_flow_stress(material::PowerLawPlastic; largest_strain::Real=0.2)
    n = material.hardening_exponent
    return material.yield_stress_Pa + material.hardening_coefficient_Pa * largest_strain^n / (n + 1)
end
