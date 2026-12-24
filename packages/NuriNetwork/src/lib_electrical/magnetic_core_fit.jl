# 작업 312s: Magnetic Core의 자기 특성 (데이터시트)·Saturated BH 표 방식에서 Jiles-Atherton 값을 맞춘다.
#
# Simscape는 두 방식 모두 같은 JA 모델을 쓰고 값을 수치 최적화로 정한다 (PC 측정 docs/problems/312r-pc-probe.md 1절).
# 기준을 알 수 없어 Nuri는 아래 기준으로 맞춘다. M_s = B_m/μ₀와 c = 0.001은 Simscape가 맞춘 값과 같다 (PC 측정).

# Simscape 기본 Saturated BH 표 (공개 문서의 기본값, 포화 고리의 내려가는 가지).
const EE_CORE_DEFAULT_BH_FIELDS_A_M = [-3000.0, -1700, -1000, -600, -275, -147, -85, 0, 171, 400, 1000, 3000]
const EE_CORE_DEFAULT_BH_DENSITIES_T = [-1.25, -1.2, -1.14, -1.0, -0.5, 0, 0.4, 0.7, 1.0, 1.1, 1.175, 1.25]
const EE_CORE_FIT_REVERSIBLE = 0.001
const EE_CORE_LOOP_STEPS = 2000

"""
    ee_core_rising_branch(parameters, peak_A_m) -> (H, B)

준정적 포화 고리의 올라가는 가지 (−H_m → H_m)를 RK4로 적분한다. 처음 자화 (0 → H_m), 내려가는 가지 (H_m → −H_m),
올라가는 가지 순서이고 기울기는 MagneticCore와 같은 dM/dH = max(S, P) (P는 반전 순간의 |S|)다.
내려가는 가지는 대칭으로 B_d(H) = −B_u(−H)다.
"""
function ee_core_rising_branch(parameters, peak_A_m)
    saturation_A_m, shape_A_m, alpha, c, bulk_A_m = parameters
    field = 0.0
    magnetization = 0.0
    direction = 1
    reversal = 0.0
    fields = Float64[]
    densities = Float64[]
    slope(H, M) = max(ee_core_slope(saturation_A_m, shape_A_m, alpha, c, bulk_A_m, H, M, direction), reversal)
    for (target, record) in ((peak_A_m, false), (-peak_A_m, false), (peak_A_m, true))
        step = (target - field) / EE_CORE_LOOP_STEPS
        for _ in 1:EE_CORE_LOOP_STEPS
            k1 = slope(field, magnetization)
            k2 = slope(field + step / 2, magnetization + step / 2 * k1)
            k3 = slope(field + step / 2, magnetization + step / 2 * k2)
            k4 = slope(field + step, magnetization + step * k3)
            magnetization += step / 6 * (k1 + 2k2 + 2k3 + k4)
            field += step
            if record
                push!(fields, field)
                push!(densities, MAGNETIC_CONSTANT_WB_M_A * (field + magnetization))
            end
        end
        # 반전: 새 방향의 |S|가 다음 반전까지 기울기 하한이다.
        direction = -direction
        reversal = abs(ee_core_slope(saturation_A_m, shape_A_m, alpha, c, bulk_A_m, field, magnetization, direction))
    end
    return fields, densities
end

# 내려가는 가지의 B(H) [T] (올라가는 가지의 대칭, 선형 보간).
function ee_core_falling_density(branch, field_A_m)
    fields, densities = branch
    return -ee_linear_extrapolate(fields, densities, -field_A_m)
end

# 내려가는 가지의 잔류 자속 밀도 B_r [T]과 보자력 H_c [A/m].
function ee_core_remanence_coercivity(branch)
    fields, densities = branch
    remanence_T = -ee_linear_extrapolate(fields, densities, 0.0)
    coercivity_A_m = ee_linear_extrapolate(densities, fields, 0.0)
    return remanence_T, coercivity_A_m
end

"""
    ee_core_fit_characteristics(remanence_T, coercivity_A_m, saturation_flux_density_T, saturation_field_A_m)

데이터시트 값에서 JA 값 (M_s, a, α, c, k)을 맞춘다. M_s = B_m/μ₀, c = 0.001이고, H_m까지의 포화 고리가 (0, B_r)과
(−H_c, 0)을 지나도록 a, k를 Newton으로 푼다. α = 0이다: α ≥ 0에서 고리 끝 B(H_m)가 B_m에 가장 가깝다.
"""
function ee_core_fit_characteristics(remanence_T, coercivity_A_m, saturation_flux_density_T, saturation_field_A_m)
    remanence = ee_positive_parameter(remanence_T, :remanence_T)
    coercivity = ee_positive_parameter(coercivity_A_m, :coercivity_A_m)
    saturation_T = ee_positive_parameter(saturation_flux_density_T, :saturation_flux_density_T)
    peak = ee_positive_parameter(saturation_field_A_m, :saturation_field_A_m)
    if remanence >= saturation_T
        throw(ArgumentError("remanence_T must be below saturation_flux_density_T"))
    end
    if coercivity >= peak
        throw(ArgumentError("coercivity_A_m must be below saturation_field_A_m"))
    end
    saturation_A_m = saturation_T / MAGNETIC_CONSTANT_WB_M_A
    function misfit(x)
        branch = ee_core_rising_branch((saturation_A_m, x[1], 0.0, EE_CORE_FIT_REVERSIBLE, x[2]), peak)
        remanence_fit, coercivity_fit = ee_core_remanence_coercivity(branch)
        return [remanence_fit / remanence - 1, coercivity_fit / coercivity - 1]
    end
    solution = ee_core_newton(misfit, [coercivity / 2, coercivity])
    return saturation_A_m, solution[1], 0.0, EE_CORE_FIT_REVERSIBLE, solution[2]
end

"""
    ee_core_fit_bh_curve(fields_A_m, densities_T)

포화 고리의 내려가는 가지 표 B(H)에서 JA 값 (M_s, a, α, c, k)을 맞춘다. M_s = max|B|/μ₀, H_m = max|H|, c = 0.001이고,
a, k, α는 표 점마다 상대 오차 (B_model − B)/B_m의 제곱합을 Gauss-Newton으로 줄인다 (α ≥ 0).
"""
function ee_core_fit_bh_curve(fields_A_m, densities_T)
    fields = Float64.(collect(fields_A_m))
    densities = Float64.(collect(densities_T))
    if length(fields) != length(densities) || length(fields) < 4
        throw(ArgumentError("bh_fields_A_m and bh_densities_T need the same length (at least 4)"))
    end
    if any(diff(fields) .<= 0) || any(diff(densities) .<= 0)
        throw(ArgumentError("bh_fields_A_m and bh_densities_T must be strictly increasing"))
    end
    peak = maximum(abs, fields)
    saturation_T = maximum(abs, densities)
    saturation_A_m = saturation_T / MAGNETIC_CONSTANT_WB_M_A
    coercivity = -ee_linear_extrapolate(densities, fields, 0.0)
    if coercivity <= 0
        throw(ArgumentError("the B-H table must cross B = 0 at a negative H (falling branch of a loop)"))
    end
    # 변수는 (a, k, α M_s/H_c)로 척도를 맞춘다.
    function misfit(x)
        alpha = max(x[3], 0.0) * coercivity / saturation_A_m
        branch = ee_core_rising_branch((saturation_A_m, x[1], alpha, EE_CORE_FIT_REVERSIBLE, x[2]), peak)
        return [(ee_core_falling_density(branch, H) - B) / saturation_T for (H, B) in zip(fields, densities)]
    end
    solution = ee_core_newton(misfit, [coercivity / 2, coercivity, 0.5])
    alpha = max(solution[3], 0.0) * coercivity / saturation_A_m
    return saturation_A_m, solution[1], alpha, EE_CORE_FIT_REVERSIBLE, solution[2]
end

# 차분 야코비안 Gauss-Newton (정사각이면 Newton). 양수여야 하는 앞 두 변수는 한 걸음에 1/4 아래로 줄이지 않는다.
function ee_core_newton(misfit, start)
    x = copy(start)
    residual = misfit(x)
    for _ in 1:60
        jacobian = zeros(length(residual), length(x))
        for j in eachindex(x)
            shifted = copy(x)
            delta = 1e-6 * max(abs(x[j]), 1e-3)
            shifted[j] += delta
            jacobian[:, j] = (misfit(shifted) - residual) / delta
        end
        step = -(jacobian \ residual)
        candidate = x + step
        candidate[1] = max(candidate[1], x[1] / 4)
        candidate[2] = max(candidate[2], x[2] / 4)
        candidate_residual = misfit(candidate)
        # 잔차가 늘면 걸음을 반씩 줄인다.
        scale = 1.0
        while sum(abs2, candidate_residual) > sum(abs2, residual) && scale > 1e-4
            scale /= 2
            candidate = x + scale * step
            candidate[1] = max(candidate[1], x[1] / 4)
            candidate[2] = max(candidate[2], x[2] / 4)
            candidate_residual = misfit(candidate)
        end
        change = maximum(abs.(candidate - x) ./ max.(abs.(x), 1e-3))
        x = candidate
        residual = candidate_residual
        if change < 1e-10
            return x
        end
    end
    return x
end
