# 불규칙하게 흔들리는 응력의 통계: 스펙트럼의 모멘트에서 응력 되풀이의 크기와 횟수를 구한다 (Dirlik의 식).

"""
    SpectralMoments(m0, m1, m2, m4)

한쪽 파워 스펙트럼 밀도 G(f)의 모멘트 mₙ = ∫ fⁿ G(f) df. m0은 제곱 평균 (1σ의 제곱)이다.
"""
struct SpectralMoments
    m0::Float64
    m1::Float64
    m2::Float64
    m4::Float64
end

rms_of(moments::SpectralMoments) = sqrt(max(moments.m0, 0.0))

"""
    peak_rate(moments) -> Float64

1초에 나오는 봉우리의 수 √(m4 / m2) (1/s). 흔들리지 않으면 0이다.
"""
peak_rate(moments::SpectralMoments) = moments.m2 > 0 ? sqrt(moments.m4 / moments.m2) : 0.0

"""
    CycleSpread

되풀이의 크기 S = Z √m0의 분포 (T. Dirlik, 1985):

    p(Z) = D₁/Q e^{−Z/Q} + D₂ Z/R² e^{−Z²/(2R²)} + D₃ Z e^{−Z²/2}.

한 진동수로만 흔들리면 D₁ = D₂ = 0, D₃ = 1 (레일리 분포)이다.
"""
struct CycleSpread
    d1::Float64
    d2::Float64
    d3::Float64
    q::Float64
    r::Float64
end

# 불규칙 계수 γ가 이보다 1에 가까우면 한 진동수로 흔들리는 것으로 본다. Dirlik의 식은 γ = 1에서 0 / 0이 된다.
const NARROW_BAND_REGULARITY = 0.9999

"""
    cycle_spread(moments) -> CycleSpread
"""
function cycle_spread(moments::SpectralMoments)
    rayleigh = CycleSpread(0.0, 0.0, 1.0, 1.0, 1.0)
    if moments.m0 <= 0 || moments.m2 <= 0 || moments.m4 <= 0
        return rayleigh
    end
    regularity = moments.m2 / sqrt(moments.m0 * moments.m4)
    if regularity >= NARROW_BAND_REGULARITY
        return rayleigh
    end
    mean_place = moments.m1 / moments.m0 * sqrt(moments.m2 / moments.m4)
    d1 = 2 * (mean_place - regularity^2) / (1 + regularity^2)
    rest = 1 - regularity - d1 + d1^2
    r = (regularity - mean_place - d1^2) / rest
    d2 = rest / (1 - r)
    d3 = 1 - d1 - d2
    q = 1.25 * (regularity - d3 - d2 * r) / d1
    # 봉우리가 둘로 멀리 갈라진 스펙트럼에서는 상수가 식의 범위를 벗어날 수 있다. 그때는 더 나쁘게 보는 레일리 분포를 쓴다.
    is_usable = all(isfinite, (d1, d2, d3, q, r)) && d1 > 0 && q > 0 && r > 0
    return is_usable ? CycleSpread(d1, d2, d3, q, r) : rayleigh
end

"""
    cycle_density(spread, z) -> Float64

되풀이의 크기가 1σ의 `z`배일 확률 밀도.
"""
cycle_density(spread::CycleSpread, z::Real) =
    spread.d1 / spread.q * exp(-z / spread.q) + spread.d2 * z / spread.r^2 * exp(-z^2 / (2 * spread.r^2)) + spread.d3 * z * exp(-z^2 / 2)

const CYCLE_SPREAD_STEPS = 400
const LARGEST_CYCLE_RATIO = 10.0

"""
    mean_over_cycles(value, spread) -> Float64

`value(z)`의 평균 ∫ value(z) p(z) dz. z는 되풀이의 크기를 1σ로 나눈 값이고 0에서 $(LARGEST_CYCLE_RATIO)까지 본다.
"""
function mean_over_cycles(value, spread::CycleSpread)
    step = LARGEST_CYCLE_RATIO / CYCLE_SPREAD_STEPS
    return step * sum(value(z) * cycle_density(spread, z) for z in range(step / 2; step=step, length=CYCLE_SPREAD_STEPS))
end

# 피로에 나쁜 정도를 견줄 때 쓰는 S-N 곡선의 기울기 (FKM 지침의 5)와, 백만 번의 강도보다 작은 되풀이의 기울기 (Haibach의 2 × 5 − 1).
const HARM_SLOPE = 5
const SMALL_CYCLE_HARM_SLOPE = 9

# 크기가 레일리 분포일 때 (크기 / 1σ)^slope의 평균 √2^slope Γ(1 + slope/2). `slope`는 홀수다: slope!! √(π/2).
rayleigh_moment(slope::Integer) = prod(1:2:slope) * sqrt(pi / 2)

"""
    harmful_stress(moments; slope=$(HARM_SLOPE)) -> Float64

피로에 나쁜 정도 (1초의 되풀이 수 × 크기^slope의 평균)^(1/slope) (Pa·Hz^(1/slope)). 자리끼리 견줄 때만 쓴다. `slope`는 홀수다.
"""
function harmful_stress(moments::SpectralMoments; slope::Integer=HARM_SLOPE)
    spread = cycle_spread(moments)
    mean_power = spread.d1 * spread.q^slope * factorial(slope) + (spread.d2 * spread.r^slope + spread.d3) * rayleigh_moment(slope)
    return rms_of(moments) * (peak_rate(moments) * max(mean_power, 0.0))^(1 / slope)
end
