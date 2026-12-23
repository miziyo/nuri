# CUBISTA 대류 계산식 (Alves, Oliveira, Pinho 2003, 식 13).
# φ_f = φ_U + ½ ψ(r) (φ_D − φ_U), r = (φ_U − φ_UU)/(φ_D − φ_U),
# ψ(r) = max{0, min[3r/2, ¾ + r/4, 3/2]}. 가운데 식 ¾ + r/4는 QUICK과 같다.
using NuriFlow3D

struct CubistaScheme <: ConvectionScheme end

# ψ(r)에 |φ_D − φ_U|를 미리 곱한 꼴이라 나눗셈이 없다. 값이 오르내리는 자리 (r ≤ 0)에서는 φ_U를 그대로 쓴다.
@inline function NuriFlow3D.upwind_value(::CubistaScheme, far_upwind, upwind, downwind)
    ahead = downwind - upwind
    behind = upwind - far_upwind
    if ahead * behind <= 0
        return upwind
    end
    limited = min(1.5 * abs(behind), 0.75 * abs(ahead) + 0.25 * abs(behind), 1.5 * abs(ahead))
    return upwind + 0.5 * copysign(limited, ahead)
end

CubistaScheme()
