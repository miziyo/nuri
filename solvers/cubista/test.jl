# CUBISTA의 면값을 논문의 다른 꼴 (정규화한 변수의 식)과 견준다.
using NuriCore
using NuriFlow3D
using Test

@testset "CUBISTA 면값" begin
    scheme = method_part("convection", "cubista")
    # 논문 3절: φ̃_U = (φ_U − φ_UU)/(φ_D − φ_UU)에 대한 조각별 직선
    normalized(x) = 0 < x < 3 / 8 ? 7 / 4 * x : 3 / 8 <= x <= 3 / 4 ? 3 / 4 * x + 3 / 8 : 3 / 4 < x < 1 ? x / 4 + 3 / 4 : x
    for x in -1:0.05:2, (far, down) in ((0.0, 1.0), (2.0, -3.0), (-1.0, 4.0))
        @test upwind_value(scheme, far, far + x * (down - far), down) ≈ far + normalized(x) * (down - far) atol=1e-12
    end
    @test upwind_value(scheme, 1.0, 1.0, 1.0) == 1.0
end
