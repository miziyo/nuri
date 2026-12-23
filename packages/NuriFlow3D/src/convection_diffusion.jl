# 운동량 방정식의 대류·확산 항 (보존형 유한 체적, 엇갈림 격자).
#   ∂u_d/∂t = −∂(u_e u_d)/∂x_e + ν ∂²u_d/∂x_e² (압력 항은 투영 단계에서 더한다)

"""
    ConvectionScheme

대류 면값 보간 방법. `QuickScheme` (기본) 또는 `CentralScheme`.
새 방법은 `ConvectionScheme`의 하위 타입을 만들고 `upwind_value` 하나만 정의한다. 모든 격자가 그 함수로 면값을 구한다.
"""
abstract type ConvectionScheme end

"""
    QuickScheme()

QUICK (Leonard 1979): 바람 위쪽 2점과 바람 아래쪽 1점의 2차 곡선으로 면값을 보간한다.
a > 0이면 φ_f = (6 φ_U + 3 φ_D − φ_UU)/8. 칸 Péclet 수가 큰 흐름에서도 진동이 작다.
경계 바로 옆 면은 점이 모자라 중심 보간을 쓴다.
"""
struct QuickScheme <: ConvectionScheme end

"""
    CentralScheme()

중심 보간 φ_f = (φ_L + φ_R)/2. 2차 정확도. 칸 Péclet 수 U h/ν > 2에서 진동할 수 있다.
"""
struct CentralScheme <: ConvectionScheme end

# 칸 `cell`의 e 방향 아래 면에서 성분 d의 면값 (QUICK).
function face_value(::QuickScheme, u, cell, d, e, advecting, upper_index)
    offset = unit_offset(e)
    index = cell[e]
    if index <= 2 || index >= upper_index
        return 0.5 * (u[cell - offset, d] + u[cell, d])
    end
    if advecting > 0
        return (6 * u[cell - offset, d] + 3 * u[cell, d] - u[cell - 2 * offset, d]) / 8
    end
    return (6 * u[cell, d] + 3 * u[cell - offset, d] - u[cell + offset, d]) / 8
end

face_value(::CentralScheme, u, cell, d, e, advecting, upper_index) = 0.5 * (u[cell - unit_offset(e), d] + u[cell, d])

"""
    upwind_value(scheme, far_upwind, upwind, downwind) -> Float64

바람 위쪽 두 점 φ_UU, φ_U와 아래쪽 한 점 φ_D (같은 간격)로 U와 D 가운데 면의 값을 정한다. 새 대류 계산식이 정의하는 함수다.
"""
function upwind_value end

upwind_value(::QuickScheme, far_upwind, upwind, downwind) = (6 * upwind + 3 * downwind - far_upwind) / 8
upwind_value(::CentralScheme, far_upwind, upwind, downwind) = 0.5 * (upwind + downwind)

# 폴더에서 더한 방법의 면값. 경계 바로 옆처럼 점이 모자란 면은 QUICK과 같이 중심 보간을 쓴다.
@inline function face_value(scheme::ConvectionScheme, u, cell, d, e, advecting, upper_index)
    offset = unit_offset(e)
    lower, upper = u[cell - offset, d], u[cell, d]
    if cell[e] <= 2 || cell[e] >= upper_index
        return 0.5 * (lower + upper)
    end
    return advecting > 0 ? upwind_value(scheme, u[cell - 2 * offset, d], lower, upper) : upwind_value(scheme, u[cell + offset, d], upper, lower)
end

"""
    momentum_flux(scheme, u, cell, d, e, h, nu, upper_index) -> Float64

성분 d의 검사 체적 (면 (cell, d) 중심)의 e 방향 아래 면을 지나는 운동량 플럭스 (m²/s²):

    F = a φ − ν (u_d[I] − u_d[I − e_e]) / h

a는 그 면의 e 방향 속도 (이웃 두 값의 평균), φ는 그 면의 u_d (보간 방법에 따름)다.
"""
@inline function momentum_flux(scheme::ConvectionScheme, u, cell, d, e, h, nu, upper_index)
    advecting = 0.5 * (u[cell, e] + u[cell - unit_offset(d), e])
    value = face_value(scheme, u, cell, d, e, advecting, upper_index)
    diffusive = nu * (u[cell, d] - u[cell - unit_offset(e), d]) / h
    return advecting * value - diffusive
end

"""
    momentum_rhs!(rhs, u, grid, nu, scheme) -> rhs

모든 안쪽 면에서 r_d = Σ_e (F_e(I) − F_e(I + e_e)) / h (m/s²)를 계산한다.
영역 경계의 수직 면 값은 뒤에서 경계 조건이 덮어쓴다.
"""
function momentum_rhs!(rhs, u, grid::StaggeredGrid, nu::Real, scheme::ConvectionScheme)
    h = grid.h
    viscosity = Float64(nu)
    upper = (grid.dims[1] + 2, grid.dims[2] + 2, grid.dims[3] + 2)
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds for d in 1:3
            total = 0.0
            for e in 1:3
                lower_flux = momentum_flux(scheme, u, cell, d, e, h, viscosity, upper[e])
                upper_flux = momentum_flux(scheme, u, cell + unit_offset(e), d, e, h, viscosity, upper[e])
                total += (lower_flux - upper_flux) / h
            end
            rhs[cell, d] = total
        end
    end
    return rhs
end
