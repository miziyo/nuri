# 운동량 방정식의 대류·확산 항 (보존형 유한 체적, 엇갈림 격자).
#   ∂u_d/∂t = −∂(u_e u_d)/∂x_e + ν ∂²u_d/∂x_e² (압력 항은 투영 단계에서 더한다)

"""
    ConvectionScheme

대류 면값 보간 방법. `QuickScheme` (기본) 또는 `CentralScheme`.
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
    momentum_flux(scheme, u, cell, d, e, h, nu, upper_index) -> Float64

성분 d의 검사 체적 (면 (cell, d) 중심)의 e 방향 아래 면을 지나는 운동량 플럭스 (m²/s²):

    F = a φ − ν (u_d[I] − u_d[I − e_e]) / h

a는 그 면의 e 방향 속도 (이웃 두 값의 평균), φ는 그 면의 u_d (보간 방법에 따름)다.
점성이 변하면 (`BoxViscosity`) 점성 몫은 ν (∂u_d/∂x_e + ∂u_e/∂x_d)이다.
"""
@inline function momentum_flux(scheme::ConvectionScheme, u, cell, d, e, h, nu, upper_index)
    advecting = 0.5 * (u[cell, e] + u[cell - unit_offset(d), e])
    value = face_value(scheme, u, cell, d, e, advecting, upper_index)
    return advecting * value - viscous_flux(nu, u, cell, d, e, h)
end

"""
    momentum_rhs!(rhs, u, grid, viscosity, scheme) -> rhs

모든 안쪽 면에서 r_d = Σ_e (F_e(I) − F_e(I + e_e)) / h (m/s²)를 계산한다.
영역 경계의 수직 면 값은 뒤에서 경계 조건이 덮어쓴다. `viscosity`는 동점성 계수 (m²/s) 또는 `BoxViscosity`다.
"""
momentum_rhs!(rhs, u, grid::StaggeredGrid, nu::Real, scheme::ConvectionScheme) = advance_rhs!(rhs, u, grid, Float64(nu), scheme)
momentum_rhs!(rhs, u, grid::StaggeredGrid, viscosity::BoxViscosity, scheme::ConvectionScheme) = advance_rhs!(rhs, u, grid, viscosity, scheme)

function advance_rhs!(rhs, u, grid::StaggeredGrid, viscosity, scheme::ConvectionScheme)
    h = grid.h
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
