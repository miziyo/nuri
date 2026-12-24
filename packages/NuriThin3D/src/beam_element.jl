# 곧은 막대 요소 하나: 당김, 비틀림, 두 방향의 휨과 전단 (Timoshenko 보). 점마다 이동 셋과 회전 셋의 자유도가 있다.

const NODE_DOFS = 6

"""
    beam_axes(start, stop, up) -> SMatrix 모양의 3×3 행렬

막대의 축. 첫 줄은 막대의 방향, 셋째 줄은 `up`에서 막대의 방향을 뺀 것 (단면의 세로), 둘째 줄은 나머지 (단면의 가로)다.
`up`이 `nothing`이면 전체 좌표의 z를 쓰고, 막대가 z와 나란하면 x를 쓴다.
"""
function beam_axes(start::Point3, stop::Point3, up)
    along = collect(sub3(stop, start)) ./ norm3(sub3(stop, start))
    if up === nothing
        up = abs(along[3]) > 1 - 1e-6 ? (1.0, 0.0, 0.0) : (0.0, 0.0, 1.0)
    end
    upward = collect(Float64, up)
    upward .-= dot(upward, along) .* along
    if norm(upward) <= 1e-6 * norm(collect(Float64, up))
        throw(ArgumentError("up $(up) is parallel to the beam from $(start) to $(stop); give another direction"))
    end
    upward ./= norm(upward)
    return permutedims(hcat(along, cross(upward, along), upward))
end

"""
    beam_stiffness(section, material, length_m) -> Matrix{Float64} (12×12)

막대 축에서 쓴 강성. 자유도의 차례는 (u_x, u_y, u_z, θ_x, θ_y, θ_z)를 두 점에서 되풀이한 것이다.
당김 EA/L, 비틀림 GJ/L, 휨은 Timoshenko 보의 정확한 해 (끝에만 힘을 줄 때)로 만든다:

    Φ = 12 E I / (κ G A L²)
    K_ww = 12 E I / (L³ (1 + Φ)),  K_wθ = 6 E I / (L² (1 + Φ)),  K_θθ = (4 + Φ) E I / (L (1 + Φ)),  K_θθ' = (2 − Φ) E I / (L (1 + Φ))
"""
function beam_stiffness(section::BeamSection, material::LinearElastic, length_m::Real)
    E, G = material.youngs_modulus_pa, material.shear_modulus_pa
    stiffness = zeros(12, 12)
    for (dof, value) in ((1, E * section.area_m2 / length_m), (4, G * section.torsion_constant_m4 / length_m))
        stiffness[dof, dof] = stiffness[dof + 6, dof + 6] = value
        stiffness[dof, dof + 6] = stiffness[dof + 6, dof] = -value
    end
    shear_area_m2 = shear_factor(section, material.poisson_ratio) * section.area_m2
    # (변위의 자유도, 회전의 자유도, 회전의 부호, I): z 방향의 휨에서는 θ_y = −dw/dx다.
    for (move, turn, sign, second_moment) in ((2, 6, 1, section.second_moment_z_m4), (3, 5, -1, section.second_moment_y_m4))
        ratio = 12 * E * second_moment / (G * shear_area_m2 * length_m^2)
        unit = E * second_moment / (length_m^3 * (1 + ratio))
        dofs = [move, turn, move + 6, turn + 6]
        side = 6 * length_m
        block = unit .* [12 side -12 side
                         side (4 + ratio)*length_m^2 -side (2 - ratio)*length_m^2
                         -12 -side 12 -side
                         side (2 - ratio)*length_m^2 -side (4 + ratio)*length_m^2]
        signs = [1, sign, 1, sign]
        stiffness[dofs, dofs] .+= signs .* block .* transpose(signs)
    end
    return stiffness
end

# 두 끝이 핀인 막대: 당김만 버틴다.
function bar_stiffness(section::BeamSection, material::LinearElastic, length_m::Real)
    stiffness = zeros(12, 12)
    value = material.youngs_modulus_pa * section.area_m2 / length_m
    stiffness[1, 1] = stiffness[7, 7] = value
    stiffness[1, 7] = stiffness[7, 1] = -value
    return stiffness
end

"""
    beam_line_load(load_n_m, length_m, pinned) -> Vector{Float64} (12)

길이에 고른 힘 q (막대 축, N/m)와 같은 일을 하는 끝의 힘: 두 끝에 q L / 2와 모멘트 ± q L² / 12. 핀이면 힘만 준다.
"""
function beam_line_load(load_n_m, length_m::Real, pinned::Bool)
    forces = zeros(12)
    forces[1:3] .= forces[7:9] .= load_n_m .* (length_m / 2)
    if !pinned
        moment = length_m^2 / 12
        forces[5], forces[6] = -load_n_m[3] * moment, load_n_m[2] * moment
        forces[11], forces[12] = load_n_m[3] * moment, -load_n_m[2] * moment
    end
    return forces
end

# 두 점의 자유도를 막대 축으로 돌리는 12×12 행렬
function beam_rotation(axes::AbstractMatrix)
    rotation = zeros(12, 12)
    for block in 0:3
        range = (3 * block + 1):(3 * block + 3)
        rotation[range, range] .= axes
    end
    return rotation
end
