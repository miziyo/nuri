# 철근 콘크리트 껍질에 필요한 철근의 비율. 콘크리트는 당기는 힘을 버티지 않고, 철근은 두 방향으로 항복 응력까지 당긴다고 본다.

"""
    ShellReinforcement(shell, yield_stress_pa, compressive_strength_pa; friction_angle_rad=π/6, direction=nothing)

이름이 `shell`인 껍질의 철근을 정한다. 철근은 `direction`을 면에 내린 방향과 그것에 수직인 방향으로 놓는다.
적지 않으면 x축이고, 면이 x축에 수직이면 y축이다. `friction_angle_rad`는 콘크리트의 안쪽 마찰각이다.
"""
struct ShellReinforcement
    shell::String
    yield_stress_pa::Float64
    compressive_strength_pa::Float64
    friction_angle_rad::Float64
    direction::Union{Nothing, Point3}
end

function ShellReinforcement(shell::AbstractString, yield_stress_pa::Real, compressive_strength_pa::Real; friction_angle_rad::Real=pi / 6, direction=nothing)
    if yield_stress_pa <= 0 || compressive_strength_pa <= 0 || !(0 <= friction_angle_rad < pi / 2)
        throw(ArgumentError("reinforcement of $(shell) needs a positive yield stress, a positive compressive strength and a friction angle from 0 to below 90 degrees"))
    end
    return ShellReinforcement(String(shell), yield_stress_pa, compressive_strength_pa, friction_angle_rad, direction === nothing ? nothing : point3(direction))
end

# 면 안의 두 철근 방향
function bar_directions(reinforcement::ShellReinforcement, normal::Point3)
    axis = something(reinforcement.direction, abs(normal[1]) < 0.99 ? (1.0, 0.0, 0.0) : (0.0, 1.0, 0.0))
    flat = sub3(axis, scale3(normal, dot3(axis, normal)))
    if norm3(flat) <= 1e-6 * norm3(axis)
        throw(ArgumentError("the reinforcement direction $(axis) is perpendicular to shell $(reinforcement.shell)"))
    end
    along = scale3(flat, 1 / norm3(flat))
    return along, cross3(normal, along)
end

"""
    reinforcement_need(reinforcement, stress, normal) -> (along, across, concrete_pa, excess_pa)

응력 텐서 `stress` (평면 응력)에 필요한 철근의 넓이 비율 `along`, `across`, 그때 콘크리트가 받는 가장 큰 압축 응력 `concrete_pa` (음수), Mohr–Coulomb 식의 넘친 값.

철근이 ρ_x f_y, ρ_y f_y를 나르면 콘크리트에는 σ_x − ρ_x f_y, σ_y − ρ_y f_y, τ가 남는다. 남은 응력에 당김이 없고 ρ_x + ρ_y가 가장 작은 답은

- σ_x ≥ −|τ|, σ_y ≥ −|τ|: ρ_x f_y = σ_x + |τ|, ρ_y f_y = σ_y + |τ|
- σ_x < −|τ|: ρ_x = 0, ρ_y f_y = max(0, σ_y − τ²/σ_x) (x와 y를 바꿔도 같다)

넘친 값은 철근이 없을 때의 응력에서 잰다: max(0, (σ₁ − σ₃) + (σ₁ + σ₃) sin φ − f_c (1 − sin φ)).
"""
function reinforcement_need(reinforcement::ShellReinforcement, stress::AbstractMatrix, normal::Point3)
    along, across = bar_directions(reinforcement, normal)
    part(a, b) = sum(a[i] * stress[i, j] * b[j] for i in 1:3, j in 1:3)
    x_pa, y_pa, shear_pa = part(along, along), part(across, across), part(along, across)
    size_pa = abs(shear_pa)
    if x_pa < -size_pa
        need_x, need_y = 0.0, max(0.0, y_pa - shear_pa^2 / x_pa)
    elseif y_pa < -size_pa
        need_x, need_y = max(0.0, x_pa - shear_pa^2 / y_pa), 0.0
    else
        need_x, need_y = x_pa + size_pa, y_pa + size_pa
    end
    middle, half = (x_pa + y_pa - need_x - need_y) / 2, (x_pa - y_pa - need_x + need_y) / 2
    principal = eigvals(Symmetric(Matrix(stress)))
    sine = sin(reinforcement.friction_angle_rad)
    excess_pa = (principal[3] - principal[1]) + (principal[3] + principal[1]) * sine - reinforcement.compressive_strength_pa * (1 - sine)
    return (along=need_x / reinforcement.yield_stress_pa, across=need_y / reinforcement.yield_stress_pa, concrete_pa=middle - hypot(half, shear_pa),
            excess_pa=max(0.0, excess_pa))
end

"""
    ReinforcementResult

껍질 하나에서 가장 많이 필요한 철근의 비율 (두 방향)과 그 자리, 콘크리트의 가장 큰 압축 응력 (Pa, 음수)과 그 자리, Mohr–Coulomb 식의 가장 많이 넘친 값 (Pa).
"""
struct ReinforcementResult
    shell::String
    along::Float64
    along_at_m::Point3
    across::Float64
    across_at_m::Point3
    concrete_pa::Float64
    concrete_at_m::Point3
    excess_pa::Float64
end

function reinforcement_result(solution::ThinSolution, stresses::Vector{ShellNodeStress}, reinforcement::ShellReinforcement)
    part = findfirst(shell -> shell.name == reinforcement.shell, solution.model.shells)
    if part === nothing
        throw(ArgumentError("reinforcement names shell $(repr(reinforcement.shell)); the shells are $(join([shell.name for shell in solution.model.shells], ", "))"))
    end
    needs = [(reinforcement_need(reinforcement, stress, result.normal), solution.mesh.coordinates_m[result.node])
             for result in stresses if result.part == part for pair in result.layers for stress in pair]
    along = argmax(((need, _),) -> need.along, needs)
    across = argmax(((need, _),) -> need.across, needs)
    concrete = argmin(((need, _),) -> need.concrete_pa, needs)
    return ReinforcementResult(reinforcement.shell, along[1].along, along[2], across[1].across, across[2], concrete[1].concrete_pa, concrete[2],
                               maximum(((need, _),) -> need.excess_pa, needs))
end
