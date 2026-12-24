# 도는 몸이 유체에서 받는 모멘트 (회전축 둘레)를 BDIM의 운동량 교환으로 잰다.

"""
    BodyExchange(grid)

한 단계 동안 몸이 유체에 준 충격량 (단위 질량마다, m/s)을 속도 면마다 모은다.

운동량 식 ∂u/∂t = r(u) − ∇p + f에서 f가 몸이 미는 힘이다. 한 단계에서 f dt는 두 부분의 합이다:

- BDIM이 속도를 바꾼 양 B(w) − w
- 압력이 몸 때문에 덜 민 양 (1 − μ₀) ∇φ (투영은 μ₀ ∇φ만 뺀다)

표면의 압력과 기울기를 밖에서 끌어오지 않으므로 (`surface_moment`) 몸에 칸이 적어도 모멘트가 작게 나오지 않는다.
"""
struct BodyExchange
    before::Array{Float64, 4}
    impulse::Array{Float64, 4}
end

BodyExchange(grid::StaggeredGrid) = BodyExchange(vector_field(grid), vector_field(grid))

# 몸이 돌지 않으면 (`nothing`) 기록하지 않는다.
start_exchange!(::Nothing) = nothing
start_exchange!(exchange::BodyExchange) = fill!(exchange.impulse, 0.0)

# u에 BDIM을 걸고, 속도가 바뀐 양의 `weight`배를 모은다.
function apply_exchanged_bdim!(simulation, u, weight::Real)
    exchange, region = simulation.exchange, simulation.body_region
    if exchange === nothing
        return apply_bdim!(u, u, simulation.body, simulation.grid, simulation.scratch)
    end
    before = view(exchange.before, region, :)
    before .= view(u, region, :)
    apply_bdim!(u, u, simulation.body, simulation.grid, simulation.scratch)
    view(exchange.impulse, region, :) .+= weight .* (view(u, region, :) .- before)
    return u
end

# 투영에서 몸이 막은 압력의 몫 (1 − μ₀) ∇φ의 `weight`배를 모은다.
exchange_pressure!(::Nothing, simulation, potential, weight::Real) = nothing
function exchange_pressure!(exchange::BodyExchange, simulation, potential, weight::Real)
    grid = simulation.grid
    for cell in intersect(simulation.body_region, interior_cells(grid)), d in 1:3
        blocked = 1 - simulation.body.fluid_fraction[cell, d]
        if blocked > 0
            exchange.impulse[cell, d] += weight * blocked * (potential[cell] - potential[cell - unit_offset(d)]) / grid.h
        end
    end
    return nothing
end

"""
    body_torque(simulation) -> Float64

도는 몸이 지난 단계 동안 유체에서 받은 모멘트의 평균 (N m). 회전 중심을 지나는 회전축 둘레이고, 도는 방향이 양수다.
몸을 돌리는 데 드는 모멘트는 부호가 반대다. 멈춘 몸 (`FixedBody`)이 더 가까운 면은 세지 않는다.

    T = −ρ h³ Σ (Ω̂ × (x − c)) · J / Δt

J는 `BodyExchange`가 모은 충격량이다. 몸 안을 채운 유체의 각운동량은 일정한 속도로 도는 동안 변하지 않으므로 빼지 않는다.
"""
function body_torque(simulation)
    exchange = simulation.exchange
    if exchange === nothing || simulation.last_dt == 0
        throw(ArgumentError("body_torque needs a turning body and at least one step"))
    end
    grid, motion = simulation.grid, simulation.motion
    moving = MovingShape(simulation.shape, motion, simulation.time)
    axis = motion.angular_velocity ./ sqrt(sum(abs2, motion.angular_velocity))
    center = motion.center .+ body_displacement(motion, simulation.time)
    total = 0.0
    for cell in intersect(simulation.body_region, interior_cells(grid)), d in 1:3
        push = exchange.impulse[cell, d]
        push == 0 && continue
        position = face_center(grid, cell, d)
        if simulation.fixed !== nothing && simulation.fixed.distances[cell, d] < signed_distance(moving, position)
            continue
        end
        arm = position .- center
        e, f = mod1(d + 1, 3), mod1(d + 2, 3)
        total += (axis[e] * arm[f] - axis[f] * arm[e]) * push
    end
    return -simulation.density * grid.h^3 * total / simulation.last_dt
end
