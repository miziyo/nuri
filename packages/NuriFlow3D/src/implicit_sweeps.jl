# 난류의 확산을 시간까지 맞게 음해법으로 푸는 되풀이 (야코비). 시간에 따라 변하는 흐름에서만 쓴다.
#
# 정상 해를 구할 때는 확산을 한 번만 어림해 더한다 (`side_damping`, `transport_damping`). 그 해는 맞지만 거기까지 가는 길은
# 실제 시간의 흐름보다 느리다. 같은 단계 안에서 되풀이하면 확산을 끝 시각의 값으로 센 후진 오일러가 된다:
#     (φ' − φ)/dt = 대류(φ) + 확산(φ') − 마찰(φ')
# 한 번 되풀이할 때마다 φ' ← φ' + 남은 차이 / (1/dt + 확산과 마찰의 대각 성분).

# 속도의 변화가 기준 속도의 이 비율보다 작아지면 되풀이를 멈춘다. k와 ε에서는 칸마다의 값에 대한 비율이다.
const SWEEP_TOLERANCE = 1e-5
const MOST_SWEEPS = 40

# 시간의 흐름을 그대로 풀게 바꾼다.
follow_time!(simulation) = nothing
function follow_time!(simulation::InternalFlowSimulation)
    model = simulation.turbulence
    if model !== nothing && model.sweeps === nothing
        model.sweeps = ImplicitSweeps(array_size(simulation.grid))
    end
    return nothing
end

# 정상 해만 구할 때의 빠른 길로 되돌린다.
forget_time!(simulation) = nothing
function forget_time!(simulation::InternalFlowSimulation)
    if simulation.turbulence !== nothing
        simulation.turbulence.sweeps = nothing
    end
    return nothing
end

# 속도 면 하나가 이웃 면과 주고받는 마찰 (가속도)
@inline function side_friction(u, model::TurbulenceModel, cell, d, h, neighbors::UInt8, scale::NTuple{3, Float64})
    total = 0.0
    @inbounds for e in 1:3
        offset = unit_offset(e)
        if neighbors & (0x01 << (2 * (e - 1))) != 0
            total += model.side_viscosity[cell, d, e] * scale[e] * (u[cell - offset, d] - u[cell, d])
        end
        if neighbors & (0x01 << (2 * (e - 1) + 1)) != 0
            total += model.side_viscosity[cell + offset, d, e] * scale[e] * (u[cell + offset, d] - u[cell, d])
        end
    end
    return total / h^2
end

"""
    sweep_velocity!(simulation, result, dt, model) -> 되풀이한 횟수

`advance_stage!`가 한 번 어림한 `result`를 되풀이해 마찰을 끝 시각의 속도로 센 값으로 고친다. 벽에 잘린 칸의 대류는 작은 칸에서 풀이가
흔들리지 않게 전처럼 줄여서 더한다.
"""
sweep_velocity!(simulation, result, dt::Real, nu::Float64) = 0
function sweep_velocity!(simulation, result, dt::Real, model::TurbulenceModel)
    sweeps = model.sweeps
    if sweeps === nothing
        return 0
    end
    cuts, u, h = simulation.cuts, simulation.u, simulation.grid.h
    explicit, guess = sweeps.explicit, sweeps.guess
    # 관성 (1 + dt × 줄인 대류), 옆 면과의 마찰과 줄인 대류, 벽 마찰
    function weights(cell, d, position)
        scale = cuts.diffusion_scale[d][position]
        damping = side_damping(model, cell, d, scale, h)
        viscous = @inbounds sum(e -> model.side_viscosity[cell, d, e] + model.side_viscosity[cell + unit_offset(e), d, e], 1:3) * scale[1] / h^2
        wall = @inbounds model.wall_viscosity[cell, d] * cuts.friction[d][position] / h^2
        return (1 + dt * max(damping - viscous, 0.0), damping, wall)
    end
    # 첫 어림의 식을 거꾸로 풀어 처음 값으로 센 힘을 얻는다.
    for d in 1:3
        faces = cuts.faces[d]
        Threads.@threads for position in eachindex(faces)
            @inbounds begin
                cell = faces[position]
                _, damping, wall = weights(cell, d, position)
                friction = side_friction(u, model, cell, d, h, cuts.open_neighbors[d][position], cuts.diffusion_scale[d][position])
                explicit[cell, d] = ((1 + dt * (damping + wall)) * result[cell, d] - (1 + dt * damping) * u[cell, d]) / dt - friction
            end
        end
    end
    limit = SWEEP_TOLERANCE * simulation.reference_velocity
    for sweep in 1:MOST_SWEEPS
        guess .= result
        changes = zeros(3)
        for d in 1:3
            faces = cuts.faces[d]
            chunks = collect(Iterators.partition(eachindex(faces), cld(max(length(faces), 1), Threads.nthreads())))
            largest = zeros(length(chunks))
            Threads.@threads for part in eachindex(chunks)
                largest[part] = maximum(chunks[part]) do position
                    @inbounds begin
                        cell = faces[position]
                        inertia, damping, wall = weights(cell, d, position)
                        now = guess[cell, d]
                        friction = side_friction(guess, model, cell, d, h, cuts.open_neighbors[d][position], cuts.diffusion_scale[d][position])
                        change = (inertia * (u[cell, d] - now) + dt * (explicit[cell, d] + friction - wall * now)) / (1 + dt * (damping + wall))
                        result[cell, d] = now + change
                        abs(change)
                    end
                end
            end
            changes[d] = maximum(largest; init=0.0)
        end
        if maximum(changes) < limit
            return sweep
        end
    end
    return MOST_SWEEPS
end

# 이웃 칸과의 확산 ∇·((ν + ν_t/σ) ∇φ). `transport_rate`의 확산 부분과 같다.
@inline function scalar_diffusion(field, model::TurbulenceModel, cell, h::Float64, nu::Float64, sigma)
    total = 0.0
    value = @inbounds field[cell]
    @inbounds for d in 1:3, side in (-1, 1)
        neighbor = cell + side * unit_offset(d)
        if model.wall_distance[neighbor] < 0 && field[neighbor] == 0
            continue
        end
        total += (nu + (scalar_mixing(model, sigma, cell) + scalar_mixing(model, sigma, neighbor)) / 2) * (field[neighbor] - value)
    end
    return total / h^2
end

"""
    sweep_scalar!(field, first_guess, simulation, model, dt, sigma, sinks, cells) -> 되풀이한 횟수

k나 ε의 첫 어림 `first_guess`를 되풀이해 확산을 끝 시각의 값으로 센 값으로 고친다. `field`는 단계의 처음 값이고, `sinks[칸]`은 사라지는 비율 (1/s)이다.
"""
function sweep_scalar!(field, first_guess, simulation, model::TurbulenceModel, dt::Real, sigma, sinks, cells)
    nu, h = simulation.nu, simulation.grid.h
    explicit = view(model.sweeps.explicit, :, :, :, 1)
    guess = view(model.sweeps.guess, :, :, :, 1)
    Threads.@threads for cell in cells
        @inbounds begin
            damping = transport_damping(model, cell, h, nu, sigma)
            explicit[cell] = ((1 + dt * (damping + sinks[cell])) * first_guess[cell] - (1 + dt * damping) * field[cell]) / dt -
                             scalar_diffusion(field, model, cell, h, nu, sigma)
        end
    end
    # 풀지 않는 칸 (포트의 바깥과 벽 속)의 값은 그대로 둔다.
    guess .= field
    for sweep in 1:MOST_SWEEPS
        Threads.@threads for cell in cells
            @inbounds guess[cell] = first_guess[cell]
        end
        chunks = collect(Iterators.partition(cells, cld(max(length(cells), 1), Threads.nthreads())))
        largest = zeros(length(chunks))
        Threads.@threads for part in eachindex(chunks)
            largest[part] = maximum(chunks[part]) do cell
                @inbounds begin
                    now = guess[cell]
                    rate = explicit[cell] + scalar_diffusion(guess, model, cell, h, nu, sigma) - sinks[cell] * now
                    change = (field[cell] - now + dt * rate) / (1 + dt * (transport_damping(model, cell, h, nu, sigma) + sinks[cell]))
                    first_guess[cell] = max(now + change, floatmin())
                    abs(change) / max(now, floatmin())
                end
            end
        end
        if maximum(largest; init=0.0) < 100 * SWEEP_TOLERANCE
            return sweep
        end
    end
    return MOST_SWEEPS
end

# k와 ε의 첫 어림 (`k_next`, `epsilon_next`)을 되풀이나 음해 전진 (`march_scalar!`)으로 고친다. 사라지는 비율은 첫 어림에 쓴 것과 같다.
function sweep_turbulence!(simulation, model::TurbulenceModel, dt::Real)
    nu, h = simulation.nu, simulation.grid.h
    march = model.march
    sinks = march === nothing ? view(model.sweeps.explicit, :, :, :, 2) : march.sinks
    is_wall_layer(cell) = model.wall_distance[cell] < WALL_LAYER_CELLS * h
    layer = [cell for (cell, _, _) in model.wall_cells if is_wall_layer(cell)]
    Threads.@threads for cell in model.free_cells
        @inbounds sinks[cell] = model.epsilon[cell] / model.k[cell]
    end
    for cell in layer
        _, sinks[cell] = wall_energy_sources(model, model.frequency, cell, max(model.wall_distance[cell], h / 2), nu)
    end
    if march === nothing
        sweep_scalar!(model.k, model.k_next, simulation, model, dt, energy_mixing(model), sinks, [model.free_cells; layer])
    else
        march_scalar!(march.energy, model.k, model.k_next, simulation, model, dt, energy_mixing(model))
    end
    if model.frequency !== nothing
        frequency = model.frequency
        Threads.@threads for cell in model.free_cells
            sinks[cell] = frequency_decay(model, frequency, cell, h)
        end
        if march === nothing
            sweep_scalar!(frequency.omega, frequency.omega_next, simulation, model, dt, frequency_mixing(frequency), sinks, model.free_cells)
        else
            march_scalar!(march.dissipation, frequency.omega, frequency.omega_next, simulation, model, dt, frequency_mixing(frequency))
        end
        return model
    end
    Threads.@threads for cell in model.free_cells
        @inbounds sinks[cell] = model.is_standard ? STANDARD_C2 * model.epsilon[cell] / model.k[cell] :
                                REALIZABLE_C2 * model.epsilon[cell] / (model.k[cell] + sqrt(nu * model.epsilon[cell]))
    end
    sigma_epsilon = model.is_standard ? STANDARD_SIGMA_EPSILON : REALIZABLE_SIGMA_EPSILON
    if march === nothing
        sweep_scalar!(model.epsilon, model.epsilon_next, simulation, model, dt, sigma_epsilon, sinks, model.free_cells)
    else
        march_scalar!(march.dissipation, model.epsilon, model.epsilon_next, simulation, model, dt, sigma_epsilon)
    end
    return model
end
