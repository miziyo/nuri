# 난류의 정상 해를 큰 시간 단계로 찾는 음해 전진. 정상 해만 구할 때 (`run_until_steady!`) 쓴다.
#
# 첫 어림 (`advance_stage!`, `advance_turbulence!`)은 대류를 앞 단계 값으로 세어서 CFL이 0.5를 넘으면 흔들린다. 여기서는 그 어림에서 힘 R을 되찾아,
# 이웃의 변화까지 넣은 식을 푼다:
#     (1/dt + Σ a + 마찰) δ − Σ a δ_이웃 = R,  a = 들어오는 유량 / h + 점성 / h²
# a의 대류는 바람 위쪽 값으로 센 1차 식이고 R의 대류는 QUICK 그대로다. 정상 해에서는 R = 0이고 δ = 0이므로 답은 dt와 a에 관계없이 전과 같다.

# 변화율의 최솟값이 이만큼 살펴보는 동안 10 % 넘게 줄지 않으면 흔들리는 것으로 보고 시간 단계를 절반으로 줄인다.
const MARCH_PATIENCE = 30
# 부력이 있으면 온도가 천천히 자리를 잡는 동안에도 변화율이 천천히 준다. 흔들리는 것으로 잘못 보지 않게 더 오래 살펴본다.
const BUOYANT_MARCH_PATIENCE = 100
# 변화율이 1 (기준 속도가 기준 길이를 지나는 동안 기준 속도만큼 변함)과 가장 작았던 값의 이만큼을 모두 넘으면 발산하기 시작한 것으로 본다.
const MARCH_BLOWUP_GROWTH = 10.0
const MARCH_SWEEPS = 4
# k와 ε이 한 단계에 이 비율 아래로 줄지 않게 한다.
const MARCH_LARGEST_DROP = 0.2

function LinearSweep(places::Vector{CartesianIndex{3}})
    colors = ntuple(color -> [number for (number, place) in enumerate(places) if mod(sum(Tuple(place)), 2) == color - 1], 2)
    return LinearSweep(places, zeros(6, length(places)), zeros(length(places)), zeros(length(places)), colors)
end

function ImplicitMarch(simulation, model::TurbulenceModel, cfl::Real)
    h = simulation.grid.h
    layer = [cell for (cell, _, _) in model.wall_cells if model.wall_distance[cell] < WALL_LAYER_CELLS * h]
    dims = array_size(simulation.grid)
    return ImplicitMarch(ntuple(d -> LinearSweep(simulation.cuts.faces[d]), 3), LinearSweep([model.free_cells; layer]), LinearSweep(model.free_cells),
                         heat_sweep(simulation.heat), zeros(dims), zeros(dims), cfl, Inf, 0, Inf, copy.(marched_fields(simulation)))
end

# 한 단계가 다음 단계로 넘기는 값들. 포트의 바깥 압력은 마지막에 모아 넣는다.
function marched_fields(simulation)
    model = simulation.turbulence
    frequency = model.frequency === nothing ? Array{Float64}[] : Array{Float64}[model.frequency.omega]
    warmth = simulation.heat === nothing ? Array{Float64}[] : Array{Float64}[simulation.heat.temperature, simulation.heat.warmth]
    return Array{Float64}[simulation.u, simulation.pressure, model.k, model.epsilon, model.eddy_viscosity, model.friction_velocity, model.wall_stress,
                          frequency..., warmth..., [opening.boundary_pressure for opening in simulation.openings]]
end

# 음해 전진이 발산하기 시작했는가. 압력으로 갑자기 밀어 흐르기 시작하는 관에서는 처음 몇 단계에 유출 면이 흔들릴 수 있다.
function is_blowing_up(simulation, residual::Real)
    march = current_march(simulation)
    return march !== nothing && !(residual <= max(1.0, MARCH_BLOWUP_GROWTH * march.best_residual))
end

# 처음 상태로 돌아가 절반의 시간 단계로 다시 시작한다. 발산이 보일 때는 앞의 상태도 이미 나빠져 있어서 중간 상태로는 돌아가지 않는다.
function restart_march!(simulation)
    march = current_march(simulation)
    if is_refined(simulation) && march.cfl <= SMALLEST_MARCH_CFL
        throw(ErrorException("internal flow with wall refinement diverged at t = $(simulation.time) s; use a smaller cell size"))
    end
    for level in flow_levels(simulation)
        start_fields = current_march(level).start_fields
        foreach(copyto!, marched_fields(level), start_fields)
        for (opening, pressure) in zip(level.openings, last(start_fields))
            opening.boundary_pressure = pressure
        end
    end
    march.best_residual = Inf
    halve_march!(simulation, march)
    return nothing
end

# 음해 전진을 쓸 수 있는가
can_march(simulation) = false
can_march(simulation::InternalFlowSimulation) = simulation.turbulence !== nothing

# 정상 해를 찾기 시작할 때 음해 전진을 켠다. `simulation.cfl`이 작으면 앞의 풀이를 쓴다. 벽 옆을 나눈 격자이면 모든 단계에서 켠다.
function start_march!(simulation)
    if can_march(simulation) && simulation.cfl >= SMALLEST_MARCH_CFL
        for level in flow_levels(simulation)
            level.turbulence.march = ImplicitMarch(level, level.turbulence, simulation.cfl)
        end
    end
    return nothing
end

# `end_time`에서 1 s의 전진을 몇 초로 세는지. 음해 전진의 중간 상태는 실제 시간의 흐름이 아니므로, 앞의 풀이가 같은 수의 단계로 가는 시간으로 센다.
function counted_time_share(simulation)
    march = current_march(simulation)
    return march === nothing ? 1.0 : TURBULENT_CFL / march.cfl
end

stop_march!(simulation) = nothing
function stop_march!(simulation::InternalFlowSimulation)
    if simulation.turbulence !== nothing
        for level in flow_levels(simulation)
            level.turbulence.march = nothing
        end
    end
    return nothing
end

current_march(simulation) = nothing
current_march(simulation::InternalFlowSimulation) = simulation.turbulence === nothing ? nothing : simulation.turbulence.march

"""
    slow_march!(simulation, residual) -> Bool

변화율이 줄지 않으면 음해 전진의 시간 단계를 절반으로 줄이거나 음해 전진을 끈다. 바꾸었으면 true다.
"""
function slow_march!(simulation, residual::Real)
    march = current_march(simulation)
    if march === nothing
        return false
    end
    march.best_residual = min(march.best_residual, residual)
    if residual < 0.9 * march.lowest_residual
        march.lowest_residual = residual
        march.stalled_checks = 0
        return false
    end
    march.stalled_checks += 1
    if march.stalled_checks < (simulation.heat === nothing ? MARCH_PATIENCE : BUOYANT_MARCH_PATIENCE)
        return false
    end
    halve_march!(simulation, march)
    return true
end

function halve_march!(simulation, march::ImplicitMarch)
    march.cfl /= 2
    march.lowest_residual = Inf
    march.stalled_checks = 0
    if march.cfl < SMALLEST_MARCH_CFL
        if is_refined(simulation)
            # 벽 옆을 나눈 격자는 음해 전진으로만 푼다.
            march.cfl = SMALLEST_MARCH_CFL
        else
            stop_march!(simulation)
        end
    end
    return nothing
end

# 한 단계 전진: 속도, 투영, 압력, k와 ε. 정상 해만 구하므로 두 번 전진하지 않는다.
function march_step!(simulation, dt::Real)
    if is_refined(simulation)
        return march_levels!(simulation, dt)
    end
    simulation.last_poisson_iterations = 0
    advance_stage!(simulation, simulation.u_next, dt)
    project_internal!(simulation, simulation.u_next)
    simulation.u .= simulation.u_next
    simulation.pressure .+= simulation.potential ./ dt
    match_port_pressures!(simulation, dt)
    finish_step!(simulation, dt)
    simulation.time += dt
    simulation.steps += 1
    return simulation
end

# 이웃이 서로 다른 색이 되게 나누어, 한 색씩 차례로 푼다. `change`의 다른 자리는 0이다.
function solve_changes!(change, system::LinearSweep)
    fill!(change, 0.0)
    places, couplings, diagonal, force = system.places, system.couplings, system.diagonal, system.force
    for _ in 1:MARCH_SWEEPS, color in system.colors
        Threads.@threads for number in color
            @inbounds begin
                place = places[number]
                total = force[number]
                for e in 1:3
                    offset = unit_offset(e)
                    total += couplings[2 * e - 1, number] * change[place - offset] + couplings[2 * e, number] * change[place + offset]
                end
                change[place] = total / diagonal[number]
            end
        end
    end
    return change
end

# 첫 어림의 속도 `result`를 음해 식의 답으로 바꾼다. 다공질의 저항도 여기서 더한다.
march_velocity!(simulation, march::Nothing, result, dt::Real, viscosity) = result
function march_velocity!(simulation, march::ImplicitMarch, result, dt::Real, model::TurbulenceModel)
    cuts, u, h = simulation.cuts, simulation.u, simulation.grid.h
    for d in 1:3
        system = march.velocity[d]
        Threads.@threads for position in eachindex(system.places)
            @inbounds begin
                cell = system.places[position]
                neighbors, scale = cuts.open_neighbors[d][position], cuts.diffusion_scale[d][position]
                wall = model.wall_viscosity[cell, d] * cuts.friction[d][position] / h^2
                # 첫 어림의 식을 거꾸로 풀어 힘을 얻는다.
                system.force[position] = (result[cell, d] - u[cell, d]) * (1 / dt + side_damping(model, cell, d, scale, h) + wall)
                diagonal = 1 / dt + wall
                for e in 1:3
                    ahead = cell + unit_offset(e)
                    lower = scale[e] * (max(model.side_flux[cell, d, e], 0.0) / h + model.side_viscosity[cell, d, e] / h^2)
                    upper = scale[e] * (max(-model.side_flux[ahead, d, e], 0.0) / h + model.side_viscosity[ahead, d, e] / h^2)
                    diagonal += lower + upper
                    system.couplings[2 * e - 1, position] = neighbors & (0x01 << (2 * e - 2)) != 0 ? lower : 0.0
                    system.couplings[2 * e, position] = neighbors & (0x01 << (2 * e - 1)) != 0 ? upper : 0.0
                end
                system.diagonal[position] = diagonal
            end
        end
    end
    add_porous_drag!(march, simulation.porosity, simulation)
    for d in 1:3
        system = march.velocity[d]
        solve_changes!(march.change, system)
        Threads.@threads for cell in system.places
            @inbounds result[cell, d] = u[cell, d] + march.change[cell]
        end
    end
    return result
end

# 첫 어림의 k, ε 또는 ω (`first_guess`)를 음해 식의 답으로 바꾼다. `sinks[칸]`은 사라지는 비율 (1/s)이다.
function march_scalar!(system::LinearSweep, field, first_guess, simulation, model::TurbulenceModel, dt::Real, sigma)
    nu, h = simulation.nu, simulation.grid.h
    sinks, change = model.march.sinks, model.march.change
    carrier = carrying_velocity(simulation.u, simulation.rotating_frame)
    Threads.@threads for number in eachindex(system.places)
        @inbounds begin
            cell = system.places[number]
            system.force[number] = (first_guess[cell] - field[cell]) * (1 / dt + transport_damping(model, cell, h, nu, sigma) + sinks[cell])
            diagonal = 1 / dt + sinks[cell]
            for e in 1:3, side in (-1, 1)
                neighbor = cell + side * unit_offset(e)
                coupling = 0.0
                if model.wall_distance[neighbor] >= 0 || field[neighbor] != 0
                    entering = -side * carrier[side > 0 ? neighbor : cell, e]
                    coupling = max(entering, 0.0) / h + (nu + (scalar_mixing(model, sigma, cell) + scalar_mixing(model, sigma, neighbor)) / 2) / h^2
                end
                system.couplings[side < 0 ? 2 * e - 1 : 2 * e, number] = coupling
                diagonal += coupling
            end
            system.diagonal[number] = diagonal
        end
    end
    solve_changes!(change, system)
    Threads.@threads for cell in system.places
        @inbounds first_guess[cell] = max(field[cell] + change[cell], MARCH_LARGEST_DROP * field[cell])
    end
    return first_guess
end
