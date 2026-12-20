# 옥트리 격자 결과 읽기: 점 보간과 검사 체적 힘 (작업 107).

"""
    velocity_at(simulation::OctreeFlowSimulation, point) -> NTuple{3, Float64}

점의 속도 (m/s): 담는 칸의 값 + Green–Gauss 기울기 · (x − x_c) (칸 안 1차 재구성).
"""
function velocity_at(simulation::OctreeFlowSimulation, point)
    c = locate_cell(simulation.mesh, point)
    gradient = single_cell_gradient(simulation, simulation.u, c)
    offset = ntuple(e -> point[e] - simulation.mesh.centers[c][e], 3)
    return ntuple(d -> simulation.u[c, d] + sum(gradient[d, e] * offset[e] for e in 1:3), 3)
end

"""
    pressure_at(simulation::OctreeFlowSimulation, point) -> Float64

점의 운동학 압력 p/ρ (m²/s²): 칸 값 + 기울기 재구성 (경계 면은 ∂p/∂n = 0).
"""
function pressure_at(simulation::OctreeFlowSimulation, point)
    mesh = simulation.mesh
    c = locate_cell(mesh, point)
    gradient = zeros(3)
    for (f, side) in mesh.cell_faces[c]
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        axis = mesh.face_axis[f]
        if lower != 0 && upper != 0
            value = octree_pressure_trace(mesh,simulation.poisson.transitions,simulation.pressure,f)
        else
            value = simulation.pressure[c]
        end
        gradient[axis] += side * value * mesh.face_area[f]
    end
    gradient ./= mesh.volumes[c]
    return simulation.pressure[c] + sum(gradient[e] * (point[e] - mesh.centers[c][e]) for e in 1:3)
end

# 칸 하나의 속도 Green–Gauss 기울기 (3 × 3, [성분, 방향]).
function single_cell_gradient(simulation::OctreeFlowSimulation, field, c::Integer)
    mesh = simulation.mesh
    gradient = zeros(3, 3)
    for (f, side) in mesh.cell_faces[c]
        axis = mesh.face_axis[f]
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        if lower != 0 && upper != 0
            weight = face_interpolation_weight(mesh, f)
            for d in 1:3
                gradient[d, axis] += side * (weight * field[lower, d] + (1 - weight) * field[upper, d]) * mesh.face_area[f]
            end
        else
            inside, condition, outward = boundary_face_info(simulation, f)
            inside_value = (field[inside, 1], field[inside, 2], field[inside, 3])
            value, _, _ = octree_face_data(simulation,condition,inside_value,f,simulation.time)
            for d in 1:3
                gradient[d, axis] += side * value[d] * mesh.face_area[f]
            end
        end
    end
    return gradient ./ mesh.volumes[c]
end

"""
    control_volume_force(simulation::OctreeFlowSimulation, lower, upper) -> NTuple{3, Float64}

정상 상태에서 상자 안 몸이 받는 힘 (N). 상자는 중심이 [lower, upper] 안인 칸들의 합집합이고,
그 둘레 면 (안 칸과 바깥 칸 사이, 또는 안 칸의 영역 경계 면)에서 운동량 플럭스를 더한다:

    F = −ρ Σ_f [ (u_f A_f) u_f* + p_f A_f n − ν A_f ∂u/∂n ]

n은 상자 바깥 법선, u_f는 면 수직 속도 (운동량 수지와 같은 값), u_f*와 p_f는 면의 거리 가중 보간값,
∂u/∂n은 두 칸 차이 / 거리다. 영역 경계 면은 경계 조건 값을 쓴다. 비정상 흐름에서는 시간 평균에만 쓴다.
"""
function control_volume_force(simulation::OctreeFlowSimulation, lower, upper)
    inside = cells_in_box(simulation.mesh, lower, upper)
    transport, pressure = octree_flux_force(simulation, inside)
    return ntuple(d -> transport[d] + pressure[d], 3)
end

# 중심이 상자 안인 칸 표시.
cells_in_box(mesh::OctreeFlowMesh, lower, upper) = [all(lower[a] <= mesh.centers[c][a] <= upper[a] for a in 1:3) for c in 1:cell_count(mesh)]

# 상자 둘레 면의 운동량 플럭스: (수송 + 점성 몫, 압력 몫) (N).
function octree_flux_force(simulation::OctreeFlowSimulation, inside)
    mesh = simulation.mesh
    force = zeros(3)
    pressure_force = zeros(3)
    nu = simulation.nu
    # 점성 응력 ν(∂u_d/∂x_n + ∂u_n/∂x_d)의 둘째 항에 쓸 칸 기울기 (Green–Gauss).
    gradient = cell_gradients!(simulation.gradient, simulation, simulation.u)
    for f in 1:face_count(mesh)
        lower_cell = mesh.face_lower[f]
        upper_cell = mesh.face_upper[f]
        axis = mesh.face_axis[f]
        area = mesh.face_area[f]
        if lower_cell != 0 && upper_cell != 0
            lower_inside = inside[lower_cell]
            upper_inside = inside[upper_cell]
            if lower_inside == upper_inside
                continue
            end
            outward = lower_inside ? 1 : -1
            weight = face_interpolation_weight(mesh, f)
            pressure = octree_pressure_trace(mesh,simulation.poisson.transitions,simulation.pressure,f)
            outward_flux = outward * simulation.face_velocity[f] * area
            for d in 1:3
                value = weight * simulation.u[lower_cell, d] + (1 - weight) * simulation.u[upper_cell, d]
                normal_derivative = outward * (simulation.u[upper_cell, d] - simulation.u[lower_cell, d]) / mesh.face_distance[f]
                # 전치 항 ∂u_n/∂x_d n_n: 두 칸 기울기의 보간
                transpose_derivative = outward * (weight * gradient[lower_cell, axis, d] + (1 - weight) * gradient[upper_cell, axis, d])
                momentum = outward_flux * value - nu * area * (normal_derivative + transpose_derivative)
                if d == axis
                    pressure_force[d] -= outward * pressure * area
                end
                force[d] -= momentum
            end
        else
            cell, condition, outward = boundary_face_info(simulation, f)
            if !inside[cell]
                continue
            end
            inside_value = (simulation.u[cell, 1], simulation.u[cell, 2], simulation.u[cell, 3])
            value, has_wall, variance = octree_face_data(simulation,condition,inside_value,f,simulation.time)
            outward_flux = outward * simulation.face_velocity[f] * area
            for d in 1:3
                momentum = outward_flux * value[d]
                if d == axis && variance != 0.0
                    momentum += outward * area * variance
                end
                if has_wall
                    momentum -= nu * area * (value[d] - simulation.u[cell, d]) / mesh.face_distance[f]
                end
                if d == axis
                    pressure_force[d] -= outward * simulation.pressure[cell] * area
                end
                force[d] -= momentum
            end
        end
    end
    rho = simulation.density
    return ((rho * force[1], rho * force[2], rho * force[3]), (rho * pressure_force[1], rho * pressure_force[2], rho * pressure_force[3]))
end

"""
    OctreeForceRecorder(simulation, lower, upper)

옥트리 격자의 비정상 힘 기록 (균일 격자 `TransientForceRecorder`와 같은 식, 정지한 몸):

    F(tⁿ⁺¹ᐟ²) = ½ (Tⁿ + Tⁿ⁺¹) + Pⁿ⁺¹ − (Mⁿ⁺¹ − Mⁿ)/dt

T는 상자 둘레 수송·점성 몫, P는 이번 단계 압력 몫, M = ρ Σ V_c u_c는 상자 안 운동량이다.
필드: `times`, `forces` (N).
"""
mutable struct OctreeForceRecorder
    inside::Vector{Bool}
    times::Vector{Float64}
    forces::Vector{NTuple{3, Float64}}
    surface_times::Vector{Float64}
    surface_forces::Vector{NTuple{3, Float64}}
    previous_time::Float64
    previous_momentum::NTuple{3, Float64}
    previous_transport::NTuple{3, Float64}
end

function OctreeForceRecorder(simulation::OctreeFlowSimulation, lower, upper)
    inside = cells_in_box(simulation.mesh, lower, upper)
    transport, _ = octree_flux_force(simulation, inside)
    return OctreeForceRecorder(inside, Float64[], NTuple{3, Float64}[], Float64[], NTuple{3, Float64}[],
                               simulation.time, octree_box_momentum(simulation, inside), transport)
end

function octree_box_momentum(simulation::OctreeFlowSimulation, inside)
    total = zeros(3)
    for c in eachindex(inside)
        if inside[c]
            for d in 1:3
                total[d] += simulation.mesh.volumes[c] * simulation.u[c, d]
            end
        end
    end
    rho = simulation.density
    return (rho * total[1], rho * total[2], rho * total[3])
end

function record_force!(recorder::OctreeForceRecorder, simulation::OctreeFlowSimulation)
    momentum = octree_box_momentum(simulation, recorder.inside)
    transport, pressure = octree_flux_force(simulation, recorder.inside)
    dt = simulation.time - recorder.previous_time
    force = ntuple(3) do a
        (transport[a] + recorder.previous_transport[a]) / 2 + pressure[a] - (momentum[a] - recorder.previous_momentum[a]) / dt
    end
    push!(recorder.times, recorder.previous_time + dt / 2)
    push!(recorder.forces, force)
    recorder.previous_time = simulation.time
    recorder.previous_momentum = momentum
    recorder.previous_transport = transport
    return recorder
end

# 물체가 계산 영역을 관통하면 양쪽 끝의 완전히 막힌 면은 유체 압력을 받지 않는다.
# 축마다 막힌 면적이 닫히는 경우에만 제외한다. 한쪽 접촉처럼 압력 기준을
# 따로 정해야 하는 경우에는 기존 수지를 유지한다. 옥트리 면적비는 4의 거듭제곱이다.
function closed_dry_axes(simulation, inside)
    mesh = simulation.mesh
    unit_area = minimum(mesh.face_area)
    balance = zeros(Int, 3)
    for f in eachindex(mesh.face_boundary)
        if mesh.face_boundary[f] != 0 && iszero(simulation.face_fraction[f])
            lo, hi = mesh.face_lower[f], mesh.face_upper[f]
            if inside[max(lo, hi)]
                units = round(Int, mesh.face_area[f] / unit_area)
                balance[mesh.face_axis[f]] += lo == 0 ? -units : units
            end
        end
    end
    return ntuple(d -> iszero(balance[d]), 3)
end

"""
    HeunOctreeRecorder(simulation, lower, upper)

정지한 몸의 한 단계 운동량 수지에서 힘을 계산한다. 매 단계 직후 한 번 기록한다.

    F = ρ Σ V [½(rⁿ + r*) − (uⁿ⁺¹ − uⁿ)/dt] − ρ Σ A n (½φ₁ + φ₂)_f/dt

r은 실제 대류·확산 우변이다. 칸 합에서 내부 면은 상쇄된다. 예측 투영의 절반과
보정 투영 전체가 최종 속도에 남는다. 검사 체적은 몸과 전이층을 모두 감싸야 한다.
양 끝의 완전 고체 면적이 일치하는 축에서는 그 면의 압력 하중을 제외한다.
필드: `times`, `forces` (N).
"""
mutable struct HeunOctreeRecorder
    inside::Vector{Bool}
    times::Vector{Float64}
    forces::Vector{NTuple{3, Float64}}
    surface_times::Vector{Float64}
    surface_forces::Vector{NTuple{3, Float64}}
    previous_time::Float64
    previous_step::Int
    intervals::Vector{Float64}
    iterations::Vector{Int}
end

function HeunOctreeRecorder(simulation::OctreeFlowSimulation, lower, upper)
    inside = cells_in_box(simulation.mesh, lower, upper)
    return HeunOctreeRecorder(inside, Float64[], NTuple{3, Float64}[], Float64[], NTuple{3, Float64}[],
                               simulation.time, simulation.steps, Float64[], Int[])
end

# 예측과 보정에서 더한 운동학 압력 충격량의 합 (m²/s).
function heun_impulse(simulation, cell)
    return 0.5 * simulation.potential_predictor[cell] + simulation.potential_corrector[cell]
end

function record_force!(recorder::HeunOctreeRecorder, simulation::OctreeFlowSimulation)
    if simulation.steps != recorder.previous_step + 1
        throw(ArgumentError("record each octree step exactly once"))
    end
    mesh = simulation.mesh
    dt = simulation.last_dt
    inside = recorder.inside
    dry_closed = closed_dry_axes(simulation, inside)
    total = zeros(3)
    for cell in eachindex(inside)
        if !inside[cell]
            continue
        end
        for axis in 1:3
            change = (simulation.u[cell, axis] - simulation.u_start[cell, axis]) / dt
            total[axis] += mesh.volumes[cell] * (simulation.heun_rhs[cell, axis] - change)
        end
    end
    # 영역 벽에서는 압력의 법선 기울기가 0이므로 안쪽 값을 쓴다.
    for face in 1:face_count(mesh)
        lower = mesh.face_lower[face]
        upper = mesh.face_upper[face]
        lower_inside = lower != 0 && inside[lower]
        upper_inside = upper != 0 && inside[upper]
        if lower_inside == upper_inside
            continue
        end
        if lower == 0 || upper == 0
            if dry_closed[mesh.face_axis[face]] && iszero(simulation.face_fraction[face])
                continue
            end
            impulse = heun_impulse(simulation, max(lower, upper))
        elseif simulation.poisson.transitions!==nothing && haskey(simulation.poisson.transitions,face)
            groups = simulation.poisson.transitions
            impulse = 0.5*octree_pressure_trace(mesh,groups,simulation.potential_predictor,face) +
                      octree_pressure_trace(mesh,groups,simulation.potential_corrector,face)
        else
            weight = face_interpolation_weight(mesh, face)
            impulse = weight * heun_impulse(simulation, lower) + (1 - weight) * heun_impulse(simulation, upper)
        end
        outward = lower_inside ? 1 : -1
        total[mesh.face_axis[face]] -= outward * mesh.face_area[face] * impulse / dt
    end
    force = ntuple(axis -> total[axis] * simulation.density, 3)
    push!(recorder.times, recorder.previous_time + dt / 2)
    push!(recorder.forces, force)
    push!(recorder.intervals, dt)
    push!(recorder.iterations, simulation.last_poisson_iterations)
    recorder.previous_time = simulation.time
    recorder.previous_step = simulation.steps
    return recorder
end

"""
    run_transient!(simulation::OctreeFlowSimulation; end_time, recorder=nothing, monitor=nothing, monitor_every=100)

균일 격자 `run_transient!`와 같다 (마지막 단계도 줄이지 않는다).
"""
function run_transient!(simulation::OctreeFlowSimulation; end_time::Real, recorder=nothing, monitor=nothing,
                        monitor_every::Integer=100)
    if !isfinite(end_time) || end_time < 0 || monitor_every < 1
        throw(ArgumentError("transient analysis needs a finite nonnegative end time and a positive monitor interval"))
    end
    while simulation.time < end_time - 1e-12 * max(1.0, end_time)
        step!(simulation; dt=stable_time_step(simulation))
        if recorder !== nothing
            record_force!(recorder, simulation)
        end
        if monitor !== nothing && simulation.steps % monitor_every == 0
            monitor(simulation)
        end
    end
    return (time=simulation.time, steps=simulation.steps)
end
