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
            weight = face_interpolation_weight(mesh, f)
            value = weight * simulation.pressure[lower] + (1 - weight) * simulation.pressure[upper]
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
            value, _ = boundary_face_value(condition, inside_value, mesh.face_center[f], axis, sqrt(mesh.face_area[f]), simulation.time)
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
            pressure = weight * simulation.pressure[lower_cell] + (1 - weight) * simulation.pressure[upper_cell]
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
            value, has_wall = boundary_face_value(condition, inside_value, mesh.face_center[f], axis, sqrt(mesh.face_area[f]), simulation.time)
            outward_flux = outward * simulation.face_velocity[f] * area
            for d in 1:3
                momentum = outward_flux * value[d]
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
필드: `times`, `forces` (N). `torques`는 비어 있다 (도는 몸은 옥트리에서 풀지 않는다).
"""
mutable struct OctreeForceRecorder
    inside::Vector{Bool}
    times::Vector{Float64}
    forces::Vector{NTuple{3, Float64}}
    surface_times::Vector{Float64}
    surface_forces::Vector{NTuple{3, Float64}}
    torques::Vector{Float64}
    previous_time::Float64
    previous_momentum::NTuple{3, Float64}
    previous_transport::NTuple{3, Float64}
end

function OctreeForceRecorder(simulation::OctreeFlowSimulation, lower, upper)
    inside = cells_in_box(simulation.mesh, lower, upper)
    transport, _ = octree_flux_force(simulation, inside)
    return OctreeForceRecorder(inside, Float64[], NTuple{3, Float64}[], Float64[], NTuple{3, Float64}[], Float64[],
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

"""
    run_transient!(simulation::OctreeFlowSimulation; end_time, recorder=nothing, monitor=nothing, monitor_every=100)

균일 격자 `run_transient!`와 같다 (마지막 단계도 줄이지 않는다).
"""
function run_transient!(simulation::OctreeFlowSimulation; end_time::Real, recorder=nothing, monitor=nothing,
                        monitor_every::Integer=100)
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
