# 103g. 조립품의 진동: 잘라 붙인 외팔보, 두 재료를 이은 막대의 정확한 해 (격자 3개), 흔들리는 응답, 눌러 이은 막대를 검사한다.
module Solid3DAssemblyBenchmark

using NuriGeometry
using NuriSolid3D
using Printf
using Test

const STEEL_PA, STEEL_DENSITY = 200e9, 7800.0
const ALUMINIUM_PA, ALUMINIUM_DENSITY = 70e9, 2700.0
const SIDE_M = 0.05
const ROOT_M, TIP_M = 0.3, 0.2

held(mesh, shape, face, components) = FixedSupport(face_quadrature(mesh, bounding_face(shape, face)), components, (0.0, 0.0, 0.0))

# V1. 외팔보 (길이 1, 단면 0.1 × 0.1 m)를 x = 0.4에서 잘라 서로 어긋난 격자로 붙인다. 기준: 자르지 않은 보의 같은 요소 해.
function cut_beam_error(h)
    steel = LinearElastic(STEEL_PA, 0.3; density_kg_m3=STEEL_DENSITY)
    whole = Box((0.5, 0.05, 0.05), (1.0, 0.1, 0.1))
    root = Box((0.2, 0.05, 0.05), (0.4, 0.1, 0.1))
    tip = Box((0.7, 0.05, 0.05), (0.6, 0.1, 0.1))
    whole_mesh = solid_mesh(whole, h)
    root_mesh = solid_mesh(root, h)
    tip_mesh = solid_mesh(tip, 0.8 * h; origin=(0.4 - 0.2 * h, -0.26 * h, -0.14 * h))
    reference = solve_modes(SolidProblem(whole_mesh, steel; supports=[held(whole_mesh, whole, "x_min", [1, 2, 3])]))
    parts = [SolidPart("root", SolidProblem(root_mesh, steel; supports=[held(root_mesh, root, "x_min", [1, 2, 3])])),
             SolidPart("tip", SolidProblem(tip_mesh, steel; allow_free=true))]
    joined = solve_modes(SolidAssembly(parts, [find_contact(parts, 1, 2; kind=:bonded, search_distance_m=0.02 * h)]))
    return maximum(abs.(joined.frequencies_hz ./ reference.frequencies_hz .- 1))
end

# 옆면이 미끄러지기만 하는 두 막대 (ν = 0)를 x = ROOT_M에서 잇는다. 왼쪽 끝은 고정, 오른쪽 끝에 힘 `force_n`.
function bar_parts(h, tip_material, force_n)
    steel = LinearElastic(STEEL_PA, 0.0; density_kg_m3=STEEL_DENSITY)
    root = Box((ROOT_M / 2, SIDE_M / 2, SIDE_M / 2), (ROOT_M, SIDE_M, SIDE_M))
    tip = Box((ROOT_M + TIP_M / 2, SIDE_M / 2, SIDE_M / 2), (TIP_M, SIDE_M, SIDE_M))
    sides(mesh, shape) = [held(mesh, shape, face, [axis]) for (face, axis) in (("y_min", 2), ("y_max", 2), ("z_min", 3), ("z_max", 3))]
    root_mesh = solid_mesh(root, h)
    tip_mesh = solid_mesh(tip, h)
    loads = force_n == 0 ? SurfaceLoad[] : [surface_load_from_force(face_quadrature(tip_mesh, bounding_face(tip, "x_max")), (force_n, 0.0, 0.0))]
    return [SolidPart("root", SolidProblem(root_mesh, steel; supports=vcat(sides(root_mesh, root), held(root_mesh, root, "x_min", [1, 2, 3])),
                                           penalty_factor=1e6)),
            SolidPart("tip", SolidProblem(tip_mesh, tip_material; supports=sides(tip_mesh, tip), loads=loads, penalty_factor=1e6))]
end

# 이은 막대의 정확한 진동수 (작은 것부터 3개). 이음은 단위 넓이의 강성이 ε인 스프링이고, ε = Inf면 완전히 붙은 것이다.
#     1 / (E₂ k₂ tan(k₂ L₂)) − tan(k₁ L₁) / (E₁ k₁) = 1 / ε,   k = ω / √(E/ρ).
# 분모를 없앤 식의 부호가 바뀌는 자리를 이분법으로 찾는다.
function exact_bar_frequencies(tip_pa, tip_density, stiffness_pa_m)
    function balance(frequency_hz)
        omega = 2 * pi * frequency_hz
        k1 = omega / sqrt(STEEL_PA / STEEL_DENSITY)
        k2 = omega / sqrt(tip_pa / tip_density)
        s1, c1 = sincos(k1 * ROOT_M)
        s2, c2 = sincos(k2 * TIP_M)
        return c1 * c2 * STEEL_PA * k1 - s1 * s2 * tip_pa * k2 - STEEL_PA * k1 * tip_pa * k2 * c1 * s2 / stiffness_pa_m
    end
    roots = Float64[]
    low = 1.0
    while length(roots) < 3
        high = low + 10.0
        if balance(low) * balance(high) < 0
            a, b = low, high
            for _ in 1:100
                middle = (a + b) / 2
                a, b = balance(a) * balance(middle) <= 0 ? (a, middle) : (middle, b)
            end
            push!(roots, (a + b) / 2)
        end
        low = high
    end
    return roots
end

largest_difference(modal, exact_hz) = maximum(abs.(modal.frequencies_hz ./ exact_hz .- 1))

@testset "103g. 조립품의 진동" begin
    # V1. 진동수 6개. 허용 1e-3 (모든 격자).
    beam_errors = [cut_beam_error(h) for h in (0.05, 0.04, 0.033)]
    @printf("SOLID3D_ASSEMBLY V1 cut_beam errors=%.2e,%.2e,%.2e\n", beam_errors...)
    @test all(<=(1e-3), beam_errors)

    # V2. 강철과 알루미늄 막대, 진동수 3개. total: 완전히 붙은 막대와의 차이 (마지막 1e-4).
    # mesh: 이음의 벌칙 강성을 넣은 정확한 해와의 차이. 관측 차수 3 이상 (Q2 이론 4차).
    aluminium = LinearElastic(ALUMINIUM_PA, 0.0; density_kg_m3=ALUMINIUM_DENSITY)
    sizes_m = SIDE_M ./ [1, 2, 3]
    bar_errors = map(sizes_m) do h
        parts = bar_parts(h, aluminium, 0.0)
        pair = find_contact(parts, 1, 2; kind=:bonded, search_distance_m=0.02 * h)
        modal = solve_modes(SolidAssembly(parts, [pair]); mode_count=3)
        return (total=largest_difference(modal, exact_bar_frequencies(ALUMINIUM_PA, ALUMINIUM_DENSITY, Inf)),
                mesh=largest_difference(modal, exact_bar_frequencies(ALUMINIUM_PA, ALUMINIUM_DENSITY, pair.stiffness_pa_m)))
    end
    mesh_errors = [error.mesh for error in bar_errors]
    orders = [log(mesh_errors[n] / mesh_errors[n + 1]) / log(sizes_m[n] / sizes_m[n + 1]) for n in 1:2]
    @printf("SOLID3D_ASSEMBLY V2 two_material_bar total=%.2e,%.2e,%.2e mesh=%.2e,%.2e,%.2e observed_order=%.2f,%.2f\n",
            [error.total for error in bar_errors]..., mesh_errors..., orders...)
    @test bar_errors[3].total <= 1e-4
    @test all(>=(3), orders)

    # V3. 같은 재료로 이은 막대의 끝을 흔드는 힘으로 당긴다 (감쇠비 0.02, 첫 공진의 0.5, 1, 2배).
    # 기준: 한 막대의 정확한 해 u(L) = Σ 2F / (ρ A L) / (ω_k² − ω² + 2iζω_k ω). 오차를 정적 변위와 그 진동수의 변위 가운데
    # 큰 값으로 나눈다. 허용 2e-3. 이음의 벌칙 강성이 진동수를 4e-5 바꾸고, 공진에서는 그것이 1/(2ζ)배로 커진다.
    damping_ratio = 0.02
    force_n = 1000.0
    length_m = ROOT_M + TIP_M
    natural(k) = (k - 0.5) * pi * sqrt(STEEL_PA / STEEL_DENSITY) / length_m
    exact_end(omega) = sum(2 * force_n / (STEEL_DENSITY * SIDE_M^2 * length_m) / complex(natural(k)^2 - omega^2, 2 * damping_ratio * natural(k) * omega)
                           for k in 200_000:-1:1)
    parts = bar_parts(SIDE_M / 2, LinearElastic(STEEL_PA, 0.0; density_kg_m3=STEEL_DENSITY), force_n)
    pair = find_contact(parts, 1, 2; kind=:bonded, search_distance_m=1e-4)
    first_hz = natural(1) / (2 * pi)
    response = solve_harmonic(SolidAssembly(parts, [pair]), (0.0, 4 * first_hz); damping_ratio=damping_ratio)
    response_errors = map((0.5, 1.0, 2.0)) do ratio
        exact_m = exact_end(ratio * natural(1))
        return abs(vibration_at(response, ratio * first_hz, (length_m, 0.02, 0.02))[1] - exact_m) / max(abs(exact_end(0.0)), abs(exact_m))
    end
    @printf("SOLID3D_ASSEMBLY V3 joined_bar_response errors=%.2e,%.2e,%.2e\n", response_errors...)
    @test all(<=(2e-3), response_errors)

    # V4. 붙이지 않고 눌러 이은 막대 (1 MPa). 기준: 접촉의 벌칙 강성을 넣은 정확한 해. 허용 1e-4.
    pressed_parts = bar_parts(SIDE_M / 2, aluminium, -1e6 * SIDE_M^2)
    pressed_pair = find_contact(pressed_parts, 1, 2; search_distance_m=1e-3)
    state = solve_contact(pressed_parts, [pressed_pair])
    pressed = solve_modes(SolidAssembly(pressed_parts, [pressed_pair]; contact_state=state); mode_count=3)
    pressed_error = largest_difference(pressed, exact_bar_frequencies(ALUMINIUM_PA, ALUMINIUM_DENSITY, pressed_pair.stiffness_pa_m))
    joint_error = largest_difference(pressed, exact_bar_frequencies(ALUMINIUM_PA, ALUMINIUM_DENSITY, Inf))
    @printf("SOLID3D_ASSEMBLY V4 pressed_bar error=%.2e (joint softness %.2e)\n", pressed_error, joint_error)
    @test pressed_error <= 1e-4
end

end
