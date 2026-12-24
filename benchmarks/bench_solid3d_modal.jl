# 103c. 고유 진동: 상자의 정확한 해 (격자 3개), 누르는 하중을 받는 기둥의 보 이론, 구멍 뚫린 판과 겹쳐 이은 판의 CalculiX를 검사한다.
module Solid3DModalBenchmark

using NuriCore
using NuriGeometry
using NuriSolid3D
using Printf
using Test

const STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)

# V1의 정확한 해. 여섯 면의 법선 변위만 0인 상자 (a, b, c)에서 파수 벡터 κ = π (m/a, n/b, p/c)마다
# 압축파 ω = c_P |κ| 하나와 전단파 ω = c_S |κ| (0이 아닌 성분이 3개면 둘, 2개면 하나, 1개면 없음)가 있다.
function box_frequencies(sides, count)
    shear_speed = sqrt(STEEL.shear_modulus_pa / STEEL.density_kg_m3)
    pressure_speed = sqrt((STEEL.lame_lambda_pa + 2 * STEEL.shear_modulus_pa) / STEEL.density_kg_m3)
    frequencies = Float64[]
    for m in 0:6, n in 0:6, p in 0:6
        nonzero = (m > 0) + (n > 0) + (p > 0)
        if nonzero == 0
            continue
        end
        wave_number = sqrt((m / sides[1])^2 + (n / sides[2])^2 + (p / sides[3])^2) / 2
        push!(frequencies, pressure_speed * wave_number)
        append!(frequencies, fill(shear_speed * wave_number, nonzero - 1))
    end
    return sort(frequencies)[1:count]
end

function roller_box(sides, h)
    box = Box(sides ./ 2, sides)
    # 격자를 형상에서 0.35 h 어긋나게 놓아 모든 표면 요소를 자른다.
    mesh = solid_mesh(box, h; origin=(-0.35 * h, -0.35 * h, -0.35 * h))
    names = ("x_min", "x_max", "y_min", "y_max", "z_min", "z_max")
    supports = [FixedSupport(face_quadrature(mesh, bounding_face(box, name)), [(k + 1) ÷ 2], (0.0, 0.0, 0.0))
                for (k, name) in enumerate(names)]
    return SolidProblem(mesh, STEEL; supports=supports)
end

# 고정-자유 기둥 (z 방향)의 끝을 force_n으로 누른 상태의 첫 진동수와 좌굴 하중 계수의 기준 상태
function column_state(force_n)
    column = Box((0.025, 0.015, 0.5), (0.05, 0.03, 1.0))
    mesh = solid_mesh(column, 0.025)
    support = FixedSupport(face_quadrature(mesh, bounding_face(column, "z_min")), [1, 2, 3], (0.0, 0.0, 0.0))
    load = surface_load_from_force(face_quadrature(mesh, bounding_face(column, "z_max")), (0.0, 0.0, -force_n))
    state, _ = solve_linear(SolidProblem(mesh, STEEL; supports=[support], loads=[load]))
    return state
end

first_frequency(state) = solve_modes(state.problem; mode_count=1, loaded_state=state).frequencies_hz[1]

function plate_frequencies(shape, mesh; pull_pa=0.0, is_free=false)
    supports = FixedSupport[]
    if !is_free
        push!(supports, FixedSupport(face_quadrature(mesh, bounding_face(shape, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0)))
    end
    loads = [surface_load_from_pressure(face_quadrature(mesh, bounding_face(shape, "x_max")), -pull_pa)]
    problem = SolidProblem(mesh, STEEL; supports=supports, loads=loads, allow_free=is_free)
    state = pull_pa == 0 ? nothing : solve_linear(problem)[1]
    return solve_modes(problem; mode_count=6, loaded_state=state)
end

# 겹쳐 이은 판 두 장의 z = 0 끝을 고정하고, 다른 끝을 pull_n으로 당긴 채 구한 진동수 6개
function lap_joint_frequencies(pull_n)
    table(; values...) = Dict{String, Any}(string(key) => value for (key, value) in values)
    lower, upper = "solid #37", "solid #386"
    params = table(geometry=table(step=joinpath(@__DIR__, "..", "examples", "step", "lap_joint.step")),
                   material=table(youngs_modulus=200e9, poisson_ratio=0.3, density=7800.0), fixed=Any[table(part=lower, faces=[5])])
    if pull_n != 0
        params["load"] = Any[table(part=upper, faces=[12], force=[0.0, 0.0, pull_n])]
    end
    return run_solid3d_modal_case(NuriCore.Case("lap_joint", "solid3d_modal", params)).modal.frequencies_hz
end

@testset "103c. 3D 고유 진동" begin
    # V1. 법선만 잡은 상자 1 × 0.8 × 0.6 m의 진동수 10개. 허용: 가장 고운 격자 2e-4, 관측 차수 3 이상 (Q2 이론 4차).
    sides = (1.0, 0.8, 0.6)
    exact = box_frequencies(sides, 10)
    sizes_m = [0.2, 0.1, 0.07]
    errors = [maximum(abs.(solve_modes(roller_box(sides, h); mode_count=10).frequencies_hz ./ exact .- 1)) for h in sizes_m]
    orders = [log(errors[n] / errors[n + 1]) / log(sizes_m[n] / sizes_m[n + 1]) for n in 1:2]
    @printf("SOLID3D_MODAL V1 roller_box errors=%.2e,%.2e,%.2e observed_order=%.2f,%.2f\n", errors..., orders...)
    @test errors[3] <= 2e-4
    @test all(>=(3), orders)

    # V2. 누르는 힘 P를 받는 고정-자유 기둥. 기준: 보 이론 EI w'''' + P w'' = ρA ω² w의 특성 방정식의 수치 해 (배정밀도).
    # 힘의 방향은 변하지 않는다. (P / P_cr, (ω/ω₀)²). P_cr은 같은 격자의 선형 좌굴 하중이다. 허용 차이 2e-3.
    unit_state = column_state(1.0)
    critical_n = linear_buckling(unit_state).load_factors[1]
    unloaded_hz = first_frequency(unit_state)
    for (ratio, expected) in ((0.25, 0.7641255), (0.5, 0.5196414), (0.9, 0.1075883))
        squared = (first_frequency(column_state(ratio * critical_n)) / unloaded_hz)^2
        @printf("SOLID3D_MODAL V2 P/Pcr=%.2f (w/w0)^2=%.5f (ref %.5f)\n", ratio, squared, expected)
        @test squared ≈ expected atol = 2e-3
    end

    # V3. 구멍 뚫린 STEP 판 (요소 5 mm). 기준: CalculiX C3D10, 구멍 벽 요소 0.6 mm (`benchmarks/calculix/solid3d_modal/`).
    # 허용 상대 차이 2e-3. CalculiX도 요소를 줄일 때 아직 0.2~0.3% 내려가는 중이다.
    plate = shape_from_table(Dict{String, Any}("step" => joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step")))
    mesh = solid_mesh(plate, 0.005)
    references = [
        ("clamped", 0.0, false, [789.4203, 2719.659, 3811.705, 4949.595, 9068.663, 11768.71]),
        ("free", 0.0, true, [4801.938, 4850.239, 10592.29, 12643.58, 13065.08, 16223.35]),
        ("pulled_100MPa", 100e6, false, [880.1904, 2737.669, 3826.397, 5052.679, 9117.743, 11781.07]),
        ("pushed_100MPa", -100e6, false, [682.7943, 2701.484, 3796.914, 4844.009, 9019.183, 11756.30]),
    ]
    for (name, pull_pa, is_free, reference_hz) in references
        result = plate_frequencies(plate, mesh; pull_pa=pull_pa, is_free=is_free)
        largest = maximum(abs.(result.frequencies_hz ./ reference_hz .- 1))
        @printf("SOLID3D_MODAL V3 %s max_rel_difference=%.2e rigid_modes=%d\n", name, largest, result.rigid_mode_count)
        @test largest <= 2e-3
        @test result.rigid_mode_count == (is_free ? 6 : 0)
    end

    # V4. 겹쳐 붙인 얇은 판 두 장 (조립품, 자동 요소 1.5 mm). 기준: 절점을 함께 쓰는 CalculiX C3D10, 요소 1 mm (`benchmarks/calculix/solid3d_lap_joint/`).
    # 허용 상대 차이는 하중이 없으면 2e-3, 당기면 5e-3이다. 조립품은 당긴 응력만 강성에 넣고, 휘어진 모양은 넣지 않는다 (CalculiX는 둘 다 넣는다).
    for (name, pull_n, tolerance, reference_hz) in (("lap_joint", 0.0, 2e-3, [48.38519, 353.0922, 417.3955, 865.2189, 1156.951, 1311.810]),
                                                    ("lap_joint_pulled_200N", 200.0, 5e-3, [61.93631, 370.0187, 418.9555, 883.4984, 1162.392, 1310.523]))
        found_hz = lap_joint_frequencies(pull_n)
        largest = maximum(abs.(found_hz ./ reference_hz .- 1))
        @printf("SOLID3D_MODAL V4 %s max_rel_difference=%.2e\n", name, largest)
        @test largest <= tolerance
    end
end

end
