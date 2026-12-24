# 구조 해석 툴의 기본 예제 (examples/structural_tutorials)를 풀어 CalculiX의 값 (benchmarks/calculix/structural_tutorials/references.toml)과 견주는 틀.
# 점의 변위와 응력은 그 예제의 같은 종류 가운데 가장 큰 값에, 진동수와 좌굴 하중 계수는 자기 값에 견준 차이를 잰다 (도는 물체는 `compare_result`).
module StructuralTutorials

using NuriCore
using NuriHeat3D
using NuriSolid3D
using NuriThin3D
using Printf
using TOML

const ROOT = normpath(joinpath(@__DIR__, ".."))
const CASE_FOLDER = joinpath(ROOT, "examples", "structural_tutorials")
const REFERENCES = TOML.parsefile(joinpath(@__DIR__, "calculix", "structural_tutorials", "references.toml"))

# 예제마다 허용하는 차이. 뒤의 참은 몇 초 안에 끝나서 `bench_solid3d_tutorials.jl`에서도 푼다는 뜻이다. 나머지는 `long_structural_tutorials.jl`에서 푼다.
const TOLERANCES = [
    "box_static" => (3e-3, true),
    "box_frequency" => (2e-3, true),
    "cantilever_face_load" => (3e-3, true),
    "cantilever_node_load" => (4e-3, true),
    "cantilever_prescribed" => (4e-3, true),
    "cantilever_circle" => (3e-3, true),
    "cantilever_pipe" => (2e-3, true),
    "cantilever_rectangle" => (1e-3, true),
    "selfweight_cantilever" => (1e-3, true),
    "flexural_buckling" => (4e-3, true),
    "plate_buckling" => (6e-3, false),
    # 요소를 웹과 플랜지가 만나는 자리의 두께만큼 잘게 나눠야 정확하다. 이 크기에서도 4.6% 크다.
    "lateral_torsional_buckling" => (0.05, false),
    # 받친 선의 둘레가 이론에서 무한히 무르므로 두 툴의 값이 모두 격자에 따라 바뀐다 (CalculiX도 2.3%).
    "beam_frequency" => (0.03, true),
    "clamped_beam_frequency" => (5e-3, true),
    "rotating_disc" => (8e-3, true),
    "rotating_ring" => (0.04, false),
    "pipe_pressure" => (0.012, true),
    "plate_with_hole" => (0.012, false),
    "shaft_with_shoulder" => (0.05, false),
    "ellipse_torsion" => (6e-3, true),
    "tube_torque" => (4e-3, true),
    "hinged_beam_pressure" => (2e-3, true),
    "cone_edge_force" => (0.012, false),
    "square_tube_twist" => (0.02, true),
    "two_material_rod" => (8e-3, true),
    "five_material_beam" => (6e-3, true),
    "thermomech_bimetal" => (2e-3, true),
    "bent_rod_squeeze" => (0.025, false),
    # 요소 크기 0.005에서 1.8%다. 하중 단계가 많아서 오래 걸린다.
    "plastic_plate_with_hole" => (0.03, false),
    # 두 부품이 닿지 않는 예제다.
    "half_cylinder_and_box" => (0.02, true),
    # 다른 툴의 예제가 아니라 크게 움직이는 접촉의 확인용이다.
    "beam_over_cylinder" => (5e-3, false),
    "loaded_beam_frequency" => (6e-3, true),
    "notched_angle_bend" => (4e-3, true),
    "thin_plate_pull" => (2e-3, true),
    # 전단력의 차이다. CalculiX가 표면의 응력에서 재므로 1.5% 크다. Nuri는 정확한 값과 0.1% 안이다.
    "section_print" => (0.018, true),
    "rotor" => (4e-3, true),
    "nafems_le1" => (0.02, false),
    "nafems_le10" => (0.02, false),
    "nafems_le11" => (0.01, true),
    "nafems_fv32" => (5e-4, true),
    "nafems_fv52" => (0.01, true),
    "crane_truss" => (1e-5, true),
    # CalculiX의 둥근 보 요소는 단면이 1 % 작다. 네모 단면으로 바꾸면 두 툴이 0.07 % 안에서 같다.
    "crane_frame" => (0.012, true),
    "slender_beams" => (3e-3, true),
    "rc_wall_2d" => (3e-3, true),
    # 이론값과는 0.2 % 안에서 같다 (NuriThin3D의 시험). CalculiX의 층은 두께 방향으로 2점만 보아 콘크리트의 응력이 5 % 작다.
    "rc_cantilever" => (0.055, true),
    "wrinkled_sheet" => (0.03, true),
    "crossed_tubes" => (0.01, true),
]

const STRESS_INDEX = Dict("xx" => (1, 1), "yy" => (2, 2), "zz" => (3, 3), "xy" => (1, 2), "yz" => (2, 3), "zx" => (3, 1))

function point_component(point::PointValues, key)
    if key == "mises"
        return point.von_mises_pa
    elseif startswith(key, "u")
        return point.displacement_m[findfirst(key[end], "xyz")]
    end
    return point.stress_pa[STRESS_INDEX[key]...]
end

# 막대와 껍질의 점: 변위 (`ux`), 회전 (`rx`), 껍질의 응력 (`2t_xx`: 둘째 층의 법선 쪽 면. `b`는 반대쪽 면).
function point_component(point::ThinPointValues, key)
    if occursin('_', key)
        layer, component = split(key, '_')
        return point.layers[parse(Int, layer[1:(end - 1)])][layer[end] == 't' ? 1 : 2][STRESS_INDEX[component]...]
    end
    return (startswith(key, "r") ? point.rotation_rad : point.displacement_m)[findfirst(key[end], "xyz")]
end

"""
    compare_tutorial(name; overrides=Dict()) -> Vector{(양의 이름, Nuri 값, 기준 값, 상대 차이)}

`overrides`는 케이스의 표에 덮어쓸 값이다 (예: `Dict("mesh" => Dict("element_size" => 0.1))`).
"""
function compare_tutorial(name::AbstractString; overrides=Dict{String, Any}())
    case = load_case(joinpath(CASE_FOLDER, name * ".toml"))
    params = merge(case.params, Dict(table => merge(get(case.params, table, Dict{String, Any}()), values) for (table, values) in overrides))
    result = cd(() -> run_case(NuriCore.Case(case.name, case.solver, params)), ROOT)
    return compare_result(result, REFERENCES[name])
end

# 단면의 값. 함께 묶은 것은 그 가운데 가장 큰 값에 견준다.
const SECTION_ROWS = [("area",) => (:area_m2,), ("normal_force", "shear_force") => (:normal_force_n, :shear_force_n),
                      ("bending", "torsion") => (:bending_n_m, :torsion_n_m)]

function compare_result(result, reference)
    rows = Tuple{String, Float64, Float64, Float64}[]
    # 도는 물체의 진동수는 임계 속도에서 0이 되므로, 도는 빠르기보다 작은 값은 도는 빠르기에 견준다.
    is_rotating = result isa ModalCaseResult && result.modal.rotating !== nothing
    floor_size = is_rotating ? abs(result.modal.rotating.speed_rad_s) / (2 * pi) : 0.0
    for (key, values) in (("frequencies", tutorial_frequencies(result)), ("load_factors", tutorial_load_factors(result)))
        for (index, expected) in enumerate(get(reference, key, Float64[]))
            push!(rows, ("$(key)[$(index)]", values[index], expected, abs(values[index] - expected) / max(abs(expected), floor_size)))
        end
    end
    points = get(reference, "points", Dict{String, Any}())
    kind(key) = startswith(key, "u") ? "u" : startswith(key, "r") ? "r" : "stress"
    entries = [(point_name, key, expected) for (point_name, table) in points for (key, expected) in table if key != "position"]
    for (point_name, key, expected) in sort(entries)
        point = only(filter(candidate -> candidate.name == point_name, result.points))
        if !all(isapprox.(point.position_m, Tuple(points[point_name]["position"]); atol=1e-7))
            throw(ArgumentError("point $(point_name) is not where the reference was measured"))
        end
        scale = maximum(abs(other[3]) for other in entries if kind(other[2]) == kind(key))
        value = point_component(point, key)
        push!(rows, ("$(point_name).$(key)", value, expected, abs(value - expected) / scale))
    end
    for (section_name, table) in get(reference, "sections", Dict{String, Any}())
        section = only(filter(candidate -> candidate.name == section_name, result.sections))
        for (keys, property_names) in SECTION_ROWS
            scale = maximum(abs(table[key]) for key in keys)
            append!(rows, [("$(section_name).$(key)", getproperty(section, property), table[key], abs(getproperty(section, property) - table[key]) / scale)
                           for (key, property) in zip(keys, property_names)])
        end
    end
    return rows
end

tutorial_frequencies(result) = result isa ModalCaseResult ? result.modal.frequencies_hz : Float64[]
tutorial_load_factors(result) = result isa StaticResult && result.buckling !== nothing ? result.buckling.load_factors : Float64[]

function print_comparison(name, rows, seconds)
    for (quantity, value, expected, difference) in rows
        @printf("STRUCTURAL %-28s %-18s nuri=%.6g ccx=%.6g diff=%.2e\n", name, quantity, value, expected, difference)
    end
    @printf("STRUCTURAL %-28s max_diff=%.2e time=%.1fs\n", name, maximum(last, rows), seconds)
end

# 예제를 차례로 풀고 (이름, 가장 큰 차이, 허용 차이)를 돌려준다.
function run_tutorials(; is_quick::Bool)
    return map(filter(entry -> entry[2][2] == is_quick, TOLERANCES)) do (name, (tolerance, _))
        seconds = @elapsed rows = compare_tutorial(name)
        print_comparison(name, rows, seconds)
        return name, maximum(last, rows), tolerance
    end
end

end
