# 150, 151, 154, 156. CAD 만들기: 부품 9개의 부피를 손 계산과 비교하고, 치수를 100번 바꿔도 면 이름이 맞는 자리에 있는지 본다.
# 형상 엔진 (OpenCASCADE)은 저장소에 없다. 환경 변수 NURI_CAD_PYTHON이 없으면 돌리지 않고, 돌리지 않았다고 적는다.
module CadBenchmark

using NuriCAD
using Printf
using Random
using TOML
using Test

const EXAMPLES = joinpath(dirname(@__DIR__), "examples", "cad")

# L자 단면의 넓이 (안쪽 둥글기 포함) × 폭 − 구멍 2개
function bracket_volume_mm3(; length, height, width, thickness, bolt, radius)
    section = length * thickness + (height - thickness) * thickness + (1 - pi / 4) * radius^2
    return section * width - 2 * pi * bolt^2 / 4 * thickness
end

# 원판 + 보스 − 가운데 구멍 − 볼트 구멍 4개 − 모따기 고리 (삼각형 c²/2를 무게중심 반지름 R − c/3으로 돌린 것)
flange_volume_mm3() = pi * 50^2 * 12 + pi * 25^2 * 20 - pi * 15^2 * 32 - 4 * pi * 4.5^2 * 12 - 2^2 / 2 * 2pi * (50 - 2 / 3)

# 블록 − 홈 (30 × 12 사각형과 반원 두 개, 깊이 10) − 구멍
slotted_block_volume_mm3() = 80 * 40 * 25 - (30 * 12 + pi * 6^2) * 10 - pi * 2.5^2 * 8

# 판 + 갈비 (삼각형 25 × 40 / 2, 두께 6) − 홈 (z = 25 ~ 30, y = 8 이상).
# 갈비의 홈: 빗변의 높이는 y − 10 = 25 (z − 10) / 40이므로 z = 25 ~ 30에서 넓이는 ∫ 25 (z − 10) / 40 dz
function ribbed_plate_volume_mm3()
    rib_in_groove = 25 / 40 * ((30 - 10)^2 - (25 - 10)^2) / 2
    return 100 * 60 * 10 + 25 * 40 / 2 * 6 - 100 * 2 * 5 - rib_in_groove * 6
end

# 둥근 상자 = 안쪽 상자 + 여섯 판 + 원기둥 1/4 열두 개 + 구 하나
function rounded_box_volume_mm3(radius)
    a, b, c = 50 - 2radius, 40 - 2radius, 30 - 2radius
    return a * b * c + 2radius * (a * b + b * c + c * a) + pi * radius^2 * (a + b + c) + 4 / 3 * pi * radius^3
end

# 풀리: 고리 (반지름 10 ~ 40, 폭 20) − 홈 (삼각형 12 × 8 / 2를 무게중심 반지름 40 − 8/3으로 돌린 것) − 구멍 6개
pulley_volume_mm3() = pi * (40^2 - 10^2) * 20 - 48 * 2pi * (40 - 8 / 3) - 6 * pi * 4^2 * 20

# 상자: 바깥 − 속 + 나사 기둥 4개
housing_volume_mm3() = 80 * 60 * 30 - 74 * 54 * 27 + 4 * (pi * 4^2 * 20 - pi * 1.5^2 * 15)

# 흔들 팔: 반지름 12와 10인 두 원을 60 mm 떨어뜨려 접하는 선으로 감싼 넓이 − 구멍 2개, 두께 8
function rocker_volume_mm3()
    span, big, small = 60, 12, 10
    lean = asin((big - small) / span)
    outline = big^2 * (pi / 2 + lean) + small^2 * (pi / 2 - lean) + (big + small) * span * cos(lean)
    return 8 * (outline - pi * 5^2 - pi * 3^2)
end

# 가져온 판 (100 × 60 × 10, 구멍을 메움) + 받침 − 새 구멍
changed_plate_volume_mm3() = 100 * 60 * 10 + pi * 10^2 * 6 - pi * 6^2 * 10

# 예제가 가져오는 STEP의 경로는 저장소에서 본 것이다.
find_example_file(path, where) = joinpath(dirname(@__DIR__), path)

function build_example(name, directory, engine)
    return build_model(joinpath(EXAMPLES, "$(name).toml"); step_path=joinpath(directory, "$(name).step"), engine=engine,
                       find_file=find_example_file)
end

# 이름이 name인 면이 하나이고 그 중심이 center (mm)인지
function is_face_at(build, name, center)
    found = filter(face -> face.name == name, build.faces)
    return length(found) == 1 && all(isapprox.(found[1].center_mm, center; atol=1e-6))
end

# 치수를 마음대로 고른 브래킷 하나를 만들어, 이름마다 있어야 할 자리에 있는지 본다.
function random_bracket(number, directory, engine)
    random = Xoshiro(number)
    pick(low, high) = low + (high - low) * rand(random)
    thickness = pick(3, 15)
    length_mm = pick(70, 200)
    height = thickness + pick(20, 80)
    width = pick(40, 120)
    bolt = pick(3, 11)
    path = joinpath(directory, "bracket_$(number).toml")
    table = TOML.parsefile(joinpath(EXAMPLES, "bracket.toml"))
    for (name, value) in (("length", length_mm), ("height", height), ("width", width), ("thickness", thickness), ("bolt", bolt))
        table["parameters"][name] = "$(value) mm"
    end
    open(io -> TOML.print(io, table), path, "w")
    build = build_model(path; engine=engine)
    expected = bracket_volume_mm3(length=length_mm, height=height, width=width, thickness=thickness, bolt=bolt, radius=5)
    names_right = is_face_at(build, "body.side.toe", (length_mm, thickness / 2, width / 2)) &&
                  is_face_at(build, "body.side.upper", (thickness / 2, height, width / 2)) &&
                  is_face_at(build, "body.side.back", (0, height / 2, width / 2)) &&
                  is_face_at(build, "body.side.inner", (thickness, (height + thickness + 5) / 2, width / 2)) &&
                  is_face_at(build, "bolt.1.wall", (0.65 * length_mm, thickness / 2, width / 3)) &&
                  is_face_at(build, "bolt.2.wall", (0.65 * length_mm, thickness / 2, 2 * width / 3))
    face_order = [face.name for face in build.faces]
    return (volume_error=abs(build.volume_mm3 / expected - 1), names_right=names_right, face_order=face_order)
end

# 치수와 구멍 수를 마음대로 고른 풀리. 되풀이한 구멍마다 이름의 순서대로 각도가 맞는지 본다.
function random_pulley(number, directory, engine)
    random = Xoshiro(1000 + number)
    pick(low, high) = low + (high - low) * rand(random)
    outer, bore, width, groove = pick(70, 160), pick(8, 20), pick(18, 40), pick(4, 10)
    holes = rand(random, 2:8)
    table = TOML.parsefile(joinpath(EXAMPLES, "pulley.toml"))
    for (name, value) in (("outer", outer), ("bore", bore), ("width", width), ("groove", groove))
        table["parameters"][name] = "$(value) mm"
    end
    table["parameters"]["holes"] = holes
    path = joinpath(directory, "pulley_$(number).toml")
    open(io -> TOML.print(io, table), path, "w")
    build = build_model(path; engine=engine)
    ring = pi * ((outer / 2)^2 - (bore / 2)^2) * width
    groove_ring = 1.5 * groove^2 / 2 * 2pi * (outer / 2 - groove / 3)
    expected = ring - groove_ring - holes * pi * 4^2 * width
    hole_radius = (outer / 2 - groove + bore / 2) / 2
    names_right = is_face_at(build, "light.1.wall", (hole_radius, 0, width / 2)) && all(2:holes) do copy
        angle = 2pi * (copy - 1) / holes
        return is_face_at(build, "ring.$(copy).light.1.wall", (hole_radius * cos(angle), hole_radius * sin(angle), width / 2))
    end
    return (volume_error=abs(build.volume_mm3 / expected - 1), names_right=names_right)
end

@testset "150. CAD 만들기" begin
    if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
        println("CAD not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
    else
        engine = OpenCascade()
        mktempdir() do directory
            # 기준: 위의 손 계산. 허용 1e-9 (엔진의 부피 적분은 배정밀도다).
            parts = [("bracket", bracket_volume_mm3(length=80, height=40, width=50, thickness=8, bolt=9, radius=5)),
                     ("flange", flange_volume_mm3()),
                     ("slotted_block", slotted_block_volume_mm3()),
                     ("ribbed_plate", ribbed_plate_volume_mm3()),
                     ("rounded_box", rounded_box_volume_mm3(4)),
                     ("pulley", pulley_volume_mm3()),
                     ("housing", housing_volume_mm3()),
                     ("rocker", rocker_volume_mm3()),
                     ("changed_plate", changed_plate_volume_mm3())]
            for (name, expected) in parts
                build = build_example(name, directory, engine)
                @printf("CAD C1 %s volume_mm3=%.6f relative_error=%.2e faces=%d\n", name, build.volume_mm3,
                        build.volume_mm3 / expected - 1, length(build.faces))
                @test build.volume_mm3 ≈ expected rtol = 1e-9
            end
            # 치수 100벌. 네 개씩 함께 돌린다 (엔진은 따로 켠 프로그램이다).
            results = asyncmap(number -> random_bracket(number, directory, engine), 1:100; ntasks=4)
            orders = length(unique(result.face_order for result in results))
            @printf("CAD C2 brackets=100 worst_volume_error=%.2e names_right=%d face_orders=%d\n",
                    maximum(result.volume_error for result in results), count(result.names_right for result in results), orders)
            @test all(result.names_right for result in results)
            @test all(result.volume_error <= 1e-9 for result in results)
            pulleys = asyncmap(number -> random_pulley(number, directory, engine), 1:30; ntasks=4)
            @printf("CAD C3 pulleys=30 worst_volume_error=%.2e names_right=%d\n",
                    maximum(result.volume_error for result in pulleys), count(result.names_right for result in pulleys))
            @test all(result.names_right for result in pulleys)
            @test all(result.volume_error <= 1e-9 for result in pulleys)
        end
    end
end

end
