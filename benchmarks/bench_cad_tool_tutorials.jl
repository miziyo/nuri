# 197. 다른 CAD의 기본 튜토리얼로 만든 부품과 조립품을, 그 툴에서 만들어 잰 값과 비교한다 (docs/cad-tutorials.md).
# 부품은 부피, 상자, 입체의 수를 본다. 조립품은 부품마다 자리를 본다.
# 만든 STEP은 build_model이 Nuri로 다시 읽어 부피와 면을 확인한다.
# 형상 엔진 (OpenCASCADE)이 필요하다. 환경 변수 NURI_CAD_PYTHON이 없으면 돌리지 않고, 돌리지 않았다고 적는다.
module CadToolTutorialBenchmark

using NuriCAD
using Printf
using TOML
using Test

const ROOT = dirname(@__DIR__)
const TUTORIALS = joinpath(ROOT, "examples", "cad", "tutorials")
const REFERENCES = TOML.parsefile(joinpath(@__DIR__, "data", "cad_tutorials.toml"))
const VOLUME_LIMIT = 2e-4
const PLACE_LIMIT_MM = 0.02

largest_gap(values, references) = maximum(abs.(collect(values) .- references))

function skin_center(faces)
    area = sum(face.area_mm2 for face in faces)
    return [sum(face.area_mm2 * face.center_mm[axis] for face in faces) / area for axis in 1:3]
end

# `until`이 있으면 그 작업까지만 만드는 모델을 directory에 적는다.
function part_model(part, directory, number)
    source = joinpath(TUTORIALS, part["file"])
    haskey(part, "until") || return source
    target = joinpath(directory, "$(number).toml")
    write(target, replace(read(source, String), "[model]\n" => "[model]\nuntil = \"$(part["until"])\"\n"; count=1))
    return target
end

part_name(part) = haskey(part, "until") ? "$(part["file"])($(part["until"])까지)" : part["file"]

function check_parts(engine, directory)
    parts = REFERENCES["part"]
    builds = asyncmap(enumerate(parts); ntasks=4) do (number, part)
        return build_model(part_model(part, directory, number); step_path=joinpath(directory, "$(number).step"), engine=engine)
    end
    for (part, build) in zip(parts, builds)
        difference = build.volume_mm3 / part["volume"] - 1
        gap_mm = max(largest_gap(build.lower_mm, part["lower"]), largest_gap(build.upper_mm, part["upper"]))
        @printf("CAD T2 %s volume_mm3=%.4f difference=%+.4f%% box_gap_mm=%.4f\n", part_name(part), build.volume_mm3, 100 * difference, gap_mm)
        @test abs(difference) < VOLUME_LIMIT
        @test gap_mm < PLACE_LIMIT_MM
        separate = part["solids"] > 1
        @test separate == any(contains("separate"), build.warnings)
    end
end

function check_assemblies(engine, directory)
    # 저장소에 STEP이 생기지 않게, 예제를 옮겨 만든다.
    for folder in ("door", "freecad", "hinged_box", "solidworks")
        target = joinpath(directory, "examples", "cad", "tutorials", folder)
        mkpath(dirname(target))
        cp(joinpath(TUTORIALS, folder), target)
    end
    find_file(name, where) = NuriCAD.find_part_file(joinpath(directory, name), where)
    for file in unique(placed["file"] for placed in REFERENCES["placed"])
        build = build_assembly(joinpath(directory, "examples", "cad", "tutorials", file); engine=engine, find_file=find_file)
        for placed in REFERENCES["placed"]
            if placed["file"] == file
                faces = [face for face in build.faces if startswith(face.name, placed["part"] * "/")]
                gap_mm = largest_gap(skin_center(faces), placed["skin_center"])
                @printf("CAD T3 %s %s place_gap_mm=%.5f\n", file, placed["part"], gap_mm)
                @test gap_mm < PLACE_LIMIT_MM
            end
        end
        for overlap in build.overlaps
            @printf("CAD T3 %s %s와 %s가 겹친 부피 %.3f mm³\n", file, overlap.parts..., overlap.volume_mm3)
        end
        # 문틀의 유리판은 튜토리얼에서도 왼쪽 이음 토막 둘에 0.1 × 6 × 3 mm씩 파고든다.
        @test length(build.overlaps) == (startswith(file, "door") ? 2 : 0)
    end
end

@testset "197. 다른 CAD의 기본 튜토리얼" begin
    if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
        println("CAD tool tutorials not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
    else
        engine = OpenCascade()
        @sync begin
            @async mktempdir(directory -> check_parts(engine, directory))
            @async mktempdir(directory -> check_assemblies(engine, directory))
        end
    end
end

end
