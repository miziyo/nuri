# 159. 조립품: 볼트로 묶은 판 (부품 6개)의 자리와 겹친 부피를 손 계산과 비교한다.
# 형상 엔진 (OpenCASCADE)은 저장소에 없다. 환경 변수 NURI_CAD_PYTHON이 없으면 돌리지 않고, 돌리지 않았다고 적는다.
module CadAssemblyBenchmark

using LinearAlgebra
using NuriCAD
using Printf
using Random
using Test

const ROOT = dirname(@__DIR__)
const PLACE_LIMIT_MM = 1e-6
const OVERLAP_LIMIT = 1e-6

# 부품 좌표의 원점이 놓일 자리 (mm). 판의 두께는 8 mm, 구멍은 (20, 20)과 (80, 20)이다.
const EXPECTED = ["lower" => [0, 0, 0], "upper" => [0, 0, 8], "bolt1" => [20, 20, 16], "bolt2" => [80, 20, 16], "nut1" => [20, 20, -8], "nut2" => [80, 20, -8]]
# 볼트 (지름 10)와 너트 구멍 (지름 9.9)이 높이 8에서 겹친 고리
const OVERLAP_MM3 = pi / 4 * (10^2 - 9.9^2) * 8

# 저장소의 예제를 옮겨 만든다. 그래야 저장소에 STEP이 생기지 않는다.
function copied_example(directory)
    folder = mkpath(joinpath(directory, "examples", "cad"))
    cp(joinpath(ROOT, "examples", "cad", "bolted_plates"), joinpath(folder, "bolted_plates"))
    cp(joinpath(ROOT, "examples", "cad", "bolted_plates.toml"), joinpath(folder, "bolted_plates.toml"))
    return joinpath(folder, "bolted_plates.toml")
end

largest_error_mm(plan) = maximum(norm(part.pose.shift_mm - place) for (part, (_, place)) in zip(plan.parts, EXPECTED))

# 부품을 아무 자리에나 놓고 풀어도 같은 자리로 와야 한다. 볼트와 너트는 축을 따라 도는 것만 남으므로 원점의 자리는 같다.
function scattered(assembly, random)
    parts = map(assembly.parts) do part
        if part.is_fixed
            return part
        end
        return AssemblyPart(part.id, part.file, false, Tuple(200 .* rand(random, 3) .- 100), Tuple(360 .* rand(random, 3)))
    end
    return CadAssembly(assembly.name, parts, assembly.mates)
end

if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    println("assembly benchmark not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
else
    @testset "조립품: 볼트로 묶은 판" begin
        mktempdir() do directory
            path = copied_example(directory)
            find_file(name, where) = NuriCAD.find_part_file(joinpath(directory, name), where)
            build = build_assembly(path; find_file=find_file)
            error_mm = largest_error_mm(build.plan)
            @printf("자리의 가장 큰 오차: %.2e mm (한계 %.0e)\n", error_mm, PLACE_LIMIT_MM)
            @test error_mm < PLACE_LIMIT_MM
            @test [part.freedom for part in build.plan.parts] == [0, 0, 1, 1, 1, 1]
            @test [overlap.parts for overlap in build.overlaps] == [("bolt1", "nut1"), ("bolt2", "nut2")]
            for overlap in build.overlaps
                difference = overlap.volume_mm3 / OVERLAP_MM3 - 1
                @printf("%s와 %s의 겹친 부피: %.6f mm³, 상대 오차 %.1e (한계 %.0e)\n", overlap.parts..., overlap.volume_mm3, difference, OVERLAP_LIMIT)
                @test abs(difference) < OVERLAP_LIMIT
            end
            random = Xoshiro(159)
            assembly = read_assembly(path)
            errors = [largest_error_mm(place_parts(scattered(assembly, random); find_file=find_file)) for _ in 1:50]
            @printf("아무 자리에서 시작한 50번: 가장 큰 오차 %.2e mm, 맞은 것 %d번\n", maximum(errors), count(<(PLACE_LIMIT_MM), errors))
            @test maximum(errors) < PLACE_LIMIT_MM
        end
    end
end

end
