# 복사를 빨아들이는 공기의 OpenFOAM 튜토리얼 hotRadiationRoom: 찬 방에 놓인 500 K의 상자 (난류 + 부력 + P1 복사).
# 쓰임: julia -t 2 --project=. benchmarks/long_openfoam_radiation.jl [light] [room]   (인수가 없으면 light만)
# light: OpenFOAM이 구한 공기의 온도를 그대로 넣고 복사만 견준다. room: 흐름과 온도까지 모두 푼다.
# room은 불합격이 남았다. 벽까지 가는 칸으로 끝까지 푼 기준 (settled)과는 옆벽의 복사, 튜토리얼의 격자와는 바닥, 천장, 옆벽의 복사다. 같은 방법으로 푼 OpenFOAM (same)과는 맞는다 (보고서 137n).
# light의 기준은 튜토리얼의 격자 (칸 약 0.1 m)를 열이 맞을 때까지 푼 OpenFOAM이다. 만드는 명령: benchmarks/openfoam/radiation_room.sh
# room은 튜토리얼의 격자와, 벽까지 가는 칸으로 푼 OpenFOAM 둘 다와 견준다. 가는 칸의 기준을 만드는 명령: benchmarks/openfoam/radiation_room_fine.sh, 이어서 radiation_room_settled.sh. 튜토리얼의 격자는 상자를 감싼 얇은 층을 풀지 못한다.
# fine은 난류 에너지가 덜 풀린 전의 기준이다. 2026-12-26에 사용자가 기준을 settled로 바꾸기로 정했으므로 값만 적고 판정하지 않는다.
# same은 Nuri와 같은 칸 (0.25 m), 같은 모형 (Realizable k-ε), 벽 법칙으로 푼 OpenFOAM이다. 만드는 명령: benchmarks/openfoam/radiation_room_same.sh
# 상자의 대류 열은 기준이 칸에 따라 10 % 다르므로 적기만 한다.
module RadiationTutorialBenchmark

using NuriFlow3D
using Printf
using Test
using TOML

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: ROOT, read_cells, solve_tutorial

# 기준 자료의 줄 순서대로 Nuri의 벽 이름
const WALLS = ["box", "floor", "ceiling", "insulated"]

# 기준 자료의 토막 (1 × 1 × 0.5 m)
block_at(point) = (floor(point[1]), floor(point[2]), floor(2 * point[3]) / 2)

# 토막마다의 평균 온도 (K)와 G (W/m²)
function block_means(heat, blocks)
    totals = Dict(block => zeros(3) for block in blocks)
    for (number, volume) in enumerate(heat.radiation.volumes)
        totals[block_at(heat.mesh.centers[number])] .+= volume .* [1.0, heat.temperature[number] + heat.reference_temperature, heat.radiation.incident[number]]
    end
    return [totals[block][2:3] ./ totals[block][1] for block in blocks]
end

# judge가 false이면 값만 적는다.
function compare(label, solution, heat, reference; judge=true)
    walls, air = read_cells("$(reference)_walls"), read_cells("$(reference)_air")
    for (index, (name, row)) in enumerate(zip(WALLS, walls))
        @printf("OPENFOAM %s %s radiation=%.0f (%.0f) W convection=%.0f (%.0f) W\n", label, name, solution.wall_radiation_W[index], row.radiation_W,
                solution.wall_heat_W[index], row.convection_W)
    end
    found = block_means(heat, [(row.x_m, row.y_m, row.z_m) for row in air])
    mean(values) = sum(row.volume_m3 * value for (row, value) in zip(air, values)) / sum(row.volume_m3 for row in air)
    warmth = mean(first.(found)) - mean(row.temperature_K for row in air)
    light = mean(abs(pair[2] - row.incident_W_m2) for (row, pair) in zip(air, found)) / mean(row.incident_W_m2 for row in air)
    @printf("OPENFOAM %s air mean=%.2f K difference=%.2f K incident=%.2f %%\n", label, mean(first.(found)), warmth, 100 * light)
    if judge
        @testset "$(name)의 복사" for (index, (name, row)) in enumerate(zip(WALLS, walls))
            @test abs(solution.wall_radiation_W[index] / row.radiation_W - 1) <= 0.10
        end
        @test abs(warmth) <= 0.05 * 200   # 상자와 벽의 온도 차이의 5 %
        @test light <= 0.10
    end
end

function compare_light()
    @testset "같은 온도에서 복사만 (buoyantSimpleFoam hotRadiationRoom)" begin
        params = TOML.parsefile(joinpath(ROOT, "examples", "openfoam_tutorials", "hot_radiation_room.toml"))
        params["time"]["end_time"] = 1e-6
        heat = run_flow3d(params; base_directory=ROOT).simulation.heat
        levels = Dict((row.x_m, row.y_m, row.z_m) => row.temperature_K for row in read_cells("radiation_room_air"))
        for (number, center) in enumerate(heat.mesh.centers)
            heat.temperature[number] = levels[block_at(center)] - heat.reference_temperature
        end
        NuriFlow3D.update_radiation!(heat, heat.radiation)
        radiated, warmed = zeros(length(WALLS)), fill(NaN, length(WALLS))
        for (face, flux) in zip(heat.radiation.faces, heat.radiation.wall_heat_W_m2)
            radiated[heat.mesh.patches[face.patch].boundary] += flux * face.area_m2
        end
        compare("light", (wall_radiation_W=radiated, wall_heat_W=warmed), heat, "radiation_room")
    end
end

function compare_room()
    @testset "흐름과 온도까지 (buoyantSimpleFoam hotRadiationRoom)" begin
        elapsed = @elapsed result = solve_tutorial("hot_radiation_room")
        report = Dict(result.report)
        @printf("OPENFOAM room steady=%s balance=%.1f W seconds=%.0f\n", result.run_status.steady, report["heat_balance_W"], elapsed)
        # 뜨거운 공기 기둥이 계속 흔들려서 정상 판정은 받지 못한다. 대신 열의 균형을 본다.
        @test abs(report["heat_balance_W"]) <= 0.05 * report["box_heat_W"]
        solution = NuriFlow3D.buoyant_solution(result.simulation)
        compare("room (fine)", solution, result.simulation.heat, "radiation_room_fine"; judge=false)
        @testset "$(label) 격자의 OpenFOAM" for (label, reference) in ("settled" => "radiation_room_settled", "same" => "radiation_room_same", "tutorial" => "radiation_room")
            compare("room ($(label))", solution, result.simulation.heat, reference)
        end
    end
end

chosen = isempty(ARGS) ? ["light"] : ARGS
@testset "137h. 기체의 복사" begin
    for (name, run_one) in ("light" => compare_light, "room" => compare_room)
        if name in chosen
            run_one()
        end
    end
end

end
