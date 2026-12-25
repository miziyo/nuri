# 난류와 다공질을 함께 푸는 OpenFOAM 튜토리얼 porousSimpleFoam: 45° 꺾인 관 (angledDuct)과 곧은 관 (straightDuctImplicit).
# 쓰임: julia -t 2 --project=. benchmarks/long_openfoam_porous.jl [angled] [straight]
# 기준은 튜토리얼의 OpenFOAM 풀이다. 만드는 명령: benchmarks/openfoam/porous_duct.sh
module PorousTutorialBenchmark

using NuriFlow3D
using Printf
using Test

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: read_cells, solve_tutorial

function compare_duct(name)
    @testset "다공질이 든 관 (porousSimpleFoam $(name))" begin
        elapsed = @elapsed result = solve_tutorial(name)
        rows = filter(row -> row.angled == (name == "angled_duct"), read_cells("porous_duct"))
        drop = Dict(result.report)["pressure_drop_in_to_out_Pa"]
        expected = maximum(row.p for row in rows)
        @printf("OPENFOAM %s steady=%s drop=%.1f expected=%.1f difference=%.4f seconds=%.0f\n", name, result.run_status.steady, drop, expected, drop / expected - 1, elapsed)
        @test result.run_status.steady
        @test abs(drop / expected - 1) <= 0.10
    end
end

chosen = isempty(ARGS) ? ["angled", "straight"] : ARGS
@testset "137g. 난류와 다공질" begin
    for name in ("angled", "straight")
        if name in chosen
            compare_duct(name * "_duct")
        end
    end
end

end
