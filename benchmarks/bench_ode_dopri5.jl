# 출판된 DOPRI5 통계 및 비강성 문제의 끝 시각 정확도를 검증한다.

using NuriODE: DormandPrince, solve_ode
using Printf: @printf

include("nonstiff_problems.jl")

# plei.pdf 표 II.6.3의 DOPRI5 행이다. scd 허용 차이 0.005는 출판값의 반올림 범위다.
const PUBLISHED_PLEIADES_DOPRI5 = [
    (tolerance=1e-4, attempted=100, accepted=74, calls=602, scd=0.50),
    (tolerance=1e-7, attempted=295, accepted=244, calls=1772, scd=3.49),
    (tolerance=1e-10, attempted=940, accepted=940, calls=5642, scd=7.83),
]

# 계산한 허용 오차 10.0^(−7)과 리터럴 1e-7은 마지막 자리가 다르므로 상대 차이로 찾는다.
function published_pleiades_row(tolerance)
    for row in PUBLISHED_PLEIADES_DOPRI5
        if isapprox(row.tolerance, tolerance; rtol=1e-12)
            return row
        end
    end
    return nothing
end

@testset "DOPRI5 출판 통계와 정확도" begin
    # 세 출판값을 모두 비교했는지 센다 (조용히 건너뛰는 것을 막는다).
    compared_publications = 0
    for benchmark in nonstiff_problems()
        for tolerance in nonstiff_tolerances()
            method = DormandPrince(; relative_tolerance=tolerance, absolute_tolerance=tolerance)
            solution = solve_ode(benchmark.problem, method)
            statistics = solution.statistics
            scd = benchmark.accuracy(view(solution.x, :, size(solution.x, 2)))
            @printf("DOPRI5 %s tol=%.6e scd=%.8f accepted=%d rejected=%d calls=%d\n",
                benchmark.name, tolerance, scd, statistics.steps, statistics.failed_steps,
                statistics.rhs_evaluations)

            reference = published_pleiades_row(tolerance)
            if benchmark.name == "pleiades" && !isnothing(reference)
                compared_publications += 1
                @test statistics.steps + statistics.failed_steps == reference.attempted
                @test statistics.steps == reference.accepted
                @test statistics.rhs_evaluations == reference.calls
                @test abs(scd - reference.scd) <= 0.005
            end
            # 명세의 공통 조건은 최대 오차 10⁴ × tol, 가장 엄격한 tol에서 scd ≥ 7이다.
            @test scd >= -log10(tolerance) - 4
            if tolerance == 1e-10
                @test scd >= 7.0
            end
        end
    end
    @test compared_publications == 3
end
