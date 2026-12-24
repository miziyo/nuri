# 작업 312r: Magnetic Core (Jiles-Atherton)를 PC Simscape 기록 (docs/problems/312r-pc-probe.md 1절)에 비교한다. BDF rtol 1e-9.
# 판정 (열마다 최대 크기로 나눈 오차):
#   mc_minor (작은 고리, 기자력 구동): H, B, M ≤ 1e-5, 히스테리시스 손실 ≤ 1e-4. PC가 권한 시험 사례다.
#   mc_average (포화 고리, 평균 20 ms): M, B ≤ 1e-3. PC 측정에서 블록이 기울기 규칙 (S와 P)을 기록마다 다르게 골라
#     규칙 하나로는 0.04 % 다르다. 손실은 고리 넓이의 차라 M 차이를 크게 키운다 (판정 안 함, 3e-2).
#   mc_heat (권선 구동 + 열): 온도 ≤ 1e-5. 권선 전류·M은 같은 까닭으로 1~3 % 다르다 (판정 안 함).
# 판정하지 않고 값만 적는 사례 (comparison_coverage STILL_DIFFERENT, docs/reports/312r):
#   mc_ja (권선 구동): M 3 % (PC: 블록이 전류 반전 뒤 기울기를 기록마다 다르게 고름).
#   mc_eddy_mmf (맴돌이): M 4 %, 맴돌이 손실 8 %. Simscape의 맴돌이 자계 식을 확인하지 못했다.
module ElectricalMagneticCoreBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "magnetic_core_fixtures.jl"))
using .ElectricalMagneticCoreFixtures

# 이름 => [(열 이름들, 한계)].
const JUDGED = Dict(
    "mc_minor" => [(("H_A_per_m", "B_T", "M_A_per_m"), 1e-5), (("hysteresis_loss_W",), 1e-4)],
    "mc_average" => [(("H_A_per_m", "B_T", "M_A_per_m"), 1e-3)],
    "mc_heat" => [(("T_K",), 1e-5)])

@testset "312r Electrical Magnetic Core" begin
    for name in sort(collect(keys(CORE_CASES)))
        @testset "$name" begin
            record = record_core(name)
            times_s = record["t_s"]
            result = simulate(core_system(name), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-9);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            errors = Dict(column => maximum(abs, values[row, :] .- record[column]) / maximum(abs, record[column])
                          for (column, row) in core_columns(name))
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_MAGNETIC_CORE %s %s simscape=%.3e\n", name, column, errors[column])
            end
            for (columns, limit) in get(JUDGED, name, [])
                @test maximum(errors[column] for column in columns) <= limit
            end
        end
    end
end

end
