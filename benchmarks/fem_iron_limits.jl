# 합성 전류를 흘린 PC Simscape 기록을 FEM 모터의 두 철손과 비교한다.
# 먼저 benchmarks/matlab/fem_iron_limits.m을 실행한 뒤 그 결과 폴더를 인수로 준다.
module FEMIronLimits

using NuriNetwork
using Test

"""
    compare_record(path, current_A)

I_p = √2 I_sc, r = min(|i_d| / I_p, 0.999)일 때 두 철손 [W]을 Simscape의 기록과 비교한다.
삼상 전류는 −9~9 A를 지나며 전기 주파수는 극쌍 수 4로 정한다.
"""
function compare_record(path, current_A)
    motor = FEMParameterizedPMSM(; pole_pairs=4, iron_loss=:empirical,
        reference_frequency_Hz=20, short_circuit_current_A=current_A,
        open_circuit_losses_W=[1, 2, 3], short_circuit_losses_W=[4, 5, 6])
    lines = readlines(path)
    @test first(lines) == "t_s,id_A,iq_A,w_rad_s,main_W,cross_W"
    @test length(lines) == 1002
    maximum_main_W = 0.0
    maximum_cross_W = 0.0
    above = 0
    below = 0
    for (i, line) in enumerate(lines[2:end])
        values = parse.(Float64, split(line, ','))
        if length(values) != 6 || !all(isfinite, values)
            throw(ArgumentError("철손 측정 파일의 $(i + 1)행은 유한한 수 여섯 개여야 합니다"))
        end
        t, d_A, q_A, speed_rad_s, main_W, cross_W = values
        @test abs(t - (i - 1) / 1000) <= 1e-12
        main, cross = NuriNetwork.fem_pmsm_iron_losses(motor, d_A, q_A, speed_rad_s)
        maximum_main_W = max(maximum_main_W, abs(main - main_W))
        maximum_cross_W = max(maximum_cross_W, abs(cross - cross_W))
        if abs(d_A) > 0.999 * motor.peak_current_A
            above += 1
        else
            below += 1
        end
    end
    @test above > 0
    @test below > 0
    # 313c 부품 검증과 같은 1e-7 기준을 W 단위의 절대 차이에 적용한다.
    @test maximum_main_W <= 1e-7
    @test maximum_cross_W <= 1e-7
    println(basename(path), " 상한 위 ", above, "점, 아래 ", below,
        "점, 최대 차이 [W] ", maximum_main_W, " ", maximum_cross_W)
end

"""
    compare(folder)

비교 폴더에서 I_sc = 3 A와 1.25 A의 2차원·3차원 표, 정회전·역회전 자료 네 개를 검사한다.
"""
function compare(folder)
    @testset "FEM 철손과 단락 전류" begin
        for name in ("iron_2d", "iron_3d", "iron_3d_rev")
            compare_record(joinpath(folder, name * ".csv"), 3.0)
        end
        compare_record(joinpath(folder, "iron_3d_low.csv"), 1.25)
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    compare(only(ARGS))
end

end
