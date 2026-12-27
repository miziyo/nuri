# MATLAB R2026a에서 benchmarks/matlab/fem_iron_limits.m으로 얻은 합성 시험만 사용한다.
# 순서대로 (i_d [A], i_q [A], ω [rad/s], 주 자속 [W], 치 사이 [W]).
@testset "경험식 철손의 d축 전류 상한" begin
    motor = FEMParameterizedPMSM(; pole_pairs=4, iron_loss=:empirical,
        reference_frequency_Hz=20, short_circuit_current_A=3,
        open_circuit_losses_W=[1, 2, 3], short_circuit_losses_W=[4, 5, 6])
    for (d_A, q_A, speed, main_W, cross_W) in (
            (-9.0, 0.57735026919, 20.0, 0.178147073583, 7.60942958844),
            (4.05678941092, 7.54624363566, 20.0, 7.31503159924, 7.13734903858),
            (0.021373709469, 0.029060245644, 20.0, 2.94828884814, 0.013969938206),
            (-9.0, 0.57735026919, -40.0, 0.44969186643, 21.7846114508),
            (6.00374607655, 6.11214908045, -40.0, 16.0163891325, 21.7846114508))
        main, cross = NuriNetwork.fem_pmsm_iron_losses(motor, d_A, q_A, speed)
        @test main ≈ main_W atol=1e-9 rtol=0
        @test cross ≈ cross_W atol=1e-9 rtol=0
    end

    # 전류 상한의 양쪽에서 무관성 회전자의 야코비안에 들어가는 dP/d|ω|도 같은 식을 써야 한다.
    peak_A = 3sqrt(2.0)
    for fraction in (0.0, 0.9989, 0.999, 0.9991, 2.0, -2.0), speed in (7.0, 60.0)
        d_A = peak_A * fraction
        q_A = 1.2
        step = 1e-4
        after = sum(NuriNetwork.fem_pmsm_iron_losses(motor, d_A, q_A, speed + step))
        before = sum(NuriNetwork.fem_pmsm_iron_losses(motor, d_A, q_A, speed - step))
        slope = NuriNetwork.fem_loss_speed_slope(motor, d_A, q_A, speed)
        @test slope ≈ (after - before) / (2step) rtol=1e-8
        limited = NuriNetwork.fem_pmsm_iron_losses(motor, 0.999 * peak_A, q_A, speed)
        power = NuriNetwork.fem_pmsm_iron_losses(motor, d_A, q_A, speed)
        if abs(fraction) >= 0.999
            @test power == limited
        else
            @test power[2] < limited[2]
        end
    end
end
