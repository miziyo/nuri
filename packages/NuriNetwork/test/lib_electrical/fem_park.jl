# 같은 물리계를 네 가지 Park 규칙으로 표에 저장하면 상 인덕턴스 M [H]가 같아야 한다.
@testset "A상 자속 표의 기준각과 q축 부호" begin
    poles = 2
    angles = collect(0.0:15:180)
    d_inductance = 0.002
    q_inductance = 0.005
    zero_inductance = 0.001
    permanent_flux = 0.04
    offsets = ((:q_lead_a_d, 0.0, 1.0), (:q_lead_a_q, pi/2, 1.0),
               (:d_lead_a_d, 0.0, -1.0), (:d_lead_a_q, -pi/2, -1.0))
    for (rule, shift, sign_q) in offsets, polar in (false, true)
        if polar
            first_axis = [0.0, 2.0, 4.0]
            second_axis = collect(-180.0:30:180)
            coordinates = (; current_magnitudes_A=first_axis, current_advances_deg=second_axis)
            form = :flux_a_polar
            direct_form = :flux_dq_polar
        else
            first_axis = [-3.0, 0.0, 3.0]
            second_axis = [-5.0, 0.0, 5.0]
            coordinates = (; d_currents_A=first_axis, q_currents_A=second_axis)
            form = :flux_a
            direct_form = :flux_dq
        end
        dims = (length(first_axis), length(second_axis), length(angles))
        d_flux = zeros(dims)
        q_flux = zeros(dims)
        a_flux = zeros(dims)
        for index in CartesianIndices(a_flux)
            first_value = first_axis[index[1]]
            second_value = second_axis[index[2]]
            d_A = polar ? -first_value * sind(second_value) : first_value
            table_q_A = polar ? first_value * cosd(second_value) : second_value
            # 표에 쓰는 전기각에서 규칙에 따른 이동량을 뺀 것이 물리각이다.
            electrical = deg2rad(angles[index[3]]) * poles - shift
            d_flux[index] = permanent_flux + d_inductance * d_A
            q_flux[index] = q_inductance * table_q_A
            a_flux[index] = d_flux[index] * cos(electrical) - sign_q * q_flux[index] * sin(electrical)
        end
        shared = (; pole_pairs=poles, park_rule=rule, angles_deg=angles, zero_inductance_H=zero_inductance,
            torque_table_N_m=zeros(dims), coordinates...)
        motor = FEMParameterizedPMSM(; parameterization=form, shared..., a_flux_table_Wb=a_flux)
        reference = FEMParameterizedPMSM(; parameterization=direct_form, shared...,
            d_flux_table_Wb=d_flux, q_flux_table_Wb=q_flux)
        for angle in (-0.5, 0.0, pi/4, 1.5, 5.0), currents in ((0.0, 0.0, 0.0), (1.1, -0.3, -0.8))
            found = first(NuriNetwork.fem_pmsm_electrics(motor, currents, angle, 10.0))
            expected = first(NuriNetwork.fem_pmsm_electrics(reference, currents, angle, 10.0))
            @test maximum(abs, found .- expected) < 1e-15
            @test isposdef(Symmetric((found + transpose(found)) / 2))
            if !polar
                # 3상의 각 모드 d, q, 0에 전류를 걸면 해당 축 인덕턴스가 직접 나온다.
                phase = [poles * angle - 2pi * i / 3 for i in 0:2]
                @test found * cos.(phase) ≈ d_inductance .* cos.(phase) atol=1e-15
                @test found * sin.(phase) ≈ q_inductance .* sin.(phase) atol=1e-15
                @test found * ones(3) ≈ fill(zero_inductance, 3) atol=1e-15
            end
        end
    end
end
