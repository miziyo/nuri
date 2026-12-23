# 각관이 축 방향으로 접힐 때의 이론식이다. 자동 설정과 결과의 어림 비교에 쓴다.
# 출처: Abramowicz-Wierzbicki의 접힘 이론. 식은 J. Ma, Oxford 박사 논문 2장 식 (2.14)와
# 접힘 길이 식에서 확인했다 (https://eng.ox.ac.uk/media/8615/ma.pdf).

"""
    box_tube_mean_crush_force(flow_stress_Pa, width_m, thickness_m) -> N

정사각 단면 관이 차례로 접힐 때의 평균 힘이다 (대칭 모드).

P_m = 13.06 σ₀ t^(5/3) b^(1/3)

b는 벽 폭 (m), t는 두께 (m), σ₀는 평균 소성 응력 (Pa)이다. 속도 효과는 넣지 않는다.
"""
function box_tube_mean_crush_force(flow_stress_Pa::Real, width_m::Real, thickness_m::Real)
    return 13.06 * flow_stress_Pa * thickness_m^(5 / 3) * cbrt(width_m)
end

"""
    box_tube_fold_length(width_m, thickness_m) -> m

접힘 하나가 펴져 있을 때의 길이다.

λ = 1.966 t^(1/3) b^(2/3)
"""
function box_tube_fold_length(width_m::Real, thickness_m::Real)
    return 1.966 * cbrt(thickness_m) * cbrt(width_m)^2
end
