# MATLAB ode45_nonstiff.m과 같은 비강성 문제 및 끝 시각의 정확도 지표다.

using NuriODE: ODEProblem

struct NonstiffProblem{Problem, Accuracy}
    name::String
    problem::Problem
    accuracy::Accuracy
end

# 같은 격자를 벤치마크와 시간 비교에 쓴다.
nonstiff_tolerances() = [10.0^(-(4 + index / 4)) for index in 0:2:24]

function nonstiff_position_scd(state, reference)
    # 케플러와 Arenstorf는 두 위치 성분의 절대 오차로 scd를 구한다.
    error_value = max(abs(state[1] - reference[1]), abs(state[2] - reference[2]))
    return -log10(error_value)
end

# Hull 외 (1972), DETEST 부록 I의 D1~D5 문제다.
function kepler_rhs!(dy, y, t)
    # 위치를 미분하면 속도이고, 가속도는 중심을 향하는 역제곱 힘으로 정한다.
    radius_cubed = (y[1]^2 + y[2]^2)^1.5
    dy[1] = y[3]
    dy[2] = y[4]
    dy[3] = -y[1] / radius_cubed
    dy[4] = -y[2] / radius_cubed
    return nothing
end

function kepler_exact(eccentricity, t)
    # E − e sin(E) = t의 Newton 반복이다. e = 0.9에서도 50번이면 반올림 수준으로 수렴한다.
    anomaly = t
    for iteration in 1:50
        residual = anomaly - eccentricity * sin(anomaly) - t
        slope = 1 - eccentricity * cos(anomaly)
        anomaly -= residual / slope
    end
    # 이심 근점 이각에서 타원의 직교 좌표를 얻는다.
    x = cos(anomaly) - eccentricity
    y = sqrt(1 - eccentricity^2) * sin(anomaly)
    return (x, y)
end

function kepler_problem(eccentricity)
    # 근점에서 출발하며 근점 속도는 궤도 에너지에서 정한다.
    initial_state = [1 - eccentricity, 0.0, 0.0, sqrt((1 + eccentricity) / (1 - eccentricity))]
    problem = ODEProblem(kepler_rhs!, initial_state, (0.0, 20.0))
    reference = kepler_exact(eccentricity, last(problem.t_span))
    name = "kepler_e$(round(Int, 10 * eccentricity))"
    return NonstiffProblem(name, problem, state -> nonstiff_position_scd(state, reference))
end

# Hairer·Nørsett·Wanner (1993) 2장 첫 절의 제한 삼체 문제다.
function arenstorf_rhs!(dy, y, t)
    mu = 0.012277471
    mu_prime = 1 - mu
    # 회전 좌표계에서 두 주천체까지의 거리 세제곱을 구한다.
    first_offset = y[1] + mu
    second_offset = y[1] - mu_prime
    first_distance_cubed = (first_offset^2 + y[2]^2)^1.5
    second_distance_cubed = (second_offset^2 + y[2]^2)^1.5
    dy[1] = y[3]
    dy[2] = y[4]
    # 회전 좌표계의 원심항, 코리올리항 및 두 주천체의 중력항을 더한다.
    dy[3] = y[1] + 2 * y[4] - mu_prime * first_offset / first_distance_cubed -
        mu * second_offset / second_distance_cubed
    dy[4] = y[2] - 2 * y[3] - mu_prime * y[2] / first_distance_cubed -
        mu * y[2] / second_distance_cubed
    return nothing
end

function arenstorf_problem()
    period_s = 17.0652165601579625588917206249
    initial_state = [0.994, 0.0, 0.0, -2.00158510637908252240537862224]
    problem = ODEProblem(arenstorf_rhs!, initial_state, (0.0, period_s))
    # 한 주기 뒤의 정확한 위치는 초기 위치다.
    reference = (initial_state[1], initial_state[2])
    return NonstiffProblem("arenstorf", problem, state -> nonstiff_position_scd(state, reference))
end

# IVP Test Set 2.4, plei.pdf 식 (II.6.1~3)의 일곱 별 문제다.
function pleiades_rhs!(derivative, state, t)
    star_count = 7
    for i in 1:star_count
        # 위치의 도함수는 상태 벡터 뒤쪽에 저장된 속도다.
        derivative[i] = state[2 * star_count + i]
        derivative[star_count + i] = state[3 * star_count + i]
        acceleration_x = 0.0
        acceleration_y = 0.0
        for other_star in 1:star_count
            # 자기 자신을 제외한 별에서 오는 중력을 더한다. 별의 질량은 번호다.
            if other_star == i
                continue
            end
            delta_x = state[other_star] - state[i]
            delta_y = state[star_count + other_star] - state[star_count + i]
            squared_distance = delta_x^2 + delta_y^2
            distance_cubed = squared_distance * sqrt(squared_distance)
            acceleration_x += other_star * delta_x / distance_cubed
            acceleration_y += other_star * delta_y / distance_cubed
        end
        derivative[2 * star_count + i] = acceleration_x
        derivative[3 * star_count + i] = acceleration_y
    end
    return nothing
end

function pleiades_scd(state, reference)
    # plei.pdf의 규약에 따라 앞의 14개 위치 성분에서 최대 상대 오차를 구한다.
    maximum_error = 0.0
    for i in eachindex(reference)
        relative_error = abs(state[i] - reference[i]) / abs(reference[i])
        maximum_error = max(maximum_error, relative_error)
    end
    return -log10(maximum_error)
end

function pleiades_problem()
    # 일곱 별의 x 위치, y 위치, x 속도, y 속도를 차례로 둔다.
    initial_state = [
        3.0, 3.0, -1.0, -3.0, 2.0, -2.0, 2.0,
        3.0, -3.0, 2.0, 0.0, 0.0, -4.0, 4.0,
        0.0, 0.0, 0.0, 0.0, 0.0, 1.75, -1.5,
        0.0, 0.0, 0.0, -1.25, 1.0, 0.0, 0.0,
    ]
    problem = ODEProblem(pleiades_rhs!, initial_state, (0.0, 3.0))
    # plei.pdf 표 II.6.2의 위치 14개다.
    reference = [
        0.3706139143970502, 0.3237284092057233e1, -0.3222559032418324e1,
        0.6597091455775310, 0.3425581707156584, 0.1562172101400631e1,
        -0.7003092922212495, -0.3943437585517392e1, -0.3271380973972550e1,
        0.5225081843456543e1, -0.2590612434977470e1, 0.1198213693392275e1,
        -0.2429682344935824, 0.1091449240428980e1,
    ]
    return NonstiffProblem("pleiades", problem, state -> pleiades_scd(state, reference))
end

function nonstiff_problems()
    eccentricities = (0.1, 0.3, 0.5, 0.7, 0.9)
    kepler_problems = map(kepler_problem, eccentricities)
    return (kepler_problems..., arenstorf_problem(), pleiades_problem())
end
