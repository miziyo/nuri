# 작업 312k: Simplified Induction Motor 시험 모델과 기준해.
#
# 시험 모델 (PC Simscape 측정 lib_electrical_312k_probe.m의 motor_load0, motor_load0p2와 같음): 블록 기본값
# (정격 매개변수, 825 W, 3500 rpm, 200 V, 60 Hz, 2.7 A, 효율 95 %, J 1e-3, B 1e-4), 0 rpm에서 기동,
# 0.05 s에 부하 토크 (회전을 막는 방향) 0 또는 0.2 N·m. 0.5 s, 2000 걸음.
# 출력: ω [rad/s], 미끄럼, W [W], VAR [var].
# 기준해: 블록 코드와 따로 쓴 정격 등가 회로 (docs/problems/312k-pc-probe.md 3절)와 J dω/dt = T − B ω − T_L을
# NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼다. 0.05 s는 구간 끝이다.
module ElectricalSimplifiedInductionMotorFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export MOTOR_CASES, motor_case_system, motor_reference_outputs, motor_relative_error

const MOTOR_CASES = Dict("M1" => (load_N_m=0.0, record="motor_load0"), "M2" => (load_N_m=0.2, record="motor_load0p2"))
const STOP_S = 0.5
const STEPS = 2000
const LOAD_TIME_S = 0.05

function motor_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "motor", SimplifiedInductionMotor(), "r", "ground")
    add_component!(network, "load", ControlledTorqueSource(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    # 부하는 회전을 막으므로 R 포트에 음의 토크다.
    add_block!(system, "load", Step(LOAD_TIME_S, 0.0, -MOTOR_CASES[name].load_N_m; zero_crossing=true))
    connect!(system, ("load", 1), ("net", 1))
    return system
end

# 정격 매개변수에서 구한 상수 (PC 측정 3절의 식).
function rated_constants()
    power_W = 825.0
    current_A = 2.7
    line_V = 200.0
    slip_rated = 1 - 3500 / 3600
    rotor_Ohm = power_W * slip_rated / ((1 - slip_rated) * 3 * current_A^2)
    stator_Ohm = power_W * (100 / 95 - 1) / (3 * current_A^2) - rotor_Ohm
    reactance_Ohm = sqrt((line_V / (sqrt(3) * current_A))^2 - (stator_Ohm + rotor_Ohm / slip_rated)^2)
    return (R1=stator_Ohm, R2=rotor_Ohm, X=reactance_Ohm, V=line_V / sqrt(3), ws=2pi * 60)
end

# 미끄럼 s에서 고정자 전류 (복소수)와 토크. I = V/(R₁ + R₂/s + jX), T = 3 |I|² R₂/(s ω_s).
function steady_point(constants, speed_rad_s)
    slip = 1 - speed_rad_s / constants.ws
    impedance_times_slip = complex(slip * constants.R1 + constants.R2, slip * constants.X)
    current = constants.V * slip / impedance_times_slip
    torque = 3 * constants.V^2 * slip * constants.R2 / (abs2(impedance_times_slip) * constants.ws)
    return slip, current, torque
end

function motor_reference_outputs(name, times_s)
    constants = rated_constants()
    load_N_m = MOTOR_CASES[name].load_N_m
    inertia = 1e-3
    damping = 1e-4
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    grid = sort(unique(vcat(times_s, LOAD_TIME_S)))
    speeds = Dict(0.0 => 0.0)
    x = [0.0]
    for k in 2:length(grid)
        # 부하가 걸리는 구간의 오른쪽 끝 값은 다음 구간 식으로 정해야 하므로 구간 가운데 시각으로 부하를 고른다.
        middle = (grid[k - 1] + grid[k]) / 2
        load = middle < LOAD_TIME_S ? 0.0 : load_N_m
        problem = ODEProblem((dx, x, t) -> begin
            _, _, torque = steady_point(constants, x[1])
            dx[1] = (torque - damping * x[1] - load) / inertia
            return nothing
        end, x, (grid[k - 1], grid[k]))
        x = solve_ode(problem, method).x[:, end]
        speeds[grid[k]] = x[1]
    end
    values = zeros(4, length(times_s))
    for (column, t) in enumerate(times_s)
        speed = speeds[t]
        slip, current, _ = steady_point(constants, speed)
        power = 3 * constants.V * conj(current)
        values[:, column] = [speed, slip, real(power), imag(power)]
    end
    return values
end

# 행마다 최대 크기로 나눈 오차의 최댓값.
function motor_relative_error(result, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
