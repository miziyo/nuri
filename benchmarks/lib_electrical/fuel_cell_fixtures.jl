# 작업 320d: Fuel Cell Equivalent Circuit의 시험 모델 F1~F3과 독립 기준해를 만든다.
#
# 모두 ControlledCurrentSource로 셀 전류 I (+ 단자에서 나감)를 준다 (원천 입력 u = −I).
# 회로망 출력은 [I, R_mem, λ₁ … λ_N, V]다. 전류는 늘 I₀ (0.04777 A)보다 커서 Simscape 식 영역 안이다.
# - F1: 기본값 (RH 1, 조각 3, 상수 D·끌림), I = 10 A. 0~300 s.
# - F2: λ 방식 (λ_a 10, λ_c 14, 처음 12), 조각 4, 경험식 D·끌림 (배율 0.8), 온도 입력 333.15 K,
#       I = 6 + 4 sin(2π t/100) A. 0~300 s.
# - F3: RH 입력 (양극 0.6 → 1.1 at 100 s, 음극 0.9), 처음 RH 0.8, 표 D·끌림, T 320 K, I = 8 A. 0~300 s.
# 기준해는 부품 코드와 따로 쓴 조각 물 수지 식을 NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼다.
module ElectricalFuelCellFixtures

using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export FUEL_CELL_CASE_NAMES, FUEL_CELL_CASES, fuel_cell_case_system, fuel_cell_reference_outputs,
    fuel_cell_relative_error

const FUEL_CELL_CASE_NAMES = ("F1", "F2", "F3")
const FUEL_CELL_CASES = Dict(
    "F1" => (stop_s=300.0, steps=600),
    "F2" => (stop_s=300.0, steps=600),
    "F3" => (stop_s=300.0, steps=600))

# 경계 λ는 출력에 들어가지 않으므로 바뀜 시각을 기록 점에 둔다 (기준해 구간 끝과 맞음).
const STEP_TIME_S = 100.0

function fuel_cell_component(name)
    if name == "F2"
        return FuelCellEquivalentCircuit(; moisture_mode=:lambda, anode_lambda=10, cathode_lambda=14,
            initial_lambda=12, slices=4, diffusion_mode=:heuristic, drag_mode=:heuristic, drag_scale=0.8,
            temperature_input=true)
    elseif name == "F3"
        return FuelCellEquivalentCircuit(; moisture_inputs=true, initial_humidity=0.8, diffusion_mode=:table,
            drag_mode=:table, temperature_K=320)
    end
    return FuelCellEquivalentCircuit()
end

function fuel_cell_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "cell", fuel_cell_component(name), "p", "ground")
    add_component!(network, "load", ControlledCurrentSource(), "p", "ground")
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    if name == "F1"
        add_block!(system, "current", Constant(-10.0))
    elseif name == "F2"
        add_block!(system, "current", SineWave(; amplitude=-4, bias=-6, frequency_Hz=0.01))
        add_block!(system, "temperature", Constant(333.15))
    else
        add_block!(system, "current", Constant(-8.0))
        add_block!(system, "anode", Step(STEP_TIME_S, 0.6, 1.1; zero_crossing=true))
        add_block!(system, "cathode", Constant(0.9))
    end
    add_block!(system, "net", NetworkBlock(network))
    # 회로망 입력은 부품 순서다: 셀 입력 (F2 [T], F3 [RH_a, RH_c]) 다음에 원천 전류.
    if name == "F1"
        connect!(system, ("current", 1), ("net", 1))
    elseif name == "F2"
        connect!(system, ("temperature", 1), ("net", 1))
        connect!(system, ("current", 1), ("net", 2))
    else
        connect!(system, ("anode", 1), ("net", 1))
        connect!(system, ("cathode", 1), ("net", 2))
        connect!(system, ("current", 1), ("net", 3))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 블록 코드와 따로 쓴 식.

const FARADAY = 96485.33212331
const E0 = 1.23
const TAFEL_B = 0.0136
const EXCHANGE_I0 = 0.04777
const AREA = 14.8e-4
const THICKNESS = 0.127e-3
const DENSITY = 1900.0
const MOLAR_MASS = 1.4
const RC_R = 5e-3
const RC_TAU = 100.0

function springer_lambda(a)
    if a <= 1
        return 0.043 + 17.81 * a - 39.85 * a^2 + 36 * a^3
    end
    return 14.003 + 1.4 * (a - 1)
end

# 표 선형 보간, 범위 밖은 끝 값.
function table_value(points, values, x)
    if x <= points[1]
        return values[1]
    elseif x >= points[end]
        return values[end]
    end
    k = searchsortedlast(points, x)
    return values[k] + (values[k + 1] - values[k]) * (x - points[k]) / (points[k + 1] - points[k])
end

function case_settings(name)
    if name == "F2"
        return (slices=4, temperature=333.15, lambda0=12.0, current=t -> 6 + 4 * sin(2pi * 0.01 * t),
            boundary=t -> (10.0, 14.0),
            diffusion=(lambdas, T) -> begin
                mean = sum(lambdas) / length(lambdas)
                1e-10 * exp(2416 * (1 / 303.15 - 1 / T)) * (2.563 - 0.33 * mean + 0.0264 * mean^2 - 0.000671 * mean^3)
            end,
            drag=lambda -> 0.8 * (0.0029 * lambda^2 + 0.05 * lambda))
    elseif name == "F3"
        return (slices=3, temperature=320.0, lambda0=springer_lambda(0.8), current=t -> 8.0,
            boundary=t -> (springer_lambda(t < STEP_TIME_S ? 0.6 : 1.1), springer_lambda(0.9)),
            diffusion=(lambdas, T) -> table_value([0.0, 400.0], [1e-10, 1.5e-10], T),
            drag=lambda -> table_value([1.0, 14.0, 20.0], [1.0, 2.5, 2.5], lambda))
    end
    return (slices=3, temperature=303.15, lambda0=springer_lambda(1.0), current=t -> 10.0,
        boundary=t -> (springer_lambda(1.0), springer_lambda(1.0)), diffusion=(lambdas, T) -> 1.5e-10,
        drag=lambda -> 2.5)
end

function membrane_resistance(lambdas, T, slices)
    slice = THICKNESS / slices
    total = 0.0
    for lambda in lambdas
        sigma = 100 * (0.005139 * lambda - 0.00326) * exp(1268 * (1 / 303.15 - 1 / T))
        total += slice / (sigma * AREA)
    end
    return max(total, 1e-6)
end

function fuel_cell_reference_outputs(name, times_s)
    settings = case_settings(name)
    N = settings.slices
    slice = THICKNESS / N
    storage = AREA * slice * DENSITY / MOLAR_MASS
    diffusion_factor = AREA * DENSITY / (MOLAR_MASS * slice)
    drag_factor = 1 / (22 * FARADAY)
    # 모드 바뀜 시각은 구간 끝이므로 구간 시작 시각 (t_mode)으로 경계 λ를 정한다.
    function rhs!(dx, x, t, t_mode)
        current = settings.current(t)
        lambdas = x[1:N]
        anode, cathode = settings.boundary(t_mode)
        D = settings.diffusion(lambdas, settings.temperature)
        # 양극 면: 확산만 들어온다.
        inflow = diffusion_factor * D * (anode - lambdas[1])
        for k in 1:N
            neighbour = k < N ? lambdas[k + 1] : cathode
            outflow = diffusion_factor * D * (lambdas[k] - neighbour) + drag_factor * settings.drag(lambdas[k]) *
                current * lambdas[k]
            dx[k] = (inflow - outflow) / storage
            inflow = outflow
        end
        dx[N + 1] = (RC_R * current - x[N + 1]) / RC_TAU
        return nothing
    end
    function output(x, t)
        current = settings.current(t)
        lambdas = x[1:N]
        resistance = membrane_resistance(lambdas, settings.temperature, N)
        voltage = E0 - TAFEL_B * log(current / EXCHANGE_I0) - current * resistance - x[N + 1]
        return vcat(current, resistance, lambdas, voltage)
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    state = vcat(fill(settings.lambda0, N), 0.0)
    values = reduce(hcat, [output(state, times_s[1])])
    for k in 2:length(times_s)
        t_start = times_s[k - 1]
        segment_rhs!(dx, x, t) = rhs!(dx, x, t, t_start)
        problem = ODEProblem(segment_rhs!, state, (t_start, times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state, times_s[k]))
    end
    return values
end

function fuel_cell_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
