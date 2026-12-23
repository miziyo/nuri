# 작업 178: S-R Latch의 되먹임 규칙을 Simscape 기록과 비교하고, 출력이 잡히는 순간의 표를 만든다. 정보용이고 판정은 없다.
#
# 사용: julia --project=. benchmarks/compare/simscape_latch_rule.jl
# 규칙 (단자 측정에서 찾음): f(v) = clamp((v − V_IL)/(V_IH − V_IL), 0, 1)일 때
#     u = 0 (v_S > V_IL이고 v_R > V_IL),  u = (1 − f(v_R)) min(1, f(v_S) + f(v_Q)) (그 밖)
#     C_out dv_Q/dt = (V_OL + (V_OH − V_OL) u − v_Q)/R_out − i_부하,  C_out = t_pd/R_out
# 출력이 V_IL을 넘으면 되먹임이 커져 스스로 V_OH까지 간다. 그래서 잡히는 전압이 한 값이 아니다.
# 기록: simscape_lib_electrical_sequential_logic_S4.csv, simscape_lib_electrical_latch_probe_*.csv.
module SimscapeLatchRule

using DelimitedFiles
using Printf

const LOW_INPUT_V = 2.0
const HIGH_INPUT_V = 3.0
const LOW_OUTPUT_V = 0.1
const HIGH_OUTPUT_V = 5.0
const OUTPUT_OHM = 25.0
const OUTPUT_F = 1e-6 / OUTPUT_OHM

input_level(voltage) = clamp((voltage - LOW_INPUT_V) / (HIGH_INPUT_V - LOW_INPUT_V), 0.0, 1.0)

function latch_level(set_V, reset_V, output_V)
    if set_V > LOW_INPUT_V && reset_V > LOW_INPUT_V
        return 0.0
    end
    return (1 - input_level(reset_V)) * min(1.0, input_level(set_V) + input_level(output_V))
end

# 상태 [v_Q, 부하 축전기 전압]의 도함수. 부하 축전기는 1 Ω을 거쳐 붙는다 (없으면 용량 0).
function derivative(state, set_V, reset_V, load_Ohm, load_F)
    output_V, load_V = state
    source_V = LOW_OUTPUT_V + (HIGH_OUTPUT_V - LOW_OUTPUT_V) * latch_level(set_V, reset_V, output_V)
    branch_A = load_F > 0 ? output_V - load_V : 0.0
    output_rate = ((source_V - output_V) / OUTPUT_OHM - output_V / load_Ohm - branch_A) / OUTPUT_F
    load_rate = load_F > 0 ? branch_A / load_F : 0.0
    return (output_rate, load_rate)
end

add(state, rate, dt) = (state[1] + dt * rate[1], state[2] + dt * rate[2])

# 4차 Runge–Kutta, 걸음 2 ns 이하. inputs(t)는 (v_S, v_R)이다.
function simulate_latch(times_s, inputs, start_V, load_Ohm, load_F)
    state = (start_V, start_V)
    outputs = [start_V]
    for k in 2:length(times_s)
        count = max(1, ceil(Int, (times_s[k] - times_s[k - 1]) / 2e-9))
        dt = (times_s[k] - times_s[k - 1]) / count
        for i in 0:(count - 1)
            t = times_s[k - 1] + i * dt
            slope(x, time) = derivative(x, inputs(time)..., load_Ohm, load_F)
            k1 = slope(state, t)
            k2 = slope(add(state, k1, dt / 2), t + dt / 2)
            k3 = slope(add(state, k2, dt / 2), t + dt / 2)
            k4 = slope(add(state, k3, dt), t + dt)
            mean = ((k1[1] + 2k2[1] + 2k3[1] + k4[1]) / 6, (k1[2] + 2k2[2] + 2k3[2] + k4[2]) / 6)
            state = add(state, mean, dt)
        end
        push!(outputs, state[1])
    end
    return outputs
end

read_record(name) = Float64.(readdlm(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_$name.csv"), ','; skipstart=1))

function interpolate(times_s, values, t)
    k = clamp(searchsortedlast(times_s, t), 1, length(times_s) - 1)
    weight = (t - times_s[k]) / (times_s[k + 1] - times_s[k])
    return values[k] + weight * (values[k + 1] - values[k])
end

# 기록에서 출력이 level을 처음 넘는 순간의 (시각, S, R).
function crossing(data, level)
    for k in 2:size(data, 1)
        if data[k - 1, 4] < level <= data[k, 4]
            weight = (level - data[k - 1, 4]) / (data[k, 4] - data[k - 1, 4])
            return ntuple(c -> data[k - 1, c] + weight * (data[k, c] - data[k - 1, c]), 3)
        end
    end
    return (NaN, NaN, NaN)
end

function run()
    # S4의 기록은 S-R Latch의 식을 고친 뒤에 저장소에 넣는다. 그 전에는 건너뛴다.
    if isfile(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_sequential_logic_S4.csv"))
        data = read_record("sequential_logic_S4")
        sines(t) = (2.5 + 2.5 * sin(2pi * 2.5e3 * t + 0.3), 2.5 + 2.5 * sin(2pi * 1.5e3 * t + 1.0))
        outputs = simulate_latch(data[:, 1], sines, data[1, 2], 1e4, 0.0)
        @printf("S4 규칙과 기록의 최대 상대 오차 %.2e\n", maximum(abs, outputs .- data[:, 2]) / maximum(abs, data[:, 2]))
    end
    println("사례  오차     | v_Q = 2.0 V일 때 t [us], S, R | v_Q = 2.5 V일 때 t [us], S, R | 마지막 v_Q")
    loads = Dict('a' => (1e4, 0.0), 'b' => (50.0, 0.0), 'c' => (1e4, 100e-9), '2' => (50.0, 0.0))
    for name in ("R1a", "R2a", "R3a", "R1b", "R2b", "R3b", "R1c", "R2c", "R3c", "H1", "H2", "C21", "C23", "C27", "C50", "K23")
        record = read_record("latch_probe_$name")
        inputs(t) = (interpolate(record[:, 1], record[:, 2], t), interpolate(record[:, 1], record[:, 3], t))
        result = simulate_latch(record[:, 1], inputs, record[1, 4], get(loads, last(name), (1e4, 0.0))...)
        error = maximum(abs, result .- record[:, 4]) / maximum(abs, record[:, 4])
        first_point = crossing(record, 2.0)
        second_point = crossing(record, 2.5)
        if first(name) != 'R'
            @printf("%-4s %.1e\n", name, error)
            continue
        end
        @printf("%-4s %.1e | %8.2f %.3f %.3f | %8.2f %.3f %.3f | %.4f\n", name, error, first_point[1] * 1e6, first_point[2],
            first_point[3], second_point[1] * 1e6, second_point[2], second_point[3], record[end, 4])
    end
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    SimscapeLatchRule.run()
end
