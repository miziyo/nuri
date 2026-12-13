# 054 시운전: Nuri 케이스의 실행 시간과 정확도를 잰다.
# 사용: julia --project=. prototypes/054-trial-run/trial_timing.jl <결과.csv>
# 풀이기: BDF, NDF (모든 예제). msd_controller는 Simscape가 ode45를 고르므로 DOPRI5도 잰다.
# 허용 오차: rtol = atol = 1e-3 (예제 원래 값)과 1e-6. 최대 간격은 케이스 값 (Simscape 원래 값과 같음).
# 시간: 케이스에서 만든 시스템으로 simulate만 잰다 (케이스 읽기와 시스템 조립은 뺀다).
#   0.1 s 이상인 묶음을 7번 재고 처음 2번을 버린 평균을 한 번 실행으로 나눈다 [s].
# 정확도: results/<이름>_ref.csv (Simscape 1e-10)와 비교한 변수별 max|y − y_ref| / (y_ref 범위)의 최댓값.
# CSV 열: problem,solver,tolerance,err,time_s

using NuriCore
using NuriNetwork
using NuriSystem
using TOML

const HERE = @__DIR__

# 이름 → (케이스 파일, 기준해 열 순서와 같은 Nuri 출력 열; "" 이면 그 기준 열을 쓰지 않음).
const EXAMPLES = [
    ("iron_rod_lumped", "cases/iron_rod_lumped.toml", ["rod:1", "rod:2"]),
    ("iron_rod_segmented", "cases/iron_rod_segmented.toml", ["rod:1", "rod:2", "rod:3", "rod:4", "rod:5", "rod:6"]),
    ("simple_mechanical", "cases/simple_mechanical.toml", ["net:1", "net:2", "net:3", "net:4"]),
    ("hard_stop", "cases/hard_stop.toml", ["net:1", "net:3", "", ""]),
    ("stick_slip", "cases/stick_slip.toml", ["net:1", "net:2", ""]),
    ("msd_controller", "cases/msd_controller.toml", ["net:1", "net:2"]),
    ("rc_circuit", "cases/rc_circuit.toml", ["net:1"]),
    ("rc_cascaded", "cases/rc_cascaded.toml", ["net:1", ""]),
    ("motor_thermal", "local/motor_thermal.toml", ["motor:1", "motor:2", "motor:3", "motor:4", "motor:5", "motor:6", "motor:7"]),
]
const TOLERANCES = (1e-3, 1e-6)

function read_reference(name)
    lines = readlines(joinpath(HERE, "results", "$(name)_ref.csv"))
    rows = [parse.(Float64, split(line, ",")) for line in lines[2:end]]
    return reduce(vcat, permutedims.(rows))
end

# 케이스의 [simulation]에서 풀이기와 허용 오차만 바꾼 시스템, 방법, 시간 설정을 만든다.
function prepare(case_path, method_name, tolerance)
    params = TOML.parsefile(case_path)
    simulation = params["simulation"]
    simulation["method"] = method_name
    simulation["relative_tolerance"] = tolerance
    simulation["absolute_tolerance"] = tolerance
    case = NuriCore.Case(params["case"]["name"], "system", params)
    system = NuriSystem.system_from_case(case)
    method = NuriSystem.simulation_method(simulation)
    return system, method, Float64(simulation["t_end"]), Int(simulation["n_steps"])
end

function relative_error(result, reference, columns)
    worst = 0.0
    for (i, column) in enumerate(columns)
        if isempty(column)
            continue
        end
        block, row = split(column, ":")
        values = vec(result.outputs[String(block)][parse(Int, row), :])
        reference_values = reference[:, i + 1]
        if length(values) != length(reference_values)
            throw(ArgumentError("output count $(length(values)) differs from reference $(length(reference_values))"))
        end
        range = maximum(reference_values) - minimum(reference_values)
        worst = max(worst, maximum(abs.(values .- reference_values)) / range)
    end
    return worst
end

function timed_simulate(system, method, t_end, n_steps)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            simulate(system, method; t_end, n_steps)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = elapsed_ns / repeats / 1e9
    end
    return sum(samples_s[3:7]) / 5
end

function main(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,tolerance,err,time_s")
        for (name, case_file, columns) in EXAMPLES
            reference = read_reference(name)
            methods = name == "msd_controller" ? ("bdf", "ndf", "dopri5") : ("bdf", "ndf")
            for tolerance in TOLERANCES
                for method_name in methods
                    system, method, t_end, n_steps = prepare(joinpath(HERE, case_file), method_name, tolerance)
                    first = simulate(system, method; t_end, n_steps)
                    second = simulate(system, method; t_end, n_steps)
                    if first.outputs != second.outputs
                        throw(ErrorException("$name: repeated simulate on one system gave different outputs"))
                    end
                    err = relative_error(first, reference, columns)
                    time_s = timed_simulate(system, method, t_end, n_steps)
                    println(io, "$name,$method_name,$tolerance,$err,$time_s")
                    println("$name $method_name $tolerance: err $(round(err; sigdigits=3)), $(round(time_s; sigdigits=4)) s")
                    flush(io)
                end
            end
        end
    end
end

main(ARGS[1])
