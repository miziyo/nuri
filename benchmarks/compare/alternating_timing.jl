# docs/timing-method.md의 번갈아 측정과 합격 판정을 실행한다.
# 사용: julia --project=. benchmarks/compare/alternating_timing.jl <name> [cycles] [output_dir]
#   name        측정 이름. 아래 MEASUREMENTS의 키 (nonstiff, events, events_system, electrical, mechanical, thermal, magnetic, electrical_twoports, electrical_variable, actuator, pendulum, signal, delay, discrete, vector, slider_crank, friction_stop, impact, clutch, brake, cone, disc_brake, detent, dog_clutch, backlash_dog_clutch, modal_dog_clutch, friction_dog_clutch, synchronizer, planetary, gears, gears_load, gears_backlash)
#   cycles      회차 수 (기본 10. 판정 규칙은 3회차, 시험 측정 최대 0.7 초과면 10회차: docs/timing-method.md). 한 회차는 Nuri 측정 한 번과 MATLAB 측정 한 번이다.
#   output_dir  회차별 CSV를 쓸 폴더 (기본: 임시 폴더)
# MATLAB 실행 파일은 환경 변수 MATLAB_EXE, PATH의 matlab, R2026a 기본 설치 경로 순서로 찾는다.
# 두 측정의 CSV 형식: problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s
# 이 스크립트는 판정 결과를 출력만 한다. 불합격이어도 오류를 던지지 않는다.

using Printf

const ROOT = normpath(joinpath(@__DIR__, "..", ".."))
const MATLAB_FOLDER = joinpath(ROOT, "benchmarks", "matlab")

# 측정 이름 → (Nuri 측정 스크립트, MATLAB 함수 이름, 비교 쌍, 보고만 할 쌍).
# 두 프로그램 모두 첫 인자로 받은 CSV 경로에 쓴다.
# pairs: (Nuri solver, MATLAB solver). 같은 방법끼리만 비교한다 (docs/timing-method.md).
# report_only: (problem, Nuri solver, MATLAB solver). 시간 비를 출력하지만 판정에는 넣지 않는다.
const MEASUREMENTS = Dict(
    "nonstiff" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "nonstiff_work_precision.jl"),
                   matlab_function="ode45_nonstiff",
                   pairs=[("dopri5", "ode45")],
                   report_only=Tuple{String, String, String}[]),
    # 작업 015: NuriODE 층 ↔ MATLAB 풀이기 + Events.
    "events" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "events_work_precision.jl"),
                 matlab_function="c21_events",
                 pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                 report_only=Tuple{String, String, String}[]),
    # 작업 015: NuriSystem 층 ↔ Simulink. 연속 접촉의 DOPRI5 ↔ ode45 쌍은 015에서 보고만 했고 작업 016부터 판정한다.
    "events_system" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "events_system_work_precision.jl"),
                        matlab_function="c21_simulink",
                        pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                        report_only=Tuple{String, String, String}[]),
    "electrical" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "electrical_work_precision.jl"),
                     matlab_function="simscape_electrical",
                     pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                     report_only=[("c21_pwl", "dopri5", "ode45"), ("c21_shockley", "dopri5", "ode45")]),
    "mechanical" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "mechanical_work_precision.jl"),
                     matlab_function="simscape_mechanical_timing",
                     pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                     report_only=Tuple{String, String, String}[]),
    "thermal" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "thermal_work_precision.jl"),
                  matlab_function="simscape_thermal_timing",
                  pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                  report_only=Tuple{String, String, String}[]),
    "magnetic" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "magnetic_work_precision.jl"),
                   matlab_function="simscape_magnetic_timing",
                   pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                   report_only=Tuple{String, String, String}[]),
    "electrical_twoports" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "electrical_twoports_work_precision.jl"),
                             matlab_function="simscape_electrical_twoports_timing",
                             pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                             report_only=Tuple{String, String, String}[]),
    "electrical_variable" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "electrical_variable_work_precision.jl"),
                              matlab_function="simscape_electrical_variable_timing",
                              pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                              report_only=Tuple{String, String, String}[]),
    "actuator" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "actuator_work_precision.jl"),
                   matlab_function="simscape_actuator_timing",
                   pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                   report_only=Tuple{String, String, String}[]),
    "pendulum" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "pendulum_work_precision.jl"),
                   matlab_function="c21_pendulum",
                   pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                   report_only=Tuple{String, String, String}[]),
    "signal" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "signal_work_precision.jl"),
                 matlab_function="simscape_signal_timing",
                 pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                 report_only=Tuple{String, String, String}[]),
    "delay" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "delay_work_precision.jl"),
                matlab_function="simscape_delay_timing",
                pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                report_only=Tuple{String, String, String}[]),
    "discrete" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "discrete_work_precision.jl"),
                   matlab_function="simscape_discrete_timing",
                   pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                   report_only=Tuple{String, String, String}[]),
    "vector" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "vector_work_precision.jl"),
                 matlab_function="simscape_vector_timing",
                 pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                 report_only=Tuple{String, String, String}[]),
    "slider_crank" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "slider_crank_work_precision.jl"),
                       matlab_function="simscape_slider_crank_timing",
                       pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                       report_only=Tuple{String, String, String}[]),
    "friction_stop" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "friction_stop_work_precision.jl"),
                        matlab_function="simscape_friction_stop_timing",
                        pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                        report_only=Tuple{String, String, String}[]),
    "impact" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "impact_work_precision.jl"),
                 matlab_function="simscape_impact_timing",
                 pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                 report_only=Tuple{String, String, String}[]),
    "clutch" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "clutch_work_precision.jl"),
                 matlab_function="simscape_clutch_timing",
                 pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                 report_only=Tuple{String, String, String}[]),
    # 작업 033: 자동 절대 허용치를 켠 Nuri 측정 ↔ Simscape (기본 AutoScaleAbsTol 켬).
    "brake" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "brake_work_precision.jl"),
                matlab_function="simscape_brake_timing",
                pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                report_only=Tuple{String, String, String}[]),
    # 작업 034: 033과 같이 자동 절대 허용치를 켠 Nuri 측정 ↔ Simscape (기본 AutoScaleAbsTol 켬).
    "cone" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "cone_work_precision.jl"),
               matlab_function="simscape_cone_timing",
               pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
               report_only=Tuple{String, String, String}[]),
    # 작업 036: 033, 034와 같이 자동 절대 허용치를 켠 Nuri 측정 ↔ Simscape (기본 AutoScaleAbsTol 켬).
    "disc_brake" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "disc_brake_work_precision.jl"),
                     matlab_function="simscape_disc_brake_timing",
                     pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                     report_only=Tuple{String, String, String}[]),
    # 작업 037: Nuri 측정은 자동 절대 허용치를 끈 기본값이다 (docs/timing-method.md). MATLAB 쪽은 simscape_detent_timing.m이다.
    "detent" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "detent_work_precision.jl"),
                 matlab_function="simscape_detent_timing",
                 pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                 report_only=Tuple{String, String, String}[]),
    # 작업 038: 037과 같이 자동 절대 허용치를 끈 기본값이다. MATLAB 쪽은 simscape_dog_clutch_timing.m이다.
    "dog_clutch" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "dog_clutch_work_precision.jl"),
                     matlab_function="simscape_dog_clutch_timing",
                     pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                     report_only=Tuple{String, String, String}[]),
    # 작업 039: 037, 038과 같이 자동 절대 허용치를 끈 기본값이다. MATLAB 쪽은 simscape_backlash_dog_clutch_timing.m이다.
    "backlash_dog_clutch" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "backlash_dog_clutch_work_precision.jl"),
                              matlab_function="simscape_backlash_dog_clutch_timing",
                              pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                              report_only=Tuple{String, String, String}[]),
    # 작업 040: 037~039와 같이 자동 절대 허용치를 끈 기본값이다. MATLAB 쪽은 simscape_modal_dog_clutch_timing.m이다.
    "modal_dog_clutch" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "modal_dog_clutch_work_precision.jl"),
                           matlab_function="simscape_modal_dog_clutch_timing",
                           pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                           report_only=Tuple{String, String, String}[]),
    # 작업 041: 037~040과 같이 자동 절대 허용치를 끈 기본값이다. MATLAB 쪽은 simscape_friction_dog_clutch_timing.m이다.
    "friction_dog_clutch" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "friction_dog_clutch_work_precision.jl"),
                              matlab_function="simscape_friction_dog_clutch_timing",
                              pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                              report_only=Tuple{String, String, String}[]),
    # 작업 046: 037~041과 같이 자동 절대 허용치를 끈 기본값이다. MATLAB 쪽은 simscape_synchronizer_timing.m이다.
    "synchronizer" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "synchronizer_work_precision.jl"),
                       matlab_function="simscape_synchronizer_timing",
                       pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                       report_only=Tuple{String, String, String}[]),
    "planetary" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "planetary_work_precision.jl"),
                    matlab_function="simscape_planetary_timing",
                    pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                    report_only=Tuple{String, String, String}[]),
    # 작업 051의 기어 손실 시험 모델 16개를 측정한다.
    "gears" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "gears_work_precision.jl"),
                matlab_function="simscape_gears_timing",
                pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                report_only=Tuple{String, String, String}[]),
    # 작업 051a의 부하 의존 및 가변 효율 기어 시험 모델 7개를 측정한다.
    "gears_load" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "gears_load_work_precision.jl"),
                     matlab_function="simscape_gears_load_timing",
                     pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                     report_only=Tuple{String, String, String}[]),
    # 작업 051b: Nuri는 물리 기준해를, Simscape는 BL5와 BL8에서 각 모델의 자체 기준해를 쓴다.
    "gears_backlash" => (nuri_script=joinpath(ROOT, "benchmarks", "compare", "gears_backlash_work_precision.jl"),
                         matlab_function="simscape_gears_backlash_timing",
                         pairs=[("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s")],
                         report_only=Tuple{String, String, String}[]),
)

# 쌍마다 같은 정확도로 맞춘 점이 이만큼 있어야 판정한다. 적으면 불합격이다 (docs/timing-method.md).
const MINIMUM_MATCHED_POINTS = 5

function matlab_executable()
    if haskey(ENV, "MATLAB_EXE")
        return ENV["MATLAB_EXE"]
    end
    found = Sys.which("matlab")
    if !isnothing(found)
        return found
    end
    return "C:/Program Files/MATLAB/R2026a/bin/matlab.exe"
end

function run_nuri(measurement, csv_path)
    julia = Base.julia_cmd()
    run(`$julia --project=$ROOT --startup-file=no $(measurement.nuri_script) $csv_path`)
    return nothing
end

function run_matlab(measurement, csv_path)
    # MATLAB 문자열 안에서는 경로의 역슬래시를 슬래시로 바꿔 이스케이프 문제를 피한다.
    folder = replace(MATLAB_FOLDER, '\\' => '/')
    target = replace(csv_path, '\\' => '/')
    statement = "cd('$folder'); $(measurement.matlab_function)('$target');"
    run(`$(matlab_executable()) -batch $statement`)
    return nothing
end

function read_rows(path)
    lines = readlines(path)
    header = split(lines[1], ',')
    rows = Dict{String, String}[]
    for line in lines[2:end]
        if isempty(strip(line))
            continue
        end
        row = Dict{String, String}()
        for (key, value) in zip(header, split(line, ','))
            row[String(key)] = String(value)
        end
        push!(rows, row)
    end
    return rows
end

# 한 문제, 한 풀이기의 (scd, 값) 점. scd가 유한하지 않은 행(정확도 지표를 만들지 못한 실행)은 뺀다.
function problem_points(rows, problem, solver, column)
    points = Tuple{Float64, Float64}[]
    for row in rows
        if row["problem"] == problem && row["solver"] == solver
            scd = parse(Float64, row["scd"])
            if isfinite(scd)
                push!(points, (scd, parse(Float64, row[column])))
            end
        end
    end
    return sort!(points; by=first)
end

# 정확도 scd에서의 값을 log(값)의 선형 보간으로 구한다. 관측 범위 밖이면 NaN이다.
function value_at_accuracy(points, scd)
    if isempty(points) || scd < first(points)[1] || scd > last(points)[1]
        return NaN
    end
    right = searchsortedfirst(first.(points), scd)
    if points[right][1] == scd
        return points[right][2]
    end
    left = right - 1
    fraction = (scd - points[left][1]) / (points[right][1] - points[left][1])
    log_left = log(points[left][2])
    log_right = log(points[right][2])
    return exp(log_left + fraction * (log_right - log_left))
end

# 회차 하나의 점별 비 (Nuri ÷ MATLAB). 점은 (문제, Nuri solver, MATLAB solver, MATLAB 허용 오차)다.
function cycle_ratios(nuri_rows, matlab_rows, column, pairs)
    ratios = Dict{NTuple{4, String}, Float64}()
    for (nuri_solver, matlab_solver) in pairs
        for row in matlab_rows
            if row["solver"] != matlab_solver
                continue
            end
            scd = parse(Float64, row["scd"])
            if !isfinite(scd)
                continue
            end
            problem = row["problem"]
            nuri_points = problem_points(nuri_rows, problem, nuri_solver, column)
            nuri_value = value_at_accuracy(nuri_points, scd)
            if isnan(nuri_value)
                continue
            end
            ratios[(problem, nuri_solver, matlab_solver, row["rtol"])] = nuri_value / parse(Float64, row[column])
        end
    end
    return ratios
end

# 회차 하나의 우위 비 (Nuri ÷ MATLAB). 2026-12-12 사용자 결정 (050b 문제 0.12).
# Nuri의 가장 나쁜 정확도가 MATLAB의 가장 좋은 정확도보다 높으면 같은 정확도로 맞출 점이 없다.
# 이때 Nuri의 가장 느슨한 점 (rtol이 가장 큰 점)의 시간을 MATLAB의 가장 빠른 시간과 비교한다.
# Nuri의 모든 점이 MATLAB의 모든 점보다 정확하므로, 이 비가 1.0 이하이면 Nuri가 더 정확하고 더 빠르다.
# 우위 조건이 맞지 않으면 NaN이다.
function cycle_dominance_ratio(nuri_rows, matlab_rows, problem, nuri_solver, matlab_solver)
    nuri_finite = [row for row in nuri_rows
        if row["problem"] == problem && row["solver"] == nuri_solver && isfinite(parse(Float64, row["scd"]))]
    matlab_finite = [row for row in matlab_rows
        if row["problem"] == problem && row["solver"] == matlab_solver && isfinite(parse(Float64, row["scd"]))]
    if isempty(nuri_finite) || isempty(matlab_finite)
        return NaN
    end
    nuri_worst_scd = minimum(parse(Float64, row["scd"]) for row in nuri_finite)
    matlab_best_scd = maximum(parse(Float64, row["scd"]) for row in matlab_finite)
    if nuri_worst_scd <= matlab_best_scd
        return NaN
    end
    loosest_row = nuri_finite[argmax([parse(Float64, row["rtol"]) for row in nuri_finite])]
    nuri_time_s = parse(Float64, loosest_row["time_s"])
    matlab_fastest_s = minimum(parse(Float64, row["time_s"]) for row in matlab_finite)
    return nuri_time_s / matlab_fastest_s
end

function median_value(values)
    sorted = sort(values)
    count = length(sorted)
    middle = (count + 1) ÷ 2
    if iseven(count)
        return (sorted[middle] + sorted[middle + 1]) / 2
    end
    return sorted[middle]
end

function judge(cycle_files, measurement)
    time_ratios = Dict{NTuple{4, String}, Vector{Float64}}()
    dominance_ratios = Dict{NTuple{3, String}, Vector{Float64}}()
    for (nuri_csv, matlab_csv) in cycle_files
        nuri_rows = read_rows(nuri_csv)
        matlab_rows = read_rows(matlab_csv)
        for (point, ratio) in cycle_ratios(nuri_rows, matlab_rows, "time_s", measurement.pairs)
            push!(get!(time_ratios, point, Float64[]), ratio)
        end
        cycle_problems = unique([row["problem"] for row in matlab_rows])
        for problem in cycle_problems
            for (nuri_solver, matlab_solver) in measurement.pairs
                ratio = cycle_dominance_ratio(nuri_rows, matlab_rows, problem, nuri_solver, matlab_solver)
                push!(get!(dominance_ratios, (problem, nuri_solver, matlab_solver), Float64[]), ratio)
            end
        end
    end
    # 호출 횟수는 잡음이 없으므로 첫 회차만 쓴다. 0(기록하지 않음)이면 표시하지 않는다.
    first_nuri, first_matlab = first(cycle_files)
    call_ratios = cycle_ratios(read_rows(first_nuri), read_rows(first_matlab), "nfevals", measurement.pairs)

    problems = sort(unique([row["problem"] for row in read_rows(first_matlab)]))
    println("같은 정확도의 시간 비 (Nuri ÷ MATLAB), 점마다 $(length(cycle_files))회차의 중앙값")
    @printf("%-12s %-16s %6s %10s %10s %12s %12s\n", "problem", "pair", "points", "median", "maximum",
        "cycles>1", "calls ratio")
    all_pass = true
    for problem in problems
        for (nuri_solver, matlab_solver) in measurement.pairs
            pair = "$nuri_solver/$matlab_solver"
            points = [point for point in keys(time_ratios)
                if point[1] == problem && point[2] == nuri_solver && point[3] == matlab_solver]
            report_only = (problem, nuri_solver, matlab_solver) in measurement.report_only
            note = report_only ? " (보고만)" : ""
            dominance = get(dominance_ratios, (problem, nuri_solver, matlab_solver), Float64[])
            dominance_every_cycle = length(dominance) == length(cycle_files) && all(isfinite, dominance)
            if length(points) < MINIMUM_MATCHED_POINTS && dominance_every_cycle
                # 모든 회차에서 Nuri의 가장 나쁜 정확도가 MATLAB의 가장 좋은 정확도보다 높다: 우위 판정.
                over_one = count(>(1.0), dominance)
                @printf("%-12s %-16s %6s %10.4f %10.4f %7d/%-4d %12s%s\n", problem, pair, "우위",
                    median_value(dominance), maximum(dominance), over_one, length(dominance), "-", note)
                if median_value(dominance) > 1.0 && !report_only
                    all_pass = false
                end
                continue
            end
            if length(points) < MINIMUM_MATCHED_POINTS
                @printf("%-12s %-16s %6d  같은 정확도로 맞춘 점이 %d개보다 적다%s\n", problem, pair, length(points),
                    MINIMUM_MATCHED_POINTS, note)
                if !report_only
                    all_pass = false
                end
                continue
            end
            medians = [median_value(time_ratios[point]) for point in points]
            over_one = sum(count(>(1.0), time_ratios[point]) for point in points)
            cycle_total = sum(length(time_ratios[point]) for point in points)
            calls = [call_ratios[point] for point in points if haskey(call_ratios, point) && isfinite(call_ratios[point])]
            calls_text = isempty(calls) ? "-" : @sprintf("%.3f", median_value(calls))
            @printf("%-12s %-16s %6d %10.4f %10.4f %7d/%-4d %12s%s\n", problem, pair, length(points),
                median_value(medians), maximum(medians), over_one, cycle_total, calls_text, note)
            if maximum(medians) > 1.0 && !report_only
                all_pass = false
            end
        end
    end
    verdict = all_pass ? "합격" : "불합격"
    println("판정 (판정 쌍마다 맞춘 점 $(MINIMUM_MATCHED_POINTS)개 이상이고 모든 점의 중앙값 ≤ 1.0, 또는 우위 비의 중앙값 ≤ 1.0): ", verdict)
    return all_pass
end

function main(arguments)
    name = arguments[1]
    if !haskey(MEASUREMENTS, name)
        throw(ArgumentError("unknown measurement $name; available: $(join(sort(collect(keys(MEASUREMENTS))), ", "))"))
    end
    measurement = MEASUREMENTS[name]
    cycles = 10
    if length(arguments) >= 2
        cycles = parse(Int, arguments[2])
    end
    output_dir = mktempdir()
    if length(arguments) >= 3
        output_dir = arguments[3]
        mkpath(output_dir)
    end
    cycle_files = Tuple{String, String}[]
    for cycle in 1:cycles
        nuri_csv = joinpath(output_dir, "$(name)_nuri_cycle$(cycle).csv")
        matlab_csv = joinpath(output_dir, "$(name)_matlab_cycle$(cycle).csv")
        println("회차 $cycle / $cycles: Nuri")
        run_nuri(measurement, nuri_csv)
        println("회차 $cycle / $cycles: MATLAB")
        run_matlab(measurement, matlab_csv)
        push!(cycle_files, (nuri_csv, matlab_csv))
    end
    println("회차별 CSV 폴더: ", output_dir)
    judge(cycle_files, measurement)
    return nothing
end

main(ARGS)
