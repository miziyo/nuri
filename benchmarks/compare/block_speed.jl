# 작업 016: 블록 시스템 경로의 속도를 모델마다 새 Julia 프로세스에서 잰다.
#
# 사용 (저장소 최상위에서):
#   julia --project=. benchmarks/compare/block_speed.jl measure 결과.csv [반복=3]
#   julia --project=. benchmarks/compare/block_speed.jl judge 결과.csv benchmarks/data/block_speed_main.csv
#   (내부용) julia --project=. benchmarks/compare/block_speed.jl worker 모델이름
#
# 재는 값 (모델마다, 새 프로세스에서):
#   first_run_s  첫 simulate 호출 시간 [s]. 컴파일을 포함한다 (패키지 읽기는 뺀다).
#   run_s        예비 실행 뒤 시간 [s]. 0.2 s 이상 묶음 5개의 최솟값 / 묶음 크기.
#   rhs_ns       우변 rhs(dx, x, t) 한 번의 시간 [ns].
#   rhs_bytes    우변 한 번의 할당 [byte].
# measure는 모델마다 프로세스를 `반복`번 띄우고 각 값의 중앙값을 쓴다.
#
# 판정 (judge, 2026-11-25 사용자 결정, docs/problems/016-block-speed.md 1.4, 1.5):
#   블록 종류가 2개 이상인 모델: run_s ≤ 0.9 × main
#   블록 종류가 1개인 모델:      run_s ≤ 1.05 × main + 3 µs
#     3 µs: 묶음 만들기와 묶음 고르기의 고정 비용 (사용자가 받아들임, 문제 기록 1.4)
#     5 %: 열 격자 같은 큰 단일 블록 모델의 체계적 손해 2~4 %(묶음 만들기 할당, 우변 호출마다 약 15 ns)와
#          프로세스 사이 흔들림 ±2 % (문제 기록 1.8)
#   모든 모델:                    rhs_bytes == 0, first_run_s ≤ main + 1.0 s

using Printf
using Statistics: median

using NuriSystem
using NuriODE: DormandPrince, BDF

include(joinpath(@__DIR__, "..", "c21_problems.jl"))
include(joinpath(@__DIR__, "..", "system_speed_models.jl"))

const MODEL_NAMES = ["two_masses", "grid100", "grid10000", "building10", "building100", "bounce", "contact"]

# 모델: 015의 C21 두 예제 (예제 파일의 DOPRI5 설정), 013의 열 모델 (BDF 1e-6, 013 비교와 같은 끝 시각).
function block_speed_models()
    contact = c21_system_case("contact")
    bounce = c21_system_case("bounce")
    bdf = BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-6)
    models = Dict{String, Any}()
    models["contact"] = (build=() -> c21_system_case("contact").system,
        method=DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11),
        t_end=contact.t_end, n_steps=contact.n_steps)
    models["bounce"] = (build=() -> c21_system_case("bounce").system,
        method=DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-8),
        t_end=bounce.t_end, n_steps=bounce.n_steps)
    models["two_masses"] = (build=two_masses_system, method=bdf, t_end=1.0, n_steps=1)
    models["building10"] = (build=() -> building_system(10), method=bdf, t_end=600.0, n_steps=1)
    models["building100"] = (build=() -> building_system(100), method=bdf, t_end=600.0, n_steps=1)
    models["grid100"] = (build=() -> heat_grid_system(10), method=bdf, t_end=0.1, n_steps=1)
    models["grid10000"] = (build=() -> heat_grid_system(100), method=bdf, t_end=0.1, n_steps=1)
    return models
end

function worker(model_name)
    models = block_speed_models()
    model = models[model_name]
    system = model.build()
    solve() = simulate(system, model.method; t_end=model.t_end, n_steps=model.n_steps)

    # 첫 실행: 컴파일을 포함한다.
    first_run_s = @elapsed solve()

    # 예비 실행 뒤: 0.2 s 이상 묶음 5개의 최솟값.
    single_s = @elapsed solve()
    repeats = max(1, ceil(Int, 0.2 / single_s))
    batch_s = [batch_time(solve, repeats) for batch in 1:5]
    run_s = minimum(batch_s) / repeats

    # 우변 한 번의 시간과 할당.
    rhs, x = NuriSystem.prepare_simulation(system)
    dx = similar(x)
    call_rhs() = rhs(dx, x, 0.0)
    call_rhs()
    call_rhs()
    rhs_bytes = @allocated call_rhs()
    calls = max(1, ceil(Int, 0.05 / max(@elapsed(call_rhs()), 1e-9)))
    rhs_s = minimum([batch_time(call_rhs, calls) for batch in 1:5]) / calls

    kinds = length(unique(typeof.(system.blocks)))
    @printf("%s,%d,%d,%.4f,%.6e,%.1f,%d\n", model_name, length(system.blocks), kinds,
        first_run_s, run_s, rhs_s * 1e9, rhs_bytes)
    return nothing
end

function batch_time(f, count)
    return @elapsed begin
        for r in 1:count
            f()
        end
    end
end

function measure(output_csv, repeat_count)
    julia = Base.julia_cmd()
    root = joinpath(@__DIR__, "..", "..")
    open(output_csv, "w") do file
        println(file, "model,blocks,kinds,first_run_s,run_s,rhs_ns,rhs_bytes")
        for model_name in MODEL_NAMES
            rows = Vector{Vector{SubString{String}}}()
            for r in 1:repeat_count
                line = readchomp(`$julia --project=$root --startup-file=no $(@__FILE__) worker $model_name`)
                push!(rows, split(last(split(line, '\n')), ','))
            end
            # 프로세스 사이의 흔들림을 줄이려고 각 값의 중앙값을 쓴다.
            values(column) = median([parse(Float64, row[column]) for row in rows])
            blocks = rows[1][2]
            kinds = rows[1][3]
            @printf(file, "%s,%s,%s,%.4f,%.6e,%.1f,%d\n", model_name, blocks, kinds,
                values(4), values(5), values(6), round(Int, values(7)))
            @printf("%-12s blocks=%s kinds=%s first_run=%.3f s run=%.4e s rhs=%.1f ns %d byte\n",
                model_name, blocks, kinds, values(4), values(5), values(6), round(Int, values(7)))
            flush(file)
        end
    end
    return nothing
end

function read_block_speed(path)
    rows = Dict{String, NamedTuple}()
    for line in readlines(path)[2:end]
        fields = split(line, ',')
        rows[fields[1]] = (kinds=parse(Int, fields[3]), first_run_s=parse(Float64, fields[4]),
            run_s=parse(Float64, fields[5]), rhs_ns=parse(Float64, fields[6]), rhs_bytes=parse(Int, fields[7]))
    end
    return rows
end

function judge(current_csv, baseline_csv)
    current = read_block_speed(current_csv)
    baseline = read_block_speed(baseline_csv)
    passed = true
    println("model         kinds   run 비   run 한계   첫 실행 차 [s]   rhs byte   판정")
    for model_name in MODEL_NAMES
        now = current[model_name]
        main = baseline[model_name]
        if now.kinds >= 2
            run_limit_s = 0.9 * main.run_s
        else
            run_limit_s = 1.05 * main.run_s + 3e-6
        end
        first_run_difference_s = now.first_run_s - main.first_run_s
        ok = now.run_s <= run_limit_s && now.rhs_bytes == 0 && first_run_difference_s <= 1.0
        passed = passed && ok
        @printf("%-12s %5d   %6.3f   %8.3f   %+14.3f   %8d   %s\n", model_name, now.kinds,
            now.run_s / main.run_s, run_limit_s / main.run_s, first_run_difference_s, now.rhs_bytes,
            ok ? "합격" : "불합격")
    end
    println("판정: ", passed ? "합격" : "불합격")
    return passed
end

function main(arguments)
    if isempty(arguments)
        throw(ArgumentError("usage: block_speed.jl measure|judge|worker ..."))
    end
    command = arguments[1]
    if command == "worker"
        worker(arguments[2])
    elseif command == "measure"
        repeat_count = length(arguments) >= 3 ? parse(Int, arguments[3]) : 3
        measure(arguments[2], repeat_count)
    elseif command == "judge"
        if !judge(arguments[2], arguments[3])
            exit(1)
        end
    else
        throw(ArgumentError("unknown command $command"))
    end
    return nothing
end

main(ARGS)
