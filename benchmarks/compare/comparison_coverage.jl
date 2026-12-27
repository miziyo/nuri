# 재고표의 블록마다 무엇과 비교했는지 센다: Simscape와 비교해 맞음, 비교했고 아직 다름, 이미 맞춘 블록과 같은 식, 기준식만, 만들지 않음.
#
# 사용: julia benchmarks/compare/comparison_coverage.jl [--list]
# `--list`는 아직 다른 블록과 기준식만 있는 블록의 이름도 적는다.
#
# Simscape 비교는 벤치마크가 읽는 기록 파일이 `benchmarks/data`에 실제로 있을 때만 센다. 기록이 없으면 벤치마크가
# Simscape 비교를 건너뛰고도 통과하기 때문이다. 단위 시험에 적은 Simscape 수치와 탐침은 재고표의 글로 안다.
# 아직 다른 블록은 STILL_DIFFERENT와 밸브 사례 목록 (valve_sweep_cases.json에 있는데 기록이 저장소에 없는 것)으로 안다.
# 식을 고쳐 기록을 넣은 작업은 STILL_DIFFERENT에서 이름을 지운다.
# 벤치마크 파일 단위로 센다. 블록의 선택 사항 (열 포트, 손실 식 등)마다 비교했다는 뜻은 아니다.

const REPOSITORY = normpath(joinpath(@__DIR__, "..", ".."))
const BENCHMARKS = joinpath(REPOSITORY, "benchmarks")
const FOLDERS = ("", "lib_driveline", "lib_electrical", "lib_fluid_systems", "lib_fluid_valves")
const RECORDS = readdir(joinpath(BENCHMARKS, "data"))
const KINDS = ("Simscape와 맞음", "비교했고 다름", "맞춘 블록과 같은 식", "기준식만", "만들지 않음")

# Simscape와 비교했지만 아직 1e-5 안에 들지 않는 블록 (docs/problems/173, 174, 176).
# DC Cable은 물리 이론으로 만들어 도착 시각과 주 전파 모드만 Simscape와 맞다 (2 % 안). Simscape 단자 어드미턴스가
# 비대칭·비수동적이라 심선 전류는 맞추지 않는다 (docs/reports/312l, docs/problems/312k-pc-probe.md 4절).
# Frequency-Dependent Overhead Line도 물리 이론 (Carson 땅 귀로, 표피 효과)이라 전파 모드·도착 시각·60 Hz 부하 값만
# Simscape와 1.5 % 안이다 (docs/reports/312n).
# Thyristor는 기본 방식 (2-트랜지스터 등가 회로)의 역방향 누설 전류가 1.2e-3~5e-3 다르다 (docs/reports/312q).
# Magnetic Core는 작은 고리 (1.4e-6)만 맞고 권선 구동 (Simscape가 기울기 규칙을 기록마다 다르게 고름)과 맴돌이는 2~4 % 다르다 (docs/reports/312r).
# 단상 Average-Value Voltage Source Converter는 변조파 방식의 b 단자 전류를 Simscape와 다르게 둔다 (docs/reports/312z).
# FEM 기계 네 블록과 Motor & Drive (System Level)는 판정한 사례에서 맞지만, 원인을 모르거나 일부러 다르게 둔 사례가 있다
# (docs/reports/313c, 313d). 크기는 docs/accuracy.md에 있다.
# Fluids의 열교환기, 접합부, 이젝터의 크기는 docs/accuracy.md의 "느리거나 덜 정확한 것"에 있다.
# Absolute Reference (2P)는 물 물성 표의 차이다. 3-Zone Pipe (2P)는 Z2의 영역 전환 순간에 9.5e-3까지 다르다. 변속기의 T3 4단, T4 6단은 부품이 아니라 사건 처리의 문제라 넣지 않는다.
const STILL_DIFFERENT = Dict(
    "Simscape Foundation" => ["Absolute Reference (2P)"],
    "Simscape Electrical" => ["Accelerometer", "Piezo Bender", "Passive Harmonic Filter (Three-Phase)", "DC Cable",
        "Frequency-Dependent Overhead Line (Three-Phase)", "Thyristor", "Magnetic Core", "Dynamic Load",
        "Nonlinear Transformer", "N-Channel IGBT", "N-Channel LDMOS FET", "P-Channel LDMOS FET", "SPICE NIGBT",
        "Average-Value Voltage Source Converter", "FEM-Parameterized PMSM", "FEM-Parameterized Synchronous Machine",
        "FEM-Parameterized Induction Machine (Squirrel Cage)", "FEM-Parameterized Induction Machine (Wound Rotor)",
        "Motor & Drive (System Level)"],
    "Simscape Fluids" => ["3-Zone Pipe (2P)", "Thermostatic Expansion Valve (2P)", "Ejector (G)", "Ejector (MA)",
        "T-Junction (MA)", "Y-Junction (IL)", "Plate Heat Exchanger (TL-TL)", "Heat Exchanger (TL-MA)", "Cooling Tower (TL-MA)",
        "System-Level Heat Exchanger (G-G)", "System-Level Heat Exchanger (TL-TL)", "System-Level Heat Exchanger (TL-G)",
        "System-Level Heat Exchanger (MA-MA)",
        "System-Level Heat Exchanger (TL-MA)", "System-Level Heat Exchanger (2P-2P)", "System-Level Condenser Evaporator (2P-TL)",
        "System-Level Condenser Evaporator (2P-G)", "System-Level Condenser Evaporator (2P-MA)",
        "Condenser Evaporator (2P-G)", "Condenser Evaporator (TL-2P)", "Condenser Evaporator (2P-MA)",
        "Plate Condenser Evaporator (TL-2P)"],
    "Simscape Driveline" => ["Transmission"])

# 재고표의 벤치마크 이름으로는 찾지 못하지만 Simscape와 맞은 기록이 있는 블록 → 그 기록의 이름 앞부분 (docs/problems/176).
const RECORDED_ELSEWHERE = Dict(
    "Absolute Reference (G)" => "simscape_lib_absolute_reference_G1",
    "Absolute Reference (MA)" => "simscape_lib_absolute_reference_MA1",
    "Rotational World (AB)" => "simscape_ab_rotational_",
    "Translational World (PB)" => "simscape_pb_translational_",
    "Translational Spacer (PB)" => "simscape_ab_pb_friction_stop_",
    "Neutral Port (Three-Phase)" => "simscape_lib_electrical_three_phase_N1",
    "Synchronous Machine GENTPJ" => "simscape_lib_electrical_synchronous_machines_subtransient_J",
    "Loaded-Contact Rotational Friction" => "simscape_clutch_C5",
    "Receiver Accumulator (2P)" => "simscape_lib_fluid_systems_receiver_accumulator_2p_RA",
    "Proportional Valve Actuator" => "simscape_lib_valve_actuators_PA",
    "Spool Orifice Flow Force (IL)" => "simscape_lib_valve_actuators_FF")

# 두 프로그램의 난수 열이 달라 값을 비교할 수 없는 블록. 벤치마크 파일에는 다른 블록의 기록이 있다.
const NOT_COMPARABLE = ["Force Noise Source", "Rotational Velocity Noise Source", "Torque Noise Source", "Translational Velocity Noise Source"]

# 밸브 사례: 블록의 경로 → 그 사례의 기록이 저장소에 있는가.
function valve_records()
    text = read(joinpath(BENCHMARKS, "compare", "valve_sweep_cases.json"), String)
    cases = eachmatch(r"\"name\": \"([^\"]+)\",\s*\"domain\": \"[^\"]+\",\s*\"block\": \"([^\"]+)\"", text)
    return Dict(replace(m.captures[2], "~" => " ") => "simscape_lib_fluid_valves_sweep_$(m.captures[1]).csv" in RECORDS for m in cases)
end

const VALVES = valve_records()

# 따옴표로 묶은 CSV 한 줄을 칸으로 나눈다.
split_row(line) = [m.captures[1] for m in eachmatch(r"\"([^\"]*)\"|(?<=^|,)(?=,|$)", line)]

# 벤치마크 파일과 그 파일이 부르는 모델 파일의 글.
function benchmark_text(folder, file)
    text = read(joinpath(BENCHMARKS, folder, file), String)
    for found in eachmatch(r"include\([^\"]*\"([^\"]+)\"", text)
        for path in (joinpath(BENCHMARKS, folder, found.captures[1]), joinpath(BENCHMARKS, found.captures[1]))
            if isfile(path)
                text *= read(path, String)
                break
            end
        end
    end
    return text
end

# 벤치마크가 읽는 Simscape 기록 (simscape_*, 탐침 probe_*)이 하나라도 저장소에 있는가.
function has_record(name)
    for folder in FOLDERS
        isfile(joinpath(BENCHMARKS, folder, name * ".jl")) || continue
        for found in eachmatch(r"\"((?:simscape|probe)_[^\"]*)\"", benchmark_text(folder, name * ".jl"))
            # 이름의 바뀌는 부분 ($name)은 그룹의 이름이 아니라 사례의 이름 (대문자 시작)이어야 한다.
            stem = replace(first(split(found.captures[1], '$')), ".csv" => "")
            length(stem) > 12 || continue
            records = filter(record -> startswith(record, stem), RECORDS)
            if endswith(stem, "three_phase_")
                records = filter(record -> !occursin("converters", record), records)
            end
            isempty(records) || return true
        end
        return false
    end
    return false
end

function comparison_kind(library, block, path, benchmark)
    isempty(benchmark) && return "만들지 않음"
    haskey(VALVES, path) && return VALVES[path] ? "Simscape와 맞음" : "비교했고 다름"
    block in NOT_COMPARABLE && return "기준식만"
    # 같은 벤치마크의 G-G 또는 TL-TL 파일이 있어도 혼합 유체의 직접 비교로 세지 않는다.
    if block == "System-Level Heat Exchanger (TL-G)" && !("simscape_lib_fluid_systems_508b_off_tlg.csv" in RECORDS)
        return "기준식만"
    end
    block in get(STILL_DIFFERENT, library, String[]) && return "비교했고 다름"
    if haskey(RECORDED_ELSEWHERE, block)
        return any(startswith(RECORDED_ELSEWHERE[block]), RECORDS) ? "Simscape와 맞음" : "기준식만"
    end
    occursin(r"Foundation .*같은 식|Foundation Resistor|국부 조임|IL과 같음", benchmark) && return "맞춘 블록과 같은 식"
    occursin(r"Simscape (수치|탐침|스윕)", benchmark) && return "Simscape와 맞음"
    names = [m.match for m in eachmatch(r"bench_\w+", benchmark)]
    # 절점 기준과 단위 시험만 있는 블록은 벤치마크 이름이 뒤에 붙어 있어도 기준식으로 센다.
    occursin(r"^(ground|test/|pb_translational|packages/)", benchmark) && return "기준식만"
    return any(has_record, names) ? "Simscape와 맞음" : "기준식만"
end

function main(arguments)
    lines = readlines(joinpath(REPOSITORY, "docs", "simscape-inventory.csv"))[2:end]
    counts = Dict{Tuple{String, String}, Int}()
    libraries = String[]
    names = Dict{Tuple{String, String}, Vector{String}}()
    for line in lines
        row = String[something(value, "") for value in split_row(line)]
        library, block, path, benchmark = row[1], row[4], row[5], row[6]
        library in libraries || push!(libraries, library)
        kind = comparison_kind(library, block, path, benchmark)
        counts[(library, kind)] = get(counts, (library, kind), 0) + 1
        push!(get!(names, (kind, library), String[]), block)
    end
    println("| 라이브러리 | ", join(KINDS, " | "), " |\n|---|", repeat("---|", length(KINDS)))
    for library in libraries
        println("| ", library, " | ", join((get(counts, (library, kind), 0) for kind in KINDS), " | "), " |")
    end
    totals = [sum(get(counts, (library, kind), 0) for library in libraries) for kind in KINDS]
    println("| 합계 | ", join(totals, " | "), " |")
    if "--list" in arguments
        for kind in ("비교했고 다름", "기준식만"), library in libraries
            haskey(names, (kind, library)) && println("\n", kind, ", ", library, ": ", join(names[(kind, library)], ", "))
        end
    end
end

main(ARGS)
