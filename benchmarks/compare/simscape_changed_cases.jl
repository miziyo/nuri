# 작업 173: fixture의 매개변수 하나를 Simscape 블록이 받지 않는 사례를 그 값만 바꾸어 Simscape 기록과 비교한다.
#
# 사용: julia --project=. benchmarks/compare/simscape_changed_cases.jl
# fixture 파일은 고치지 않는다. 파일의 글을 읽어 아래 표의 글자만 바꾼 뒤 불러온다.
# 기록 파일의 이름은 원래 사례 이름 뒤에 p가 붙는다 (예: sources_W1p). 정보용이고 합격 판정은 하지 않는다.
# 벤치마크가 Simscape 기록을 읽지 않는 묶음 (before와 after가 같은 줄)도 여기서 비교한다. 이때 파일 이름에는 p가 없다.
module SimscapeChangedCases

using NuriODE: BDF
using NuriSystem: simulate
using Printf

const FOLDER = normpath(joinpath(@__DIR__, ".."))

# (묶음, fixture 모듈, 원래 글, 바꾼 글, 사례와 (끝 시각, 구간 수), 모델 함수, 오차 함수)
const CHANGES = [
    # SPICE Sinusoidal 원천 블록에는 위상이 없다.
    (group="sources", fixture=:ElectricalSourcesFixtures, before="phase_rad=0.3", after="phase_rad=0.0",
        cases=Dict("W1" => (0.04, 400), "W2" => (0.04, 400)), build=:source_case_system, error=:source_relative_error),
    # 가운데 탭 변압기 블록에는 탭 위치가 없다 (항상 가운데).
    (group="transformers_lines", fixture=:ElectricalTransformersLinesFixtures, before="const TAP = 0.4", after="const TAP = 0.5",
        cases=Dict("T1" => (50e-3, 400), "T2" => (50e-3, 400)), build=:transformer_line_case_system,
        error=:transformer_line_relative_error),
    # 정상 성분 속도 1/sqrt(L1 C1)이 빛보다 빠르면 블록이 받지 않는다.
    (group="transmission_line_three_phase", fixture=:ElectricalTransmissionLineThreePhaseFixtures,
        before="positive_capacitance_uF_km=0.012", after="positive_capacitance_uF_km=0.013",
        cases=Dict("S1" => (0.04, 40)), build=:line_case_system, error=:line_relative_error),
    (group="synchronous_machines_subtransient", fixture=:ElectricalSynchronousSubtransientFixtures, before="", after="",
        cases=Dict(name => (1.0, 1000) for name in ("T1", "T2", "J1", "J2")), build=:subtransient_case_system,
        error=:subtransient_relative_error),
    (group="induction_machine_single_phase", fixture=:ElectricalSinglePhaseInductionFixtures, before="", after="",
        cases=Dict("U1" => (0.4, 800), "U2" => (0.8, 1600), "U3" => (0.8, 1600)), build=:single_phase_case_system,
        error=:single_phase_relative_error),
]

function read_records(path)
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    return reduce(hcat, rows)[2:end, :]
end

function run_change(change)
    path = joinpath(FOLDER, "lib_electrical", change.group * "_fixtures.jl")
    text = read(path, String)
    suffix = ""
    if !isempty(change.before)
        if count(change.before, text) != 1
            throw(ErrorException("$(change.before) must appear once in $path"))
        end
        text = replace(text, change.before => change.after)
        suffix = "p"
    end
    include_string(@__MODULE__, text, path)
    # 방금 불러온 이름이므로 읽는 것도 invokelatest로 한다.
    fixture = Base.invokelatest(getfield, @__MODULE__, change.fixture)
    build = Base.invokelatest(getfield, fixture, change.build)
    relative_error = Base.invokelatest(getfield, fixture, change.error)
    for name in sort(collect(keys(change.cases)))
        record_path = joinpath(FOLDER, "data", "simscape_lib_electrical_$(change.group)_$(name)$(suffix).csv")
        if !isfile(record_path)
            println("CHANGED ", change.group, "_", name, suffix, " 기록 없음 (식을 고친 뒤에 넣는다)")
            continue
        end
        stop_s, steps = change.cases[name]
        system = Base.invokelatest(build, name)
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
        outputs = Base.invokelatest(simulate, system, method; t_end=stop_s, n_steps=steps).outputs["net"]
        records = read_records(record_path)
        error = Base.invokelatest(relative_error, outputs, records)
        @printf("CHANGED %s_%s (%s) simscape=%.3e\n", change.group, name, change.after, error)
    end
    return nothing
end

foreach(run_change, CHANGES)

end
