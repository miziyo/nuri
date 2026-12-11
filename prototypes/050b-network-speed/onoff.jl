# 각 측정 묶음의 Nuri 스크립트를 5차 기록 보간 끔(0)/켬(1)으로 실행하고 dopri5 점의 시간 배율을 비교한다.
using Printf
source = read(joinpath(pwd(), "benchmarks", "compare", "alternating_timing.jl"), String)
source = replace(source, r"\nmain\(ARGS\)\s*$" => "\n")
source = replace(source, r"const ROOT = .*" => "const ROOT = pwd()")
include_string(Main, source)
out = ARGS[1]
julia = joinpath(Sys.BINDIR, Base.julia_exename())
for name in sort(collect(keys(MEASUREMENTS)))
    entry = MEASUREMENTS[name]
    any(p -> p[1] == "dopri5", entry.pairs) || continue
    for flag in ("0", "1")
        csv = joinpath(out, "$(name)_$(flag).csv")
        isfile(csv) && continue
        cmd = addenv(`$julia --project=. --startup-file=no $(entry.nuri_script) $csv`, "NURI_INTERP5" => flag, "NURI_HRHO" => "0.5")
        try
            run(pipeline(cmd; stdout=devnull, stderr=joinpath(out, "$(name)_$(flag).err")))
        catch error
            println(name, " flag ", flag, " failed")
        end
    end
    println("done ", name); flush(stdout)
end
