# 작업 051b의 같은 정확도 비교용 CSV를 쓴다. 인수는 출력 CSV 경로다.
# NURI_AUTO=1은 자동 절대 허용치를 켠다. NURI_NAMES는 쉼표로 구분한 모델 이름이다.
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include(joinpath(@__DIR__, "..", "gear_backlash_fixtures.jl"))
using .GearBacklashFixtures

# Simscape 속도 측정과 같이 기준 열의 최대 크기로 오차를 나눈다.
function backlash_gear_significant_digits(reference, records)
    worst = 0.0
    for i in 2:size(reference, 2)
        expected = view(reference, :, i)
        scale = maximum(abs, expected)
        if scale == 0
            scale = 1.0
        end
        error = maximum(abs, expected .- view(records, :, i))
        worst = max(worst, error / scale)
    end
    return -log10(worst)
end

function time_backlash_gear_simulation(system, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        start_ns = time_ns()
        count = 0
        elapsed_ns = zero(start_ns)
        while elapsed_ns < 100_000_000
            simulate(system, method; t_end=GEAR_BACKLASH_END_S, n_steps=GEAR_BACKLASH_STEPS)
            count += 1
            elapsed_ns = time_ns() - start_ns
        end
        samples_s[i] = elapsed_ns / count * 1e-9
    end
    return sum(samples_s[3:7]) / 5
end

names = split(get(ENV, "NURI_NAMES", join(GEAR_BACKLASH_MODELS, ",")), ",")
auto_scale = get(ENV, "NURI_AUTO", "0") == "1"
open(only(ARGS), "w") do io
    println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
    for name in names
        reference = gear_backlash_reference(name)
        methods = (("dopri5", DormandPrince, 48), ("bdf", BDF, 46), ("ndf", NDF, 46))
        for (label, method_type, last_index) in methods
            for n in 4:2:last_index
                rtol = 10.0^(-(3 + n / 4))
                atol = 1e-3 * rtol
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol,
                    auto_scale_absolute_tolerance=auto_scale)
                digits = NaN
                elapsed_s = NaN
                try
                    records, _ = gear_backlash_records(name, method)
                    digits = backlash_gear_significant_digits(reference, records)
                    elapsed_s = time_backlash_gear_simulation(build_gear_backlash_system(name), method)
                catch exception
                    if exception isa InterruptException
                        rethrow()
                    end
                    println(stderr, name, " ", label, " ", rtol, ": ", first(sprint(showerror, exception), 120))
                end
                @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, label, rtol, atol, digits, elapsed_s)
                flush(io)
            end
        end
    end
end
