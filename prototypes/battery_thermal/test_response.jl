# 서로 다른 발열 분포에서 독립적으로 재조립한 해와 변환 표의 결과를 비교한다.
using Test
using TOML
import NuriHeat3D as Heat
include("response.jl")
using .ResponseModule

function direct_solution(setup, power)
    params = deepcopy(setup.params)
    for part in params["part"]
        box = only(part["geometry"]["shapes"])
        part["source"]["volumetric"] = get(power, part["name"], 0.0) / prod(box["size"])
    end
    return Heat.run_heat_assembly_case(params).steady
end

function run_test(out, python)
    if ispath(out)
        throw(ArgumentError("응답 검증용 새 폴더를 지정하세요."))
    end
    mkpath(out)
    source = joinpath(@__DIR__, "series4.toml")
    @testset "온도 상승의 선형 중첩과 직접 풀이" begin
        for h in (0.004, 0.002, 0.001)
            setup = prepare_response(source; spacing_m=h)
            cpu = solve_response(setup)
            @test maximum(cpu.residuals) < 1e-9
            @test_throws ArgumentError response_temperature(cpu, Dict("C01" => 1.0))
            @test_throws ArgumentError response_temperature(cpu, merge(setup.powers, Dict("C01" => NaN)))
            @test_throws ArgumentError response_temperature(cpu, merge(setup.powers, Dict("C01" => -1e6)))
            @test_throws ArgumentError solve_response(setup; mode=:bad)
            if !isempty(python)
                gpu = solve_response(setup; mode=:gpu, python=python)
                @test maximum(gpu.residuals) < 1e-9
                @test maximum(abs, cpu.values - gpu.values) < 1e-5
            end
            for power in (setup.powers, Dict(name => 0.0 for name in setup.names),
                Dict("C01" => 0.7, "C02" => 1.9, "C03" => 0.0, "C04" => 0.4),
                Dict("C04" => 1.5, "C03" => 0.2, "C02" => 0.25, "C01" => 0.0))
                reference = direct_solution(setup, power)
                response_K = response_temperature(cpu, power)
                difference_K = maximum(abs, reference.temperature_K - response_K)
                @test difference_K < 1e-5
                if !isempty(python)
                    @test maximum(abs, reference.temperature_K - response_temperature(gpu, power)) < 1e-5
                end
                boundary, source_W = Heat.boundary_heat(reference)
                @test abs(sum(boundary) + sum(values(power))) < 1e-6
                @test abs(source_W - sum(values(power))) < 1e-6
                println("SUPERPOSE ", h, " ", sum(values(power)), " ", difference_K, " ", maximum(response_K))
            end
            target = joinpath(out, "response-$(h).csv")
            response_samples(cpu, target)
            @test countlines(target) == 1 + 4 * 5 * 13 * 9 * 9
            @test_throws ArgumentError response_samples(cpu, target)
            repeats = h == 0.001 ? 50 : 100
            mix_s = @elapsed for i in 1:repeats
                response_temperature(cpu, setup.powers)
            end
            println("MIX ", h, " ", mix_s / repeats, " ", maximum(cpu.residuals))
            if !isempty(python)
                for i in 1:3
                    cpu_s = @elapsed solve_response(setup)
                    gpu_s = @elapsed solve_response(setup; mode=:gpu, python=python)
                    println("BATCH ", h, " ", i, " ", cpu_s, " ", gpu_s)
                end
            end
            flush(stdout)
            GC.gc()
        end
    end
end
run_test(ARGS[1], length(ARGS) > 1 ? ARGS[2] : "")
