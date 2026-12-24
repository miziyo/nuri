# 구조 해석 툴의 기본 예제 가운데 열전도를 풀어 CalculiX의 온도와 견준다 (docs/structural-tutorials.md).
# 차이는 그 예제의 온도 범위 (경계에 준 온도의 가장 큰 차이)에 견준 비율이다.
module HeatTutorials

using NuriCore
using NuriHeat3D
using Printf
using Test
using TOML

const ROOT = normpath(joinpath(@__DIR__, ".."))
const REFERENCES = TOML.parsefile(joinpath(@__DIR__, "calculix", "structural_tutorials", "heat_references.toml"))
# 예제 이름 => (온도 범위 K, 허용하는 차이)
const CASES = ["radiating_rod" => (700.0, 1e-5), "heat_cube" => (300.0, 1e-8), "nafems_t3" => (100.0, 2e-3), "nafems_t4" => (100.0, 1e-3)]

@testset "구조 툴의 열전도 예제: $(name)" for (name, (span_K, tolerance)) in CASES
    seconds = @elapsed result = run_case(load_case(joinpath(ROOT, "examples", "structural_tutorials", name * ".toml")))
    found = Dict(zip(result.probe_names, result.probe_values_K))
    for (probe, expected_K) in REFERENCES[name]["probes"]
        difference = abs(found[probe] - expected_K) / span_K
        @printf("HEAT TUTORIAL %-14s %-7s nuri=%.4f K ccx=%.4f K diff=%.1e time=%.1fs\n", name, probe, found[probe], expected_K, difference, seconds)
        @test difference <= tolerance
    end
end

end
