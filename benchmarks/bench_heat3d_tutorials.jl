# 구조 해석 툴의 기본 예제 가운데 열전도를 풀어 CalculiX의 온도와 견준다 (docs/structural-tutorials.md).
# 차이는 그 예제의 온도 범위 (경계에 준 온도의 가장 큰 차이)에 견준 비율이다.
module HeatTutorials

using NuriCore
using NuriHeat3D
using Printf
using Test
using TOML

const ROOT = normpath(joinpath(@__DIR__, ".."))
const REFERENCES = merge((TOML.parsefile(joinpath(@__DIR__, "calculix", "structural_tutorials", name)) for name in ("heat_references.toml", "cavity_references.toml"))...)
# 예제 이름 => (온도 범위 K, 허용하는 차이)
const CASES = ["radiating_rod" => (700.0, 1e-5), "heat_cube" => (300.0, 1e-8), "nafems_t3" => (100.0, 2e-3), "nafems_t4" => (100.0, 1e-3),
               "cavity_radiation_plates" => (80.0, 1e-5), "furnace_steady" => (700.0, 2e-3), "furnace_heating" => (700.0, 2.5e-3)]

@testset "구조 툴의 열전도 예제: $(name)" for (name, (span_K, tolerance)) in CASES
    seconds = @elapsed result = run_case(load_case(joinpath(ROOT, "examples", "structural_tutorials", name * ".toml")))
    found = Dict(zip(result.probe_names, result.probe_values_K))
    for (probe, expected_K) in REFERENCES[name]["probes"]
        difference = abs(found[probe] - expected_K) / span_K
        @printf("HEAT TUTORIAL %-14s %-7s nuri=%.4f K ccx=%.4f K diff=%.1e time=%.1fs\n", name, probe, found[probe], expected_K, difference, seconds)
        @test difference <= tolerance
    end
    if name == "cavity_radiation_plates"
        # 끝이 없는 두 판의 식. T는 마주 본 면의 온도다.
        flux_W_m2 = STEFAN_BOLTZMANN * (found["upper"]^4 - found["lower"]^4) / (2 / 0.02 - 1)
        passed_W_m2 = boundary_heat(result.steady)[1][2] / 1e-4
        @printf("HEAT TUTORIAL %-14s flux    nuri=%.5f W/m2 theory=%.5f W/m2\n", name, passed_W_m2, flux_W_m2)
        @test passed_W_m2 ≈ flux_W_m2 rtol = 1e-5
    end
end

end
