# 197b. 열전도 해석이 준 온도로 푸는 열응력: 안팎의 온도가 다른 두꺼운 관의 원둘레 응력을 해석해와 견준다. 두 해석 모두 케이스 파일로 푼다.
module Solid3DThermalStressBenchmark

using NuriCore
using NuriHeat3D
using NuriSolid3D
using Printf
using Test

const INNER_M, OUTER_M, HEIGHT_M = 0.05, 0.1, 0.02
const HOT_K, COLD_K = 500.0, 300.0
const E, NU, EXPANSION_1_K = 200e9, 0.3, 1.2e-5
const ELEMENT_SIZES_M = [0.02, 0.01, 0.005]

# 안쪽 a가 T_a, 바깥쪽 b가 T_b인 긴 관 (축 방향 변형 0). 온도와 원둘레 응력:
#
#     T(r) = T_a + (T_b − T_a) ln(r/a) / ln(b/a),
#     σ_θ = E α (T_a − T_b) / (2 (1 − ν) ln(b/a)) · [1 − ln(b/r) − a² / (b² − a²) · (1 + b²/r²) ln(b/a)].
function exact_temperature_k(r)
    return HOT_K + (COLD_K - HOT_K) * log(r / INNER_M) / log(OUTER_M / INNER_M)
end

function exact_hoop_stress_pa(r)
    ratio = log(OUTER_M / INNER_M)
    scale = E * EXPANSION_1_K * (HOT_K - COLD_K) / (2 * (1 - NU) * ratio)
    return scale * (1 - log(OUTER_M / r) - INNER_M^2 / (OUTER_M^2 - INNER_M^2) * (1 + OUTER_M^2 / r^2) * ratio)
end

box_table(low, high) = "{ type = \"box\", center = $(collect((low .+ high) ./ 2)), size = $(collect(high .- low)) }"
thin(axis, value) = box_table(ntuple(i -> i == axis ? value - 1e-9 : -1.0, 3), ntuple(i -> i == axis ? value + 1e-9 : 1.0, 3))

# 사분의 일 관: 큰 원통에서 작은 원통과 x < 0, y < 0인 쪽을 뺀다.
const GEOMETRY = """
    [[geometry.shapes]]
    type = "cylinder"
    center = [0.0, 0.0, $(HEIGHT_M / 2)]
    axis = [0.0, 0.0, 1.0]
    radius = $(OUTER_M)
    length = $(HEIGHT_M)
    [[geometry.shapes]]
    operation = "difference"
    type = "cylinder"
    center = [0.0, 0.0, $(HEIGHT_M / 2)]
    axis = [0.0, 0.0, 1.0]
    radius = $(INNER_M)
    length = 1.0
    [[geometry.shapes]]
    operation = "difference"
    type = "box"
    center = [-0.5, 0.0, 0.0]
    size = [1.0, 1.0, 1.0]
    [[geometry.shapes]]
    operation = "difference"
    type = "box"
    center = [0.0, -0.5, 0.0]
    size = [1.0, 1.0, 1.0]
    """

# 앞의 조건이 이긴다. 대칭면과 위아래 면의 단열을 먼저 적으면 남는 것은 안쪽과 바깥쪽의 둥근 면이다.
function heat_text()
    insulated = join("[[boundary]]\nkind = \"heat_flux\"\nflux = 0.0\nregion = $(thin(axis, value))\n" for (axis, value) in ((1, 0.0), (2, 0.0), (3, 0.0), (3, HEIGHT_M)))
    middle_m = (INNER_M + OUTER_M) / 2
    return """
        [case]
        name = "tube_heat"
        solver = "heat3d_steady"
        $(GEOMETRY)
        [material]
        conductivity = 50.0
        $(insulated)
        [[boundary]]
        kind = "temperature"
        temperature = $(HOT_K)
        region = { type = "cylinder", center = [0.0, 0.0, 0.0], axis = [0.0, 0.0, 1.0], radius = $(middle_m), length = 1.0 }
        [[boundary]]
        kind = "temperature"
        temperature = $(COLD_K)
        region = $(box_table((-1.0, -1.0, -1.0), (1.0, 1.0, 1.0)))
        """
end

function stress_text(heat_file, element_size_m)
    fixed = join("[[fixed]]\naxis = \"$(axis)\"\nvalue = $(value)\ncomponents = [\"$(axis)\"]\n" for (axis, value) in (("x", 0.0), ("y", 0.0), ("z", 0.0), ("z", HEIGHT_M)))
    return """
        [case]
        name = "tube_stress"
        solver = "solid3d_static"
        $(GEOMETRY)
        [material]
        youngs_modulus = $(E)
        poisson_ratio = $(NU)
        thermal_expansion = $(EXPANSION_1_K)
        [mesh]
        element_size = $(element_size_m)
        [temperature]
        heat_case = $(repr(heat_file))
        reference = $(COLD_K)
        [analysis]
        geometric_nonlinearity = "off"
        buckling_check = "off"
        $(fixed)
        """
end

function run_text(path, text)
    write(path, text)
    return run_case(load_case(path))
end

const RADII_M = [0.052, 0.06, 0.075, 0.09, 0.098]
on_diagonal(r) = (r / sqrt(2), r / sqrt(2), HEIGHT_M / 2)

function hoop_stress_pa(solution, r)
    stress = point_values(solution, on_diagonal(r)).stress_pa
    # 45도에서 원둘레 방향은 (−1, 1, 0) / √2다.
    return (stress[1, 1] + stress[2, 2]) / 2 - stress[1, 2]
end

function main()
    mktempdir() do folder
        heat_file = joinpath(folder, "heat.toml")
        field = NuriCore.temperature_field(run_text(heat_file, heat_text()))
        temperature_error_k = maximum(abs(field(on_diagonal(r)) - exact_temperature_k(r)) for r in RADII_M)
        largest_pa = abs(exact_hoop_stress_pa(INNER_M))
        errors = map(ELEMENT_SIZES_M) do size_m
            result = run_text(joinpath(folder, "stress.toml"), stress_text(heat_file, size_m))
            return maximum(abs(hoop_stress_pa(result.solution, r) - exact_hoop_stress_pa(r)) for r in RADII_M) / largest_pa
        end
        @printf("197b THERMAL STRESS temperature_error=%.3g K hoop_error=%s largest_hoop=%.4g MPa\n", temperature_error_k, string(round.(errors; sigdigits=3)), largest_pa / 1e6)
        @testset "197b 열전도의 온도로 푸는 열응력" begin
            @test temperature_error_k < 0.2
            @test issorted(errors; rev=true)
            @test errors[end] < 0.005
        end
    end
    return nothing
end

end

Solid3DThermalStressBenchmark.main()
