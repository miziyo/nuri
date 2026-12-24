# 197c. 소성: 안쪽에서 민 두꺼운 공의 안쪽 절반이 항복했을 때의 응력과 변위를 해석해와 견준다. 케이스 파일의 표로 푼다.
module Solid3DPlasticBenchmark

using LinearAlgebra
using NuriCore
using NuriSolid3D
using Printf
using Test

const INNER_M, OUTER_M, FRONT_M = 0.1, 0.2, 0.15
const E, NU, YIELD_PA = 210e9, 0.3, 240e6
const ELEMENT_SIZES_M = [0.04, 0.03, 0.02]
# 8분의 1 공. 5번 면이 안쪽 면이다.
const SHAPE_FILE = joinpath(@__DIR__, "shapes", "sphere_octant.step")
const INNER_FACE = 5

# 굳지 않는 재료 (Hill 1950). 반지름 c까지 항복시키는 압력과 그때의 응력, 바깥 면의 변위:
#
#     P = 2 σ_y ln(c/a) + (2/3) σ_y (1 − c³/b³),
#     r < c: σ_r = −P + 2 σ_y ln(r/a),  σ_θ = σ_r + σ_y,
#     r > c: σ_r = −(2/3) σ_y (c³/b³) (b³/r³ − 1),  σ_θ = (2/3) σ_y (c³/b³) (b³/(2r³) + 1),
#     u(b) = σ_y c³ (1 − ν) / (E b²).
const PRESSURE_PA = 2 * YIELD_PA * log(FRONT_M / INNER_M) + 2 * YIELD_PA / 3 * (1 - FRONT_M^3 / OUTER_M^3)

function exact_stress_pa(r)
    if r < FRONT_M
        radial = -PRESSURE_PA + 2 * YIELD_PA * log(r / INNER_M)
        return radial, radial + YIELD_PA
    end
    scale = 2 * YIELD_PA / 3 * FRONT_M^3 / OUTER_M^3
    return -scale * (OUTER_M^3 / r^3 - 1), scale * (OUTER_M^3 / (2 * r^3) + 1)
end

function solve_sphere(element_size_m)
    params = Dict{String, Any}(
        "geometry" => Dict{String, Any}("step" => SHAPE_FILE),
        "material" => Dict{String, Any}("youngs_modulus" => E, "poisson_ratio" => NU, "plastic_stress" => [YIELD_PA]),
        "mesh" => Dict{String, Any}("element_size" => element_size_m),
        "fixed" => [Dict{String, Any}("axis" => axis, "value" => 0.0, "components" => [axis]) for axis in ("x", "y", "z")],
        "load" => [Dict{String, Any}("faces" => [INNER_FACE], "pressure" => PRESSURE_PA)],
        "analysis" => Dict{String, Any}("geometric_nonlinearity" => "off", "buckling_check" => "off"))
    return run_case(NuriCore.Case("sphere", "solid3d_static", params)).solution
end

const DIAGONAL = (1.0, 1.0, 1.0) ./ sqrt(3)
const RADII_M = 0.105:0.01:0.195

# 반지름마다의 응력 오차의 평균 (σ_y에 견줌). 항복한 곳과 탄성인 곳의 경계를 지나는 요소에서는 한 점의 오차가 고르지 않다.
function stress_error(solution)
    errors = map(RADII_M) do r
        stress = point_values(solution, r .* DIAGONAL).stress_pa
        radial = dot(collect(DIAGONAL), stress * collect(DIAGONAL))
        hoop = (tr(stress) - radial) / 2
        exact_radial, exact_hoop = exact_stress_pa(r)
        return (abs(radial - exact_radial) + abs(hoop - exact_hoop)) / 2
    end
    return sum(errors) / length(errors) / YIELD_PA
end

function main()
    exact_m = YIELD_PA * FRONT_M^3 * (1 - NU) / (E * OUTER_M^2)
    elapsed_s = @elapsed solutions = solve_sphere.(ELEMENT_SIZES_M)
    displacement_errors = [abs(norm(displacement_at(solution, OUTER_M .* DIAGONAL)) / exact_m - 1) for solution in solutions]
    stress_errors = stress_error.(solutions)
    @printf("197c PLASTIC SPHERE displacement_error=%s stress_error=%s time=%.1f s\n", string(round.(displacement_errors; sigdigits=3)),
            string(round.(stress_errors; sigdigits=3)), elapsed_s)
    @testset "197c 두꺼운 공의 소성" begin
        @test maximum(displacement_errors) < 0.005
        @test issorted(stress_errors; rev=true)
        @test stress_errors[end] < 0.02
    end
    return nothing
end

end

Solid3DPlasticBenchmark.main()
