# 107. 옥트리 격자 유동 검증. 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다.
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_octree.jl <경우>
#   sphere: 구 Re 100 (104의 영역 [−4, 12] × [−4, 4]², 뿌리 칸 0.5, 몸 둘레 D/16, 후류 상자 x ∈ [−1, 4] D/4).
#           기준: OpenFOAM 같은 영역 C_D (benchmarks/data/flow3d/openfoam_sphere_re100.csv). 판정 3% 안.
#           `sphere auto`: 칸 수를 자동으로 고른다 (작업 107e, 예상 시간 30분 안).
#   dfg:    DFG 3D-1Z (examples/flow3d/dfg_3d_1z_octree.toml, 원기둥 둘레 H/64). 판정 c_D ∈ [6.05, 6.25], Δp ∈ [0.165, 0.175].
#   dfg3z:  DFG 3D-3Z (examples/flow3d/dfg_3d_3z_octree.toml). 기준 c_D,max 3.2978 (Bayraktar·Mierka·Turek 2012). 판정 3% 안.
#           c_L,min은 기준 −0.0110과 차이 0.02 안. 작업 254 (표면으로 칸을 자름): H/96은 3.345, −0.0079로 합격,
#           H/64는 3.433, −0.050으로 불합격.
#           `dfg3z 96`: 원기둥 둘레 H/96, 후류 H/48. 약 3시간 걸린다 (스레드 1개, 다른 계산과 함께).
#           `dfg3z 128`: 원기둥 둘레 H/128 (단계 4). c_D,max는 t ≈ 4 s에 오므로 end_time 4.5 s까지만 푼다.
#   dfg2d:  DFG 2D-1 (Re 20)을 z로 얇은 옥트리 격자로 푼다. 기준 c_D 5.5795 (판정 3% 안), c_L 0.0106 (차이 0.02 안).
#           `dfg2d 128`: 원기둥 둘레 H/128. 둘 다 t = 4 s까지. H/64는 약 2분이다.
module Flow3DOctreeBenchmark

using NuriCore
using NuriGeometry
using NuriFlow3D
using Printf
using Test
using TOML

const ROOT = dirname(@__DIR__)
const DATA = joinpath(@__DIR__, "data", "flow3d")

which = isempty(ARGS) ? "sphere" : ARGS[1]
monitor(simulation, residual) = simulation.steps % 500 == 0 && (@printf("  t=%.3f steps=%d residual=%.2e poisson=%d\n", simulation.time, simulation.steps, residual, simulation.last_poisson_iterations); flush(stdout))

if which == "sphere"
    @testset "107. 옥트리 구 (Re = 100)" begin
        params = Dict{String, Any}(
            "fluid" => Dict{String, Any}("viscosity" => 0.01),
            "domain" => Dict{String, Any}("lower" => [-4.0, -4.0, -4.0], "upper" => [12.0, 4.0, 4.0]),
            "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "sphere", "center" => [0.0, 0.0, 0.0], "radius" => 0.5)]),
            "boundary" => Dict{String, Any}(
                "x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]),
                "x_max" => "outflow", "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
            "grid" => Dict{String, Any}("type" => "octree", "cell_size" => 1 / 16, "levels" => 3,
                "refine_boxes" => Any[Dict{String, Any}("lower" => [-1.0, -1.0, -1.0], "upper" => [4.0, 1.0, 1.0], "cell_size" => 0.125)]),
            "time" => Dict{String, Any}("end_time" => 60.0, "steady_tolerance" => 1e-4),
            "report" => Dict{String, Any}("reference_velocity" => 1.0, "reference_area" => pi / 4),
        )
        if length(ARGS) >= 2 && ARGS[2] == "auto"
            delete!(params["grid"], "cell_size")
            delete!(params["grid"], "levels")
        end
        elapsed = @elapsed result = run_flow3d(params; monitor=monitor)
        report = Dict(result.report)
        reference = parse(Float64, split(readlines(joinpath(DATA, "openfoam_sphere_re100.csv"))[end], ",")[2])
        drag = report["force_coefficient_x"]
        @printf("FLOW3D octree sphere cells=%d steady=%s steps=%d Cd=%.4f openfoam=%.4f (%+.2f%%) wall=%.0fs\n",
            Int(report["cells"]), result.run_status.steady, result.run_status.steps, drag, reference, 100 * (drag / reference - 1), elapsed)
        @test result.run_status.steady
        @test abs(drag / reference - 1) < 0.03
    end
elseif which == "dfg"
    @testset "107. 옥트리 DFG 3D-1Z" begin
        params = TOML.parsefile(joinpath(ROOT, "examples", "flow3d", "dfg_3d_1z_octree.toml"))
        elapsed = @elapsed result = run_flow3d(params; monitor=monitor)
        report = Dict(result.report)
        @printf("FLOW3D octree dfg3d1z cells=%d steady=%s steps=%d cD=%.4f cL=%.5f dp=%.5f wall=%.0fs\n",
            Int(report["cells"]), result.run_status.steady, result.run_status.steps,
            report["force_coefficient_x"], report["force_coefficient_y"], report["delta_p_Pa"], elapsed)
        @test result.run_status.steady
        @test 6.05 <= report["force_coefficient_x"] <= 6.25
        @test 0.165 <= report["delta_p_Pa"] <= 0.175
    end
elseif which == "dfg2d"
    @testset "107c. 옥트리 DFG 2D-1" begin
        resolution = length(ARGS) >= 2 ? parse(Int, ARGS[2]) : 64
        if resolution != 64 && resolution != 128
            throw(ArgumentError("dfg2d resolution must be 64 or 128"))
        end
        levels = resolution == 64 ? 2 : 3
        height = 0.41
        cell_size = height / resolution
        thickness = cell_size * 2^levels
        params = TOML.parsefile(joinpath(ROOT, "examples", "flow3d", "dfg_3d_3z_octree.toml"))
        params["domain"]["upper"] = [1.64, height, thickness]
        params["geometry"]["shapes"][1]["center"] = [0.2, 0.2, thickness / 2]
        params["boundary"]["x_min"] = Dict{String, Any}("type" => "inflow_parabolic", "peak_velocity" => 0.3, "profile_axes" => [2])
        params["boundary"]["z_min"] = "slip"
        params["boundary"]["z_max"] = "slip"
        params["grid"]["cell_size"] = cell_size
        params["grid"]["levels"] = levels
        params["grid"]["refine_boxes"] = Any[Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [0.7, height, thickness], "cell_size" => height / 32)]
        params["time"]["initial"] = "inflow"
        params["time"]["end_time"] = 4.0
        # c = 2F / (ρ Ū² D W), Ū = 2 U_m / 3 = 0.2 m/s
        params["report"]["reference_velocity"] = 0.2
        params["report"]["reference_area"] = 0.1 * thickness
        elapsed = @elapsed result = run_flow3d(params; monitor=monitor)
        report = Dict(result.report)
        drag = report["force_coefficient_x"]
        lift = report["force_coefficient_y"]
        @printf("FLOW3D octree dfg2d1 H/%d cells=%d steps=%d cD=%.4f cL=%.5f wall=%.0fs\n",
            resolution, Int(report["cells"]), result.run_status.steps, drag, lift, elapsed)
        @test abs(drag / 5.5795 - 1) < 0.03
        @test abs(lift - 0.0106) < 0.02
    end
else
    @testset "107. 옥트리 DFG 3D-3Z" begin
        params = TOML.parsefile(joinpath(ROOT, "examples", "flow3d", "dfg_3d_3z_octree.toml"))
        resolution = length(ARGS) >= 2 ? parse(Int, ARGS[2]) : 64
        if resolution == 128
            params["grid"]["cell_size"] = 0.41 / 128
            params["grid"]["levels"] = 4
            params["time"]["end_time"] = 4.5
        elseif resolution == 96
            params["grid"]["cell_size"] = 0.41 / 96
            params["grid"]["refine_boxes"][1]["cell_size"] = 0.41 / 48
            params["time"]["end_time"] = 5.0
        elseif resolution != 64
            throw(ArgumentError("dfg3z resolution must be 64, 96 or 128"))
        end
        history_path = joinpath(tempdir(), "nuri_dfg_3d3z_octree_h$(resolution).csv")
        params["output"] = Dict{String, Any}("history" => history_path)
        elapsed = @elapsed result = run_flow3d(params; monitor=monitor)
        report = Dict(result.report)
        @printf("FLOW3D octree dfg3d3z H/%d cells=%d steps=%d cDmax=%.4f cLmax=%.5f cLmin=%.5f dp_end=%.4f history=%s wall=%.0fs\n",
            resolution, Int(report["cells"]), result.run_status.steps, report["force_coefficient_x_max"],
            report["force_coefficient_y_max"], report["force_coefficient_y_min"], report["delta_p_Pa"], history_path, elapsed)
        @test abs(report["force_coefficient_x_max"] / 3.2978 - 1) < 0.03
        # 양력 판정 (작업 107c). H/64는 −0.050으로 불합격한다. 한계를 넓히지 않는다.
        @test abs(report["force_coefficient_y_min"] + 0.0110) < 0.02
    end
end

end
