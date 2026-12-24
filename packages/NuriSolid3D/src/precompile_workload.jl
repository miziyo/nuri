# 작은 케이스를 굵은 격자로 풀어, 번역한 코드를 패키지 캐시에 넣는다. 다음에 케이스를 실행할 때 다시 번역하지 않는다.
# jl_generating_output은 패키지 캐시를 만드는 동안에만 1이다. 저장소의 예제 파일이 없으면 건너뛴다.
# julia --pkgimages=no로 켜면 번역한 코드를 저장하지 않으므로 이 실행도 건너뛴다.
# @eval이 없으면 건너뛸 때도 Julia가 아래 코드의 형을 추론하느라 시간을 쓴다.
if ccall(:jl_generating_output, Cint, ()) == 1 && Base.JLOptions().use_pkgimages == 1
    @eval let step = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "plate_hole.step")
        if isfile(step)
            params = Dict{String, Any}(
                "geometry" => Dict{String, Any}("step" => step),
                "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3),
                "mesh" => Dict{String, Any}("element_size" => 0.01, "stress_refinement" => true),
                "fixed" => Any[Dict{String, Any}("faces" => Any[1], "components" => Any["x"]),
                               Dict{String, Any}("faces" => Any[2], "components" => Any["y"]),
                               Dict{String, Any}("faces" => Any[5], "components" => Any["z"])],
                "load" => Any[Dict{String, Any}("faces" => Any[6], "pressure" => -100e6)])
            solid3d_summary(run_solid3d_static_case(NuriCore.Case("precompile", "solid3d_static", params)))
            # 진동 해석도 같은 판으로 번역해 둔다. 요소 크기는 정해 두어 다시 나누지 않는다.
            params["material"]["density"] = 7800.0
            params["mesh"] = Dict{String, Any}("element_size" => 0.01)
            solid3d_modal_summary(run_solid3d_modal_case(NuriCore.Case("precompile", "solid3d_modal", params)))
            # 흔들리는 하중의 응답도 같은 판으로 번역해 둔다.
            params["analysis"] = Dict{String, Any}("frequency_range" => [10.0, 1000.0], "damping_ratio" => 0.02)
            params["point"] = Any[Dict{String, Any}("position" => [0.05, 0.0, 0.0])]
            solid3d_harmonic_summary(run_solid3d_harmonic_case(NuriCore.Case("precompile", "solid3d_harmonic", params)))
            # 불규칙한 진동도 같은 판으로 번역해 둔다.
            delete!(params["analysis"], "frequency_range")
            params["base"] = Dict{String, Any}("direction" => [0.0, 0.0, 1.0], "acceleration_spectrum" => [[20.0, 1.0], [1000.0, 1.0]])
            solid3d_random_summary(run_solid3d_random_case(NuriCore.Case("precompile", "solid3d_random", params)))
            # 접촉 해석: 억지 끼운 고리 두 개
            params = Dict{String, Any}(
                "geometry" => Dict{String, Any}("step" => joinpath(dirname(step), "press_fit.step")),
                "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3),
                "mesh" => Dict{String, Any}("element_size" => 0.01),
                "part" => Any[Dict{String, Any}("solid" => 1, "name" => "inner"), Dict{String, Any}("solid" => 2, "name" => "outer")],
                "fixed" => Any[Dict{String, Any}("faces" => Any[3, 9], "components" => Any["x"]),
                               Dict{String, Any}("faces" => Any[5, 11], "components" => Any["y"]),
                               Dict{String, Any}("faces" => Any[4, 10], "components" => Any["z"])],
                "contact" => Any[Dict{String, Any}("parts" => Any["inner", "outer"], "type" => "frictionless")])
            solid3d_contact_summary(run_solid3d_contact_case(NuriCore.Case("precompile", "solid3d_contact", params)))
        end
    end
end
