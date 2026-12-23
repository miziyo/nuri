# 작은 케이스를 몇 단계씩 풀어, 번역한 코드를 패키지 캐시에 넣는다. 다음에 케이스를 실행할 때 다시 번역하지 않는다.
# jl_generating_output은 패키지 캐시를 만드는 동안에만 1이다. 저장소의 예제 파일이 없으면 건너뛴다.
# julia --pkgimages=no로 켜면 번역한 코드를 저장하지 않으므로 이 실행도 건너뛴다.
# @eval이 없으면 건너뛸 때도 Julia가 아래 코드의 형을 추론하느라 시간을 쓴다.
if ccall(:jl_generating_output, Cint, ()) == 1 && Base.JLOptions().use_pkgimages == 1
    @eval let step = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "pipe_tank.step")
        # 형상 안쪽의 흐름: 균일 격자와 옥트리, 두 가지 보간. 온도도 함께 푼다
        for (type, scheme) in (("octree", "central"), ("octree", "quick"), ("uniform", "quick"))
            if isfile(step)
                params = Dict{String, Any}(
                    "geometry" => Dict{String, Any}("step" => step, "step_tolerance" => 5e-5),
                    "fluid" => Dict{String, Any}("viscosity" => 1e-6, "density" => 1000.0, "conductivity" => 0.6, "specific_heat" => 4200.0),
                    "port" => Any[Dict{String, Any}("name" => "inlet", "faces" => Any[7], "type" => "inflow", "velocity" => 0.0025, "temperature" => 293.15),
                                  Dict{String, Any}("name" => "outlet", "faces" => Any[6], "type" => "outflow")],
                    "heat" => Any[Dict{String, Any}("faces" => Any[1], "kind" => "convection", "h" => 100.0, "ambient" => 353.15),
                                  Dict{String, Any}("faces" => Any[4], "kind" => "temperature", "temperature" => 353.15),
                                  Dict{String, Any}("faces" => Any[5], "kind" => "heat_flux", "flux" => 1000.0)],
                    "grid" => Dict{String, Any}("type" => type, "cell_size" => 1e-3),
                    "time" => Dict{String, Any}("end_time" => 0.5, "scheme" => scheme),
                    "report" => Dict{String, Any}("forces" => Any[Dict{String, Any}("name" => "wall")]))
                if type == "octree"
                    params["grid"]["cells_across"] = 4
                end
                flow3d_summary(run_flow3d(params))
            end
        end
    end
end
