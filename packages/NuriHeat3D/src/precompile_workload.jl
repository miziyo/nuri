# 작은 케이스를 굵은 격자로 풀어, 번역한 코드를 패키지 캐시에 넣는다. 다음에 케이스를 실행할 때 다시 번역하지 않는다.
# jl_generating_output은 패키지 캐시를 만드는 동안에만 1이다. 저장소의 예제 파일이 없으면 건너뛴다.
# julia --pkgimages=no로 켜면 번역한 코드를 저장하지 않으므로 이 실행도 건너뛴다.
# @eval이 없으면 건너뛸 때도 Julia가 아래 코드의 형을 추론하느라 시간을 쓴다.
if ccall(:jl_generating_output, Cint, ()) == 1 && Base.JLOptions().use_pkgimages == 1
    @eval let step = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "plate_hole.step")
        for transient in (false, true)
            if isfile(step)
                params = Dict{String, Any}(
                    "geometry" => Dict{String, Any}("step" => step, "step_tolerance" => "auto"),
                    "material" => Dict{String, Any}("conductivity" => 200.0, "density" => 2700.0, "specific_heat" => 900.0),
                    "boundary" => Any[
                        Dict{String, Any}("kind" => "temperature", "temperature" => 400.0, "faces" => Any[7]),
                        Dict{String, Any}("kind" => "convection", "h" => 200.0, "ambient" => 300.0, "faces" => Any[3, 5])],
                    "mesh" => Dict{String, Any}("goal_tolerance" => 0.5),
                    "defeaturing" => Dict{String, Any}("mode" => "off"),
                    "probe" => Any[Dict{String, Any}("name" => "A", "point" => Any[0.03, 0.0, 0.0])])
                if transient
                    params["time"] = Dict{String, Any}("initial_temperature" => 300.0, "end_time" => 4.0, "time_step" => 2.0)
                end
                heat3d_summary(run_heat3d_case(params; transient=transient))
            end
        end
    end
end
