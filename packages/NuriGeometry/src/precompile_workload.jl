# 자주 쓰는 형상 읽기를 한 번 실행해, 번역한 코드를 패키지 캐시에 넣는다. 다음에 켤 때 다시 번역하지 않는다.
# jl_generating_output은 패키지 캐시를 만드는 동안에만 1이다. 저장소의 예제 파일이 없으면 건너뛴다.
# julia --pkgimages=no로 켜면 번역한 코드를 저장하지 않으므로 이 실행도 건너뛴다.
# @eval이 없으면 건너뛸 때도 Julia가 아래 코드의 형을 추론하느라 시간을 쓴다.
if ccall(:jl_generating_output, Cint, ()) == 1 && Base.JLOptions().use_pkgimages == 1
    @eval let folder = joinpath(@__DIR__, "..", "..", "..", "examples", "step")
        for name in ("plate_hole.step", "pipe_tank.step")
            path = joinpath(folder, name)
            if isfile(path)
                solid = read_step(path)
                face_table(boundary_faces(solid))
                signed_distance(solid, (0.0, 0.0, 0.0))
            end
        end
    end
end
