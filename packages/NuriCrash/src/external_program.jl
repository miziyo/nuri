# 바깥 프로그램 (OpenCourant, Gmsh)을 실행하는 공통 함수다.

# 프로그램 하나를 작업 폴더에서 실행하고 (성공 여부, 화면 출력)을 돌려준다.
# `output_path`를 주면 표준 출력을 그 파일에 담고, 오류 출력만 돌려준다.
function run_program(command::Cmd, directory::AbstractString, environment, log_name::AbstractString; output_path=nothing)
    log_path = joinpath(directory, log_name)
    prepared = ignorestatus(setenv(command, environment; dir=directory))
    standard_output = output_path === nothing ? log_path : output_path
    process = run(pipeline(prepared, stdout=standard_output, stderr=log_path))
    return success(process), read(log_path, String)
end
