# 명령행 인자를 케이스 로딩과 등록된 솔버에 연결한다.
# 버전, 솔버 목록, 실행 결과를 기존 형식으로 출력한다.

using NuriCore
using NuriCoupling3D
using NuriCrash
using NuriDiagram
using NuriFlow3D
using NuriGeometry
using NuriGrid3D
using NuriHeat
using NuriHeat3D
using NuriMultibody
using NuriNetwork
using NuriOperations
using NuriScreen
using NuriSolid3D
using NuriSystem
using NuriThin3D

# 면 목록을 볼 형상: STEP·STL 파일 또는 케이스 파일의 [geometry]
function shape_from_file(path)
    extension = lowercase(splitext(path)[2])
    if extension in (".step", ".stp")
        return read_step(path)
    elseif extension == ".stl"
        return read_stl(path)
    elseif extension == ".toml"
        return shape_from_table(load_case(path).params["geometry"])
    end
    throw(ArgumentError("faces needs a .step, .stp, .stl or .toml file, got $(repr(path))"))
end

# `run list`는 조작이지만, 이름이 list인 케이스 파일이 있으면 그 파일을 푼다.
is_operation(args) = args == ["operations"] ||
    (length(args) >= 2 && !(args[1] == "run" && length(args) == 2 && isfile(args[2])) && "$(args[1])_$(args[2])" in [operation.name for operation in available_operations()])

function main(args)
    if args == ["version"]
        println("Nuri ", Base.pkgversion(NuriCore))
    elseif args == ["solvers"]
        for name in available_solvers()
            println(name)
        end
    elseif is_operation(args)
        return operations_cli(args)
    elseif length(args) == 2 && args[1] == "run"
        case = load_case(args[2])
        println("Case: ", case.name, " (", case.solver, ")")
        result = run_case(case)
        print(result_summary(case, result))
        println()
    elseif length(args) == 2 && args[1] == "faces"
        println(face_table(boundary_faces(shape_from_file(args[2]))))
    elseif !isempty(args) && args[1] == "gui"
        return screen_cli(args[2:end])
    elseif length(args) == 2 && args[1] == "worker"
        return run_worker(args[2]) # run_start가 켠 풀이 프로세스
    elseif !isempty(args) && args[1] == "mcp"
        return mcp_cli(args[2:end])
    elseif !isempty(args) && args[1] == "connect"
        return connect_cli(args[2:end])
    else
        println(stderr, "Usage: nuri.jl version | solvers | run <case.toml> | faces <file.step | file.stl | case.toml> | gui [folder] | connect [folder] | mcp | operations | <target> <action> ...")
        return 1
    end
    return 0
end

exit(try
    main(ARGS)
catch exception
    showerror(stderr, exception)
    println(stderr)
    1
end)
