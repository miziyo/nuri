# 명령 `nuri.jl gui [폴더]`: 서버를 켜고 브라우저를 연다.

const SCREEN_USAGE = "Usage: nuri.jl gui [folder] [--port N] [--no-browser]"

"""
    screen_cli(args) -> Int

`gui` 뒤의 인자로 화면 서버를 켜고, Ctrl+C로 끌 때까지 기다린다.
"""
function screen_cli(args::AbstractVector{<:AbstractString})
    folder = pwd()
    port = 8610
    opens_browser = true
    position = 1
    while position <= length(args)
        if args[position] == "--no-browser"
            opens_browser = false
        elseif args[position] == "--port" && position < length(args) && something(tryparse(UInt16, args[position + 1]), 0) > 0
            position += 1
            port = parse(Int, args[position])
        elseif startswith(args[position], "--")
            println(stderr, SCREEN_USAGE)
            return 1
        else
            folder = args[position]
        end
        position += 1
    end
    server = start_screen(Project(folder); port=port)
    println("Nuri 화면: ", screen_url(server))
    println("프로젝트 폴더: ", server.project.root)
    println("처음 모양으로 열기: ", screen_url(server), "?look=default")
    println("끄기: Ctrl+C")
    flush(stdout)
    if opens_browser
        open_browser(screen_url(server))
    end
    Base.exit_on_sigint(false) # Ctrl+C를 오류 글 없이 끝내기로 받는다.
    try
        while isopen(server.listener)
            sleep(1)
        end
    catch exception
        if !isa(exception, InterruptException)
            rethrow()
        end
    finally
        stop_screen(server)
    end
    return 0
end

# 브라우저를 열지 못해도 주소를 이미 알렸으므로 계속한다.
function open_browser(url)
    command = Sys.iswindows() ? `cmd /c start "" $(url)` : Sys.isapple() ? `open $(url)` : `xdg-open $(url)`
    try
        run(pipeline(command; stdout=devnull, stderr=devnull); wait=false)
    catch exception
        if !isa(exception, Base.IOError)
            rethrow()
        end
    end
end
