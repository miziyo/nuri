# 프로젝트 폴더. 조작은 이 폴더 안의 파일만 읽고 쓴다.

"""
    Project(root)

사용자가 연 프로젝트 폴더. 조작이 받는 모든 경로는 이 폴더를 기준으로 하고, 폴더 밖으로 나갈 수 없다.
"""
struct Project
    root::String

    function Project(root::AbstractString)
        if !isdir(root)
            throw(OperationError("not_found", "프로젝트 폴더가 없습니다: $(root)"))
        end
        return new(realpath(root))
    end
end

"""
    project_path(project, path) -> String

프로젝트 폴더 안의 절대 경로. 링크를 따라간 실제 자리가 폴더 밖이면 `outside_project` 오류를 던진다.
아직 없는 파일이면 있는 데까지의 상위 폴더로 검사한다.
"""
function project_path(project::Project, path::AbstractString)
    if isempty(path) || occursin('\0', path)
        throw(OperationError("invalid_path", "경로가 비었거나 쓸 수 없는 글자가 있습니다"; where=String(path)))
    end
    full = normpath(joinpath(project.root, path))
    existing = full
    missing_parts = String[]
    while !ispath(existing) && !islink(existing)
        parent = dirname(existing)
        if parent == existing
            break
        end
        pushfirst!(missing_parts, basename(existing))
        existing = parent
    end
    if islink(existing) && !ispath(existing)
        throw(OperationError("invalid_path", "끊어진 링크입니다"; where=String(path)))
    end
    real = joinpath(realpath(existing), missing_parts...)
    if real != project.root && !startswith(real, joinpath(project.root, ""))
        throw(OperationError("outside_project", "프로젝트 폴더 밖의 파일입니다"; where=String(path),
                             hint="프로젝트 폴더는 $(project.root)입니다. 파일을 이 폴더 안에 두십시오."))
    end
    return real
end

# 프로젝트 폴더에서 본 경로. 폴더 구분은 항상 '/'다 (Windows와 Linux의 결과가 같게).
shown_path(project::Project, full::AbstractString) = replace(relpath(full, project.root), '\\' => '/')

function existing_file(project::Project, path::AbstractString)
    full = project_path(project, path)
    if !isfile(full)
        throw(OperationError("not_found", "파일이 없습니다"; where=String(path), hint="프로젝트 폴더는 $(project.root)입니다."))
    end
    return full
end

# Nuri가 스스로 쓰는 폴더. 링크를 따라 프로젝트 밖으로 나가면 오류다.
own_path(project::Project, parts...) = project_path(project, joinpath(parts...))

"""
    change_files(change, project) -> value

케이스 파일을 읽고, 검사하고, 바꾸는 동안 다른 조작이 끼어들지 못하게 한다. 다른 프로세스 (명령줄, 다른 에이전트)도 막는다.
"""
function change_files(change, project::Project)
    folder = own_path(project, ".nuri")
    mkpath(folder)
    ignore_own_folder(folder)
    # 잠근 프로세스가 죽었으면 10초 뒤에 푼다.
    return mkpidlock(change, joinpath(folder, "change.lock"); stale_age=10, poll_interval=0.1)
end

# 파일을 읽고 고치는 조작을 한 번에 하나만 돌게 한다.
one_at_a_time(handler) = (project, input) -> change_files(() -> handler(project, input), project)

# 되돌리기 기록과 풀이 결과는 git에 넣지 않는다.
function ignore_own_folder(folder::AbstractString)
    path = joinpath(folder, ".gitignore")
    if !isfile(path)
        write_whole(path, "# Nuri가 쓰는 폴더라서 git에 넣지 않는다.\n*\n")
    end
end

# 쓰다가 멈춰도 반쯤 쓴 파일이 남지 않게, 옆에 다 쓴 다음 이름을 바꾼다.
function write_whole(path::AbstractString, content)
    mkpath(dirname(path))
    temporary = "$(path).$(randstring(8)).tmp"
    write(temporary, content)
    mv(temporary, path; force=true)
    return path
end
