# 색과 글자를 담은 CSS (theme.css)를 읽고 고친다. 첫 `:root { … }`의 변수가 값이고, 나머지는 자유롭게 쓴 CSS다.

const THEME_BLOCK = r":root\s*\{([^{}]*)\}"
const THEME_LINE = r"--([a-z0-9-]+)\s*:\s*([^;{}]*?)\s*(?:;|$)[ \t]*(?:/\*\s*(.*?)\s*\*/)?"

"""
    theme_values(css) -> Vector{NamedTuple}

`:root` 안의 변수를 차례대로 `(name, value, text)`로 돌려준다. `text`는 같은 줄의 주석이다.
"""
function theme_values(css::AbstractString)
    block = match(THEME_BLOCK, css)
    if block === nothing
        return @NamedTuple{name::String, value::String, text::String}[]
    end
    return [(name=String(line[1]), value=String(line[2]), text=String(something(line[3], ""))) for line in eachmatch(THEME_LINE, block[1])]
end

"""
    change_theme(css, changes) -> String

변수의 값을 바꾼 CSS. `changes`의 값이 `nothing`이면 그 변수를 지워 처음 값으로 되돌린다. 다른 줄은 그대로 둔다.
"""
function change_theme(css::AbstractString, changes::AbstractDict)
    if !occursin(THEME_BLOCK, css)
        css = ":root {\n}\n" * css
    end
    block = match(THEME_BLOCK, css)
    body = String(block[1])
    for name in sort!(collect(keys(changes)))
        # 같은 줄에 있는 다른 변수와 주석은 건드리지 않는다.
        declaration = "(?<![a-z0-9-])--$(name)\\s*:[^;{}]*(?:;|\$)"
        value = changes[name]
        if value === nothing
            body = replace(body, Regex("[ \\t]*$(declaration)(?:[ \\t]*/\\*[^\\n]*?\\*/)?(?:[ \\t]*\\n)?") => ""; count=1)
        elseif occursin(Regex(declaration), body)
            body = replace(body, Regex(declaration) => Returns("--$(name): $(value);"); count=1)
        else
            kept = rstrip(body)
            ending = isempty(kept) || endswith(kept, ';') || endswith(kept, "*/") ? "" : ";"
            body = "$(kept)$(ending)\n  --$(name): $(value);\n"
        end
    end
    head = css[1:prevind(css, block.offset)]
    tail = css[nextind(css, block.offset, length(block.match)):end]
    return head * ":root {" * body * "}" * tail
end

"""
    free_css(css) -> String

`:root` 묶음을 뺀 나머지 CSS.
"""
free_css(css::AbstractString) = String(strip(replace(css, THEME_BLOCK => ""; count=1)))

function change_free_css(css::AbstractString, rules::AbstractString)
    block = match(THEME_BLOCK, css)
    root = block === nothing ? ":root {\n}" : block.match
    return isempty(strip(rules)) ? "$(root)\n" : "$(root)\n\n$(strip(rules))\n"
end

# 값의 종류는 처음 값의 모양으로 안다.
function theme_problem(name, value, default)
    if !isa(value, AbstractString) || isempty(value) || length(value) > 200 || occursin(r"[;{}<>\\\n]|/\*", value)
        return "$(name)에 쓸 수 없는 값입니다"
    elseif startswith(default, "#") && !occursin(r"^(#[0-9a-fA-F]{3,8}|(rgb|hsl)a?\([0-9a-z.,%/ ]+\)|[a-z]+)$", value)
        return "$(name)에는 색이 와야 합니다 (예: #1f6feb)"
    elseif occursin(r"^[0-9.]+px$", default) && !occursin(r"^[0-9]+(\.[0-9]+)?(px|em|rem)$", value)
        return "$(name)에는 길이가 와야 합니다 (예: 14px)"
    end
    return nothing
end
