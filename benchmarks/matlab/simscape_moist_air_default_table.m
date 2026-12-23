% simscape_moist_air_default_table  Moist Air Properties (MA) 블록의 기본 대화 상자 매개변수를 숫자로 풀어 텍스트로 쓴다.
% 빈 모델에 블록을 새로 넣고, DialogParameters의 이름마다 값 문자열을 읽는다.
% 값이 표현식이면 기본 작업공간에서 계산해 숫자 벡터로 바꾼다. 열거형과 단위 항목은 문자열 그대로 쓴다.
% 출력: simscape_lib_fluid_systems_simscape_default_moist_air.txt (현재 폴더). 한 줄 형식: 이름 = [숫자 ...] 단위
load_system('fl_lib');
mdl = 'ma_default_table';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
new_system(mdl);
blk = [mdl '/P'];
add_block(sprintf('fl_lib/Moist Air/Utilities/Moist Air Properties\n(MA)'), blk);
dp = get_param(blk, 'DialogParameters');
names = fieldnames(dp);
fid = fopen('simscape_lib_fluid_systems_simscape_default_moist_air.txt', 'w');
fprintf(fid, '# Simscape Moist Air Properties (MA) block, default dialog parameters (R2026a).\n');
fprintf(fid, '# name = [numbers] unit. Matrices are written row by row with size [rows cols]. Non-numeric values are kept as text.\n');
for i = 1:numel(names)
    n = names{i};
    if endsWith(n, '_unit') || endsWith(n, '_conf')
        continue
    end
    v = get_param(blk, n);
    unit = '';
    if isfield(dp, [n '_unit'])
        unit = get_param(blk, [n '_unit']);
    end
    x = [];
    try
        x = evalin('base', v);
    catch
    end
    if isnumeric(x) && ~isempty(x)
        sz = size(x);
        y = x.';
        txt = strjoin(arrayfun(@(a) num2str(a, 17), y(:)', 'UniformOutput', false), ' ');
        if min(sz) > 1
            fprintf(fid, '%s = [%s] %s size [%d %d]\n', n, txt, unit, sz(1), sz(2));
        else
            fprintf(fid, '%s = [%s] %s\n', n, txt, unit);
        end
    else
        fprintf(fid, '%s = %s %s\n', n, v, unit);
    end
end
fclose(fid);
close_system(mdl, 0);
