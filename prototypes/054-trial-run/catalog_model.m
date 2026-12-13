function catalog_model(model_file)
% 054 시운전: 모델 하나의 블록 (라이브러리 마스크 안은 보지 않음)과 풀이 설정을 출력한다.
[~, model] = fileparts(model_file);
load_system(model_file);
fprintf('## %s\nsolver %s, stop %s, reltol %s, abstol %s, maxstep %s\n', model, get_param(model, 'Solver'), ...
    get_param(model, 'StopTime'), get_param(model, 'RelTol'), get_param(model, 'AbsTol'), get_param(model, 'MaxStep'));
blocks = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'off', 'Type', 'block');
kinds = {};
for b = 1:numel(blocks)
    ref = get_param(blocks{b}, 'ReferenceBlock');
    if isempty(ref)
        kind = ['BlockType:' get_param(blocks{b}, 'BlockType')];
    else
        kind = strrep(ref, newline, ' ');
    end
    kinds{end + 1} = kind; %#ok<AGROW>
end
[u, ~, k] = unique(kinds);
counts = accumarray(k(:), 1);
for b = 1:numel(u)
    fprintf('- %d x %s\n', counts(b), u{b});
end
end
