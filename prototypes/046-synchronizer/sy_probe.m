function sy_probe(output_folder, names)
% Synchronizer 검은 상자 시험. 모델은 sy_probe_build가 만든다. 출력: [ω_H, ω_R, X1, X2, x_S].
if nargin < 2
    names = {'SY1', 'SY2', 'SY3', 'SY4'};
end
for k = 1:numel(names)
    name = names{k};
    sy_probe_build(name);
    model = 'sy_probe_model';
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['sy_' name '.csv']));
        y = out.yout;
        fprintf('%s: 끝 ω_H %.9g ω_R %.9g X1 %.6g X2 %.6g x_S %.6g | X1 범위 [%.6g, %.6g] X2 범위 [%.6g, %.6g]\n', name, y(end, 1), y(end, 2), ...
            y(end, 3), y(end, 4), y(end, 5), min(y(:, 3)), max(y(:, 3)), min(y(:, 4)), max(y(:, 4)));
    catch ex
        message = ex.message;
        for c = 1:numel(ex.cause)
            message = [message ' | ' ex.cause{c}.message];
        end
        fprintf('%s 실패: %s\n', name, regexprep(message, '\s+', ' '));
    end
    close_system(model, 0);
end
end

