function sy_log(name, samples)
% sy_probe의 시험 하나를 Simscape 기록 (SimscapeLogType all)과 함께 돌려 하위 부품의 변수 이름과
% 0.0 ~ 0.03 s 동안의 모드, 토크 값을 쓴다. 이중 잠김 (dog와 cone이 함께 잠김) 처리를 보기 위한 것이다.
if nargin < 1
    name = 'SY1';
end
if nargin < 2
end
sy_probe_build(name);
model = 'sy_probe_model';
set_param(model, 'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog');
out = sim(model);
simlog = out.simlog;
children = simlog.Y.childIds;
fprintf('Y 하위: %s\n', strjoin(children, ', '));
for c = 1:numel(children)
    node = simlog.Y.(children{c});
    fprintf('%s 변수: %s\n', children{c}, strjoin(node.childIds, ', '));
end
print_series(simlog.Y.dog_clutch, 'dog_clutch', samples);
print_series(simlog.Y.cone_clutch, 'cone_clutch', samples);
print_series(simlog.Y.detent, 'detent', samples);
close_system(model, 0);
end

function print_series(node, label, samples)
ids = node.childIds;
for k = 1:numel(ids)
    child = node.(ids{k});
    if ~isempty(child.childIds)
        print_series(child, [label '.' ids{k}], samples);
        continue;
    end
    t = child.series.time;
    v = child.series.values;
    if isempty(v), continue; end
    text = '';
    for s = samples
        [~, index] = min(abs(t - s));
        text = [text sprintf(' %.4g', v(index))];
    end
    fprintf('%s.%s [%s]:%s\n', label, ids{k}, child.series.unit, text);
end
end
