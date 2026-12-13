function references(name, mode)
% 054 시운전: 예제별 Simscape 기준해를 만든다.
%   name  예제 짧은 이름 (trial_example.m의 목록).
%   mode  'ref' = 정밀 실행 (RelTol = AbsTol = 1e-10), 'ship' = 원래 설정.
results = fullfile(fileparts(mfilename('fullpath')), 'results');
example = trial_example(name);
if strcmp(mode, 'ref')
    tolerance = 1e-10;
else
    tolerance = [];
end
reference(example.folder, example.model, example.setup, example.signals, example.times, ...
    fullfile(results, sprintf('%s_%s.csv', name, mode)), tolerance);
end
