function simscape_lib_driveline_c7_stiff_r1_lightmass(folder)
% 정확도 점검 보충 (Driveline):
% 1. C7 기어 변속기 (simscape_lib_driveline_couplings.m의 C7)를 그대로 풀어 simscape_lib_driveline_couplings_C7.csv로 쓴다.
% 2. 같은 모델에서 Transmission 블록의 맞물림 강성 kp만 1e9 N·m/rad로 바꿔 simscape_lib_driveline_couplings_C7_stiff.csv로 쓴다.
%    kp (기본 3e5 N·m/rad)와 감쇠 kv (기본 3e4 N·m·s/rad)는 늘 보이는 매개변수이고 켜고 끄는 선택이 없다.
% 3. 케이블 R1을 케이블 질량 1e-9 kg으로 풀어 simscape_lib_driveline_ropes_springs_R1_lightmass.csv로 쓴다.
%    비교용으로 질량을 기본값 1 kg으로 둔 기록도 simscape_lib_driveline_ropes_springs_R1_defaultmass.csv로 쓴다 (질량 모델은 꺼 둔 채).
% 열 형식은 simscape_record_tools의 run과 같다 (t_s, y1, y2, ...). 풀이기 설정도 같다.
if nargin < 1 || isempty(folder)
    folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
maxNumCompThreads(1);
prefix = 'simscape_lib_driveline_';
run_variant('couplings_C7', '', {}, fullfile(folder, [prefix 'couplings_C7.csv']));
run_variant('couplings_C7', 'Transmission', {'kp', '1e9'}, fullfile(folder, [prefix 'couplings_C7_stiff.csv']));
run_variant('ropes_springs_R1', 'Cable', {'mass', '1e-9'}, fullfile(folder, [prefix 'ropes_springs_R1_lightmass.csv']));
run_variant('ropes_springs_R1', 'Cable', {'mass', '1'}, fullfile(folder, [prefix 'ropes_springs_R1_defaultmass.csv']));
end

function run_variant(name, block, values, file)
% 사례 name의 모델을 만들고, block의 매개변수를 values로 바꾼 뒤 풀어 file에 쓴다.
model = simscape_lib_driveline_couplings([], name);
cleanup = onCleanup(@() close_system(model, 0));
if ~isempty(block)
    set_param([model '/' block], values{:});
end
out = sim(model, 'TimeOut', 300);
if numel(out.tout) ~= numel(eval(get_param(model, 'OutputTimes')))
    error('%s: 기록 점 수가 맞지 않는다 (%d점).', name, numel(out.tout));
end
data = [out.tout(:), out.yout];
file_id = fopen(file, 'w');
fprintf(file_id, 't_s%s\n', sprintf(',y%d', 1:size(out.yout, 2)));
fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file_id);
fprintf('%s %s: %d점, 끝 행:%s\n', name, strjoin(values, ' '), size(data, 1), sprintf(' %.9g', data(end, 2:end)));
end
