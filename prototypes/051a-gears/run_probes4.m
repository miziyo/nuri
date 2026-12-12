% 051a 시험 묶음 4: 가변 효율 유효 범위, Harmonic 링 회전 + 부하 의존, 고장 기능 확인.
here = fileparts(mfilename('fullpath'));
addpath(here);
data = fullfile(here, 'data');
VE = 'sdl_lib/Gears/Simple Gear with Variable Efficiency';
HD = 'sdl_lib/Gears/Harmonic Drive';
ve_ports = {'L',1,'s','S','0.5 + 0*u'; 'L',2,'r','V','sin(u)'; 'R',1,'r','T','cos(u)'};
checks = {
  've_ok', VE, {'min_efficiency','0.01'}, ve_ports
  've_min0', VE, {'min_efficiency','0'}, ve_ports
  've_min1', VE, {'min_efficiency','1'}, ve_ports
  've_min_gt1', VE, {'min_efficiency','1.1'}, ve_ports
  've_pth0', VE, {'pwr_thr','0'}, ve_ports
  've_ratio0', VE, {'ratio','0'}, ve_ports
  'hd_ld_rot', HD, {'model_circular_spline_rotation','true','friction_model','sdl.enum.gear_efficiencies_load.loadDependent'}, ...
      {'L',1,'r','V','sin(u)'; 'R',1,'r','T','cos(u)'; 'R',2,'r','V','0*u'}
};
for k = 1:size(checks, 1)
  try
    gear_probe(data, ['chk_' checks{k, 1}], checks{k, 2}, checks{k, 3}, checks{k, 4}, 0.01);
    fprintf('CHECK %s: OK\n', checks{k, 1});
  catch err
    msg = err.message;
    if ~isempty(err.cause), msg = err.cause{1}.message; end
    fprintf('CHECK %s: ERROR %s\n', checks{k, 1}, msg);
  end
end
% 고장 기능: Simulink Fault Analyzer 설치와 라이선스.
v = ver;
fprintf('FAULT toolbox installed: %d\n', any(contains({v.Name}, 'Fault')));
fprintf('FAULT license: %d\n', license('test', 'Simulink_Fault_Analyzer'));
fprintf('FAULT addFault function: %d\n', exist('Simulink.fault.addFault') > 0);
