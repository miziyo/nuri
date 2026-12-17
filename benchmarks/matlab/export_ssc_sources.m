function count = export_ssc_sources(output_folder)
% Simscape 라이브러리의 .ssc 원본을 저장소 밖 폴더 local/ssc로 복사한다 (작업 폴더 스레드가 식을 읽는 곳).
% 사용: export_ssc_sources() -> <저장소>/local/ssc/<physmod 아래 상대 경로>
% local/은 .gitignore에 있다. MathWorks 원본은 커밋하지 않는다 (docs/handoff.md).
% 돌려주는 값: 복사한 파일 수.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'local', 'ssc');
end
source_root = fullfile(matlabroot, 'toolbox', 'physmod');
files = dir(fullfile(source_root, '**', '*.ssc'));
count = 0;
for k = 1:numel(files)
    relative_folder = erase(files(k).folder, source_root);
    target_folder = fullfile(output_folder, relative_folder);
    if ~isfolder(target_folder)
        mkdir(target_folder);
    end
    copyfile(fullfile(files(k).folder, files(k).name), fullfile(target_folder, files(k).name));
    count = count + 1;
end
fprintf('.ssc %d개를 %s에 복사했다.\n', count, output_folder);
end
