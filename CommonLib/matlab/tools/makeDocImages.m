function makeDocImages()
% Regenerates the FIXS block pictures in doc/images/simulink from the library and fixs_echo.slx.
here = fileparts(mfilename('fullpath'));
repo = fullfile(here, '..', '..', '..');
out = fullfile(repo, 'doc', 'images', 'simulink');
if ~isfolder(out), mkdir(out); end
addpath(fullfile(here, '..'));

load_system('FIXS');
snap('FIXS', fullfile(out, 'fixs_library.png'));

mdl = 'fixs_one_ego';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
add_block('FIXS/FIXS', [mdl '/FIXS'], 'Position', [240 120 500 300], ...
    'ConfigFile', fullfile(repo, 'tests', 'Simulink', 'FixsEcho', 'config.yaml'));
vehicleModel([mdl '/Your vehicle model'], [660 140 800 210]);
for k = 1:2
    [ps, pd] = ends(mdl, sprintf('FIXS/%d', k), sprintf('Your vehicle model/%d', k));
    x = 560 + 30 * (k - 1);
    add_line(mdl, [ps; x ps(2); x pd(2); pd]);
    [ps, pd] = ends(mdl, sprintf('Your vehicle model/%d', k), sprintf('FIXS/%d', k));
    add_line(mdl, [ps; 840 + 20 * k ps(2); 840 + 20 * k 100 - 20 * k; 200 - 20 * k 100 - 20 * k; 200 - 20 * k pd(2); pd]);
end
snap(mdl, fullfile(out, 'fixs_one_ego.png'));
close_system(mdl, 0);

echo = fullfile(repo, 'tests', 'Simulink', 'FixsEcho', 'fixs_echo.slx');
load_system(echo);
snap('fixs_echo', fullfile(out, 'fixs_echo_three_egos.png'));
close_system('fixs_echo', 0);
fprintf('Pictures in %s\n', out);
end

function vehicleModel(sys, pos)
% An empty subsystem with the user's four ports, standing for their vehicle model.
add_block('built-in/Subsystem', sys, 'Position', pos);
names = {'speedCmd', 'accelCmd'; 'speed', 'accel'};
for k = 1:2
    add_block('built-in/Inport', [sys '/' names{1, k}], 'Position', [40 40 * k 70 40 * k + 14]);
    add_block('built-in/Outport', [sys '/' names{2, k}], 'Position', [240 40 * k 270 40 * k + 14]);
    add_line(sys, [names{1, k} '/1'], [names{2, k} '/1']);
end
set_param(sys, 'ContentPreviewEnabled', 'off');
end

function snap(sys, file)
open_system(sys);
print(['-s' sys], '-dpng', '-r110', file);
end

function [ps, pd] = ends(mdl, src, dst)
i = find(src == '/', 1, 'last'); j = find(dst == '/', 1, 'last');
hs = get_param([mdl '/' src(1:i - 1)], 'PortHandles');
hd = get_param([mdl '/' dst(1:j - 1)], 'PortHandles');
ps = get_param(hs.Outport(str2double(src(i + 1:end))), 'Position');
pd = get_param(hd.Inport(str2double(dst(j + 1:end))), 'Position');
end
