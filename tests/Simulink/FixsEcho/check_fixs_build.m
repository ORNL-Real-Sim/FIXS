function ok = check_fixs_build(what)
%CHECK_FIXS_BUILD Compile-only checks of the FIXS block; no SUMO or TrafficLayer needed.
%   check_fixs_build('codegen')    System objects simulate as generated code (what dSPACE builds)
%   check_fixs_build('dspace')     the dSPACE transport compiles (needs the dSPACE RTI)
%   check_fixs_build('nodspace')   with dSPACE off the path the library loads and the host transport compiles
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', '..', '..', 'CommonLib', 'matlab'));
work = tempname;
mkdir(work);
copyfile(fullfile(here, 'fixs_echo.slx'), work);
copyfile(fullfile(here, 'config.yaml'), work);
old = cd(work);
restore = onCleanup(@() cd(old));

if strcmp(what, 'nodspace')
    p = strsplit(path, pathsep);
    rmpath(p{contains(p, 'dSPACE', 'IgnoreCase', true)});
    fprintf('dsmpblib on path: %d\n', exist('dsmpblib', 'file') ~= 0);
end

mdl = 'fixs_echo';
load_system(fullfile(work, [mdl '.slx']));
set_param(mdl, 'PreLoadFcn', '');
blk = [mdl '/FIXS'];
switch what
    case 'codegen'
        % A disabled link no longer sees the library's dictionary, so give the model its own.
        set_param(blk, 'LinkStatus', 'inactive');
        set_param(mdl, 'DataDictionary', 'FIXS.sldd');
        for b = {'Depack', 'SpeedCommand', 'StepTrigger', 'Pack'}
            set_param([blk '/Core/' b{1}], 'SimulateUsing', 'Code generation');
        end
    case 'dspace'
        set_param(blk, 'Transport', 'dSPACE (ConfigurationDesk TCP)');
        set_param(mdl, 'InitFcn', ['if any(exist(''dsmpb_private'', ''file'') ~= 0), ' ...
            'dsmpb_private(''dsmpb_mdlclblib'', ''Init'', bdroot); end']);
end
ok = true;
try
    lastwarn('');
    set_param(mdl, 'SimulationCommand', 'update');
    [msg, id] = lastwarn;
    fprintf('RESULT %s: model update OK%s\n', what, ternary(isempty(msg), '', [' (last warning ' id ': ' msg ')']));
    ph = get_param([blk '/Core/Depack'], 'PortHandles');
    feval(mdl, [], [], [], 'compile');
    fprintf('RESULT %s: traffic port %s, Depack input width %s\n', what, ...
        mat2str(get_param(ph.Outport(2), 'CompiledPortDimensions')), ...
        mat2str(get_param(ph.Inport(1), 'CompiledPortDimensions')));
    feval(mdl, [], [], [], 'term');
catch e
    ok = false;
    fprintf('RESULT %s: FAILED\n%s\n', what, getReport(e, 'extended', 'hyperlinks', 'off'));
end
close_system(mdl, 0);
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
