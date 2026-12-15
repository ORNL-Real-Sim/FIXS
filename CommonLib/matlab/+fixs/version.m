function v = version()
%VERSION FIXS version this MATLAB code belongs to.
%   Read from the repository VERSION file, or from BUILD_INFO.txt in a release bundle.
persistent cached
if isempty(cached)
    root = fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
    cached = 'unknown';
    vf = fullfile(root, 'VERSION');
    bf = fullfile(root, 'BUILD_INFO.txt');
    if isfile(vf)
        cached = strtrim(fileread(vf));
    elseif isfile(bf)
        tok = regexp(fileread(bf), 'FIXS Version:\s*(\S+)', 'tokens', 'once');
        if ~isempty(tok), cached = tok{1}; end
    end
end
v = cached;
end
