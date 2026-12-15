function data = readYaml(file)
%READYAML Read the YAML subset FIXS configs use, in plain MATLAB (no Java, no path changes).
%   Block and flow mappings/sequences, quoted and plain scalars, comments.
%   Mapping -> struct, sequence -> 1xN cell, null -> [], booleans/numbers as PyYAML resolves them.
%   Anchors, aliases, tags and block scalars (| >) raise an error naming the line.
text = fileread(file);
lines = splitLines(text, file);
if isempty(lines)
    data = [];
    return;
end
[data, next] = parseBlock(lines, 1, lines(1).indent, file);
if next <= numel(lines)
    fail(file, lines(next).num, 'unexpected indentation');
end
end

%% ---- line preparation --------------------------------------------------
function lines = splitLines(text, file)
raw = regexp(text, '\r?\n', 'split');
lines = struct('indent', {}, 'text', {}, 'num', {});
k = 1;
while k <= numel(raw)
    s = stripComment(raw{k});
    if isempty(strtrim(s)) || any(strcmp(strtrim(s), {'---', '...'}))
        k = k + 1;
        continue;
    end
    num = k;
    % A flow collection may continue on the following lines until its brackets close.
    while bracketDepth(s) > 0 && k < numel(raw)
        k = k + 1;
        s = [s ' ' strtrim(stripComment(raw{k}))]; %#ok<AGROW>
    end
    t = strtrim(s);
    if ~isempty(t) && any(t(1) == '&*!|>?')
        fail(file, num, 'anchors, aliases, tags and block scalars are not supported');
    end
    indent = find(s ~= ' ', 1) - 1;
    lines(end + 1) = struct('indent', indent, 'text', deblank(s(indent + 1:end)), 'num', num); %#ok<AGROW>
    k = k + 1;
end
end

function s = stripComment(s)
q = '';
for i = 1:numel(s)
    c = s(i);
    if isempty(q)
        if c == '''' || c == '"'
            q = c;
        elseif c == '#' && (i == 1 || s(i - 1) == ' ' || s(i - 1) == sprintf('\t'))
            s = s(1:i - 1);
            return;
        end
    elseif c == q
        q = '';
    end
end
end

function d = bracketDepth(s)
d = 0; q = '';
for c = s
    if isempty(q)
        if c == '''' || c == '"', q = c;
        elseif c == '[' || c == '{', d = d + 1;
        elseif c == ']' || c == '}', d = d - 1;
        end
    elseif c == q
        q = '';
    end
end
end

%% ---- block structure ---------------------------------------------------
function [val, i] = parseBlock(lines, i, indent, file)
if isSeqItem(lines(i).text)
    [val, i] = parseSeq(lines, i, indent, file);
else
    [val, i] = parseMap(lines, i, indent, file);
end
end

function tf = isSeqItem(t)
tf = strcmp(t, '-') || startsWith(t, '- ');
end

function [m, i] = parseMap(lines, i, indent, file)
m = struct();
while i <= numel(lines) && lines(i).indent == indent && ~isSeqItem(lines(i).text)
    [key, rest] = splitKey(lines(i).text);
    if isempty(key)
        fail(file, lines(i).num, 'expected "key: value"');
    end
    num = lines(i).num;
    i = i + 1;
    if ~isempty(rest) && any(rest(1) == '|>&*!')
        fail(file, num, 'anchors, aliases, tags and block scalars are not supported');
    elseif ~isempty(rest)
        val = parseValue(rest, file, num);
    elseif i <= numel(lines) && lines(i).indent > indent
        [val, i] = parseBlock(lines, i, lines(i).indent, file);
    elseif i <= numel(lines) && lines(i).indent == indent && isSeqItem(lines(i).text)
        [val, i] = parseSeq(lines, i, indent, file);   % "key:" followed by "- item" at the same indent
    else
        val = [];
    end
    m.(matlab.lang.makeValidName(key)) = val;
end
end

function [c, i] = parseSeq(lines, i, indent, file)
c = {};
while i <= numel(lines) && lines(i).indent == indent && isSeqItem(lines(i).text)
    t = lines(i).text;
    rest = strtrim(t(2:end));
    num = lines(i).num;
    if isempty(rest)
        i = i + 1;
        if i <= numel(lines) && lines(i).indent > indent
            [val, i] = parseBlock(lines, i, lines(i).indent, file);
        else
            val = [];
        end
    elseif ~any(rest(1) == '[{''"') && ~isempty(splitKey(rest))
        % "- key: value" opens a mapping whose keys sit at the column of "key".
        col = indent + numel(t) - numel(rest);
        lines(i).indent = col;
        lines(i).text = rest;
        [val, i] = parseMap(lines, i, col, file);
    else
        val = parseValue(rest, file, num);
        i = i + 1;
    end
    c{end + 1} = val; %#ok<AGROW>
end
end

function [key, rest] = splitKey(t)
% "key: value" or "key:" outside quotes and brackets; key may be quoted.
key = ''; rest = '';
q = ''; d = 0;
for j = 1:numel(t)
    c = t(j);
    if isempty(q)
        if c == '''' || c == '"', q = c;
        elseif c == '[' || c == '{', d = d + 1;
        elseif c == ']' || c == '}', d = d - 1;
        elseif c == ':' && d == 0 && (j == numel(t) || t(j + 1) == ' ')
            key = unquote(strtrim(t(1:j - 1)));
            rest = strtrim(t(j + 1:end));
            return;
        end
    elseif c == q
        q = '';
    end
end
end

%% ---- scalars and flow collections --------------------------------------
function v = parseValue(s, file, num)
s = strtrim(s);
if ~isempty(s) && (s(1) == '[' || s(1) == '{')
    [v, j] = parseFlow(s, 1, file, num);
    if ~isempty(strtrim(s(j:end)))
        fail(file, num, 'text after a flow collection');
    end
else
    v = scalar(s);
end
end

function [v, j] = parseFlow(s, j, file, num)
open = s(j);
close = char(93 + 32 * (open == '{'));   % ']' or '}'
j = j + 1;
if open == '['
    v = {};
else
    v = struct();
end
while true
    j = skipSpace(s, j);
    if j > numel(s)
        fail(file, num, 'unclosed flow collection');
    end
    if s(j) == close
        j = j + 1;
        return;
    end
    if open == '['
        [item, j] = flowItem(s, j, file, num);
        v{end + 1} = item; %#ok<AGROW>
    else
        [key, j] = flowToken(s, j, ':');
        if j > numel(s) || s(j) ~= ':'
            fail(file, num, 'expected ":" in flow mapping');
        end
        [item, j] = flowItem(s, j + 1, file, num);
        v.(matlab.lang.makeValidName(unquote(strtrim(key)))) = item;
    end
    j = skipSpace(s, j);
    if j <= numel(s) && s(j) == ','
        j = j + 1;
    end
end
end

function [item, j] = flowItem(s, j, file, num)
j = skipSpace(s, j);
if j <= numel(s) && (s(j) == '[' || s(j) == '{')
    [item, j] = parseFlow(s, j, file, num);
else
    [tok, j] = flowToken(s, j, '');
    item = scalar(strtrim(tok));
end
end

function [tok, j] = flowToken(s, j, stopAlso)
% Read up to , ] } (or stopAlso) outside quotes.
start = j; q = '';
while j <= numel(s)
    c = s(j);
    if isempty(q)
        if c == '''' || c == '"'
            q = c;
        elseif any(c == ',]}') || (~isempty(stopAlso) && c == stopAlso && (j == numel(s) || s(j + 1) == ' ' || s(j + 1) == '['))
            break;
        end
    elseif c == q
        q = '';
    end
    j = j + 1;
end
tok = s(start:j - 1);
end

function j = skipSpace(s, j)
while j <= numel(s) && s(j) == ' '
    j = j + 1;
end
end

function v = scalar(s)
if isempty(s) || any(strcmp(s, {'~', 'null', 'Null', 'NULL'}))
    v = [];
elseif s(1) == '''' || s(1) == '"'
    v = unquote(s);
elseif any(strcmp(s, {'true', 'True', 'TRUE', 'yes', 'Yes', 'YES', 'on', 'On', 'ON'}))
    v = true;
elseif any(strcmp(s, {'false', 'False', 'FALSE', 'no', 'No', 'NO', 'off', 'Off', 'OFF'}))
    v = false;
elseif ~isempty(regexp(s, '^[-+]?(0|[1-9][0-9_]*)$', 'once'))
    v = str2double(strrep(s, '_', ''));
elseif ~isempty(regexp(s, '^0x[0-9a-fA-F_]+$', 'once'))
    v = double(hex2dec(strrep(s(3:end), '_', '')));
elseif ~isempty(regexp(s, '^[-+]?([0-9][0-9_]*)?\.[0-9_]*([eE][-+][0-9]+)?$', 'once')) && any(isstrprop(s, 'digit'))
    v = str2double(strrep(s, '_', ''));
elseif ~isempty(regexp(s, '^[-+]?\.(inf|Inf|INF)$', 'once'))
    v = (1 - 2 * (s(1) == '-')) * Inf;
elseif ~isempty(regexp(s, '^\.(nan|NaN|NAN)$', 'once'))
    v = NaN;
else
    v = s;
end
end

function s = unquote(s)
if numel(s) >= 2 && s(1) == '''' && s(end) == ''''
    s = strrep(s(2:end - 1), '''''', '''');
elseif numel(s) >= 2 && s(1) == '"' && s(end) == '"'
    s = s(2:end - 1);
    s = strrep(s, '\\', char(0));
    s = strrep(strrep(strrep(s, '\"', '"'), '\n', newline), '\t', sprintf('\t'));
    s = strrep(s, char(0), '\');
end
end

function fail(file, num, msg)
error('FIXS:yaml', '%s, line %d: %s', file, num, msg);
end
