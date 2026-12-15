function [v, ok] = decodeVehicle(v, buf, pos, last, mask)
%DECODEVEHICLE Fill vehicle struct v from the record body buf(pos:last).
%   mask(k) = 1 when layout field k is on the wire. ok = false if the body is too short.
L = fixs.internal.vehicleLayout();
nMax = fixs.internal.maxStringLength();
ok = true;
coder.unroll();
for k = 1:size(L, 1)
    if ok && mask(k)
        switch L{k, 2}
            case 's'
                if pos > last
                    ok = false;
                else
                    n = double(buf(pos));
                    pos = pos + 1;
                    if pos + n - 1 > last
                        ok = false;
                    else
                        s = zeros(nMax, 1, 'uint8');
                        for j = 1:min(n, nMax)
                            s(j) = buf(pos + j - 1);
                        end
                        v.(L{k, 1}) = s;
                        v.([L{k, 1} 'Length']) = min(n, nMax);
                        pos = pos + n;
                    end
                end
            case 'f'
                if pos + 3 > last, ok = false;
                else, v.(L{k, 1}) = double(typecast(take(buf, pos, 4), 'single')); pos = pos + 4; end
            case 'I'
                if pos + 3 > last, ok = false;
                else, v.(L{k, 1}) = double(typecast(take(buf, pos, 4), 'uint32')); pos = pos + 4; end
            case 'i'
                if pos + 3 > last, ok = false;
                else, v.(L{k, 1}) = double(typecast(take(buf, pos, 4), 'int32')); pos = pos + 4; end
            case 'H'
                if pos + 1 > last, ok = false;
                else, v.(L{k, 1}) = double(typecast(take(buf, pos, 2), 'uint16')); pos = pos + 2; end
            case 'b'
                if pos > last, ok = false;
                else, v.(L{k, 1}) = double(typecast(buf(pos), 'int8')); pos = pos + 1; end
        end
    end
end
end

function b = take(buf, pos, n)
% Fixed-size slice, so code generation sees a constant length.
b = zeros(1, n, 'uint8');
for j = 1:n
    b(j) = buf(pos + j - 1);
end
end
