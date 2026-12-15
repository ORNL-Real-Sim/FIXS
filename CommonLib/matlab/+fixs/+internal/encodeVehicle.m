function [buf, pos] = encodeVehicle(buf, pos, v, mask)
%ENCODEVEHICLE Write the masked fields of vehicle struct v into buf starting at pos.
%   Returns the index after the last byte written. buf must be large enough.
L = fixs.internal.vehicleLayout();
nMax = fixs.internal.maxStringLength();
coder.unroll();
for k = 1:size(L, 1)
    if mask(k)
        switch L{k, 2}
            case 's'
                n = min(max(round(v.([L{k, 1} 'Length'])), 0), nMax);
                buf(pos) = uint8(n);
                s = v.(L{k, 1});
                for j = 1:n
                    buf(pos + j) = s(j);
                end
                pos = pos + 1 + n;
            case 'f'
                [buf, pos] = put(buf, pos, typecast(single(v.(L{k, 1})), 'uint8'));
            case 'I'
                [buf, pos] = put(buf, pos, typecast(uint32(v.(L{k, 1})), 'uint8'));
            case 'i'
                [buf, pos] = put(buf, pos, typecast(int32(v.(L{k, 1})), 'uint8'));
            case 'H'
                [buf, pos] = put(buf, pos, typecast(uint16(v.(L{k, 1})), 'uint8'));
            case 'b'
                [buf, pos] = put(buf, pos, typecast(int8(v.(L{k, 1})), 'uint8'));
        end
    end
end
end

function [buf, pos] = put(buf, pos, bytes)
for j = 1:numel(bytes)
    buf(pos + j - 1) = bytes(j);
end
pos = pos + numel(bytes);
end
