function n = recordSizeMax(mask, maxString)
%RECORDSIZEMAX Largest vehicle record (3-byte record header included) for the masked fields.
%   maxString is the longest string allowed on the wire: 255 for what TrafficLayer may send,
%   the second output of vehicleLayout() for what this block sends.
L = fixs.internal.vehicleLayout();
bytes = struct('s', 1 + maxString, 'f', 4, 'I', 4, 'i', 4, 'H', 2, 'b', 1);
n = 3;
for k = 1:size(L, 1)
    if mask(k)
        n = n + bytes.(L{k, 2});
    end
end
end
