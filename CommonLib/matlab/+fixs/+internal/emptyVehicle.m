function v = emptyVehicle()
%EMPTYVEHICLE One vehicle as the FixsVehBus struct: every layout field, strings as uint8(50) plus <name>Length.
[L, nMax] = fixs.internal.vehicleLayout();
v = struct();
coder.unroll();
for k = 1:size(L, 1)
    if L{k, 2} == 's'
        v.(L{k, 1}) = zeros(nMax, 1, 'uint8');
        v.([L{k, 1} 'Length']) = 0;
    else
        v.(L{k, 1}) = 0;
    end
end
end
