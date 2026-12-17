function blkStruct = slblocks
%SLBLOCKS Lists the FIXS library in the Simulink Library Browser when this folder is on the path.
Browser.Library = 'FIXS';
Browser.Name = 'FIXS';
blkStruct.Browser = Browser;
end
