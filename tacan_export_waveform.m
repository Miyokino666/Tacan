function tacan_export_waveform(model,kind,path)
% Stream the entire record to little-endian float32, one real sample each.
% Time is implicit: t=n/Fs. Use model metadata to load the file.
if strcmpi(kind,'rf'), fs=model.cfg.fsRF;
elseif strcmpi(kind,'baseband'), fs=model.cfg.fsBaseband;
else, error('kind must be rf or baseband'); end
N=round(model.cfg.duration*fs); bytes=4*N;
folder=fileparts(path); if ~exist(folder,'dir'), mkdir(folder); end
try
    disk=java.io.File(folder);
    if double(disk.getUsableSpace())<bytes+1e9
        error('TACAN:DiskSpace','Need %.2f GB plus 1 GB reserve for %s.',bytes/1e9,path);
    end
catch err
    if strcmp(err.identifier,'TACAN:DiskSpace'), rethrow(err); end
end
[fid,msg]=fopen(path,'w','ieee-le'); assert(fid>=0,msg);
cleanup=onCleanup(@() fclose(fid)); %#ok<NASGU>
block=model.cfg.blockSamples;
for first=0:block:N-1
    count=min(block,N-first);
    y=tacan_read_block(model,kind,first,count);
    written=fwrite(fid,y,'single'); assert(written==count,'Disk write failed.');
end
fprintf('%s: %d samples, %.2f MB, Fs=%.3f MHz\n',kind,N,bytes/1e6,fs/1e6);
end
