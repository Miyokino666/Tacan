function y=tacan_read_block(model,kind,firstSample,count)
% Zero-based integer sample index. Return float32 samples of the RF input.
% For bandpass sampling, the RF band aliases to the stored model's IF band.
% [0,duration) is the sample interval; the final truth row includes t=6.
% Canonical RNG substreams allow arbitrary blocks/re-reading without
% changing the AWGN sequence. No noise is generated when sigma=0.
if strcmpi(kind,'rf')
    fs=model.cfg.fsRF; sigma=model.cfg.noiseStdRF;
elseif strcmpi(kind,'baseband')
    fs=model.cfg.fsBaseband; sigma=model.cfg.noiseStdBaseband;
else
    error('kind must be rf or baseband');
end
assert(firstSample>=0 && count>=1 && mod(firstSample,1)==0 && mod(count,1)==0);
assert(firstSample+count<=round(model.cfg.duration*fs),'Requested block exceeds record.');
half=2.5*model.cfg.pulseWidth;
centers=model.pulses.Peak_s;
selected=find(centers>=(firstSample/fs-half) & ...
    centers<=((firstSample+count-1)/fs+half));
y=zeros(count,1,'single');
for k=selected(:)'
    lo=max(firstSample,ceil((centers(k)-half)*fs));
    hi=min(firstSample+count-1,floor((centers(k)+half)*fs));
    if hi<lo, continue; end
    n=(lo:hi)'; tau=(n-centers(k)*fs)/fs;
    g=exp(-4*log(2)*(tau/model.cfg.pulseWidth).^2);
    jj=n-firstSample+1;
    y(jj)=y(jj)+single(model.pulses.Amplitude(k)*g);
end
if strcmpi(kind,'rf')
    % Integer-frequency rational phase avoids huge arguments at t~6 s and
    % preserves exact carrier phase when a block boundary crosses a pulse.
    common=gcd(round(fs),round(model.fcHz)); period=round(fs/common);
    n=(firstSample:firstSample+count-1)';
    phase=2*pi*mod(mod(n,period)*round(model.fcHz/common),period)/period;
    y=y.*single(cos(phase));
end
if sigma>0
    seed=model.cfg.seed+1009*strcmpi(kind,'rf');
    noiseStream=RandStream('mrg32k3a','Seed',seed);
    canonical=4096;
    for b=floor(firstSample/canonical):floor((firstSample+count-1)/canonical)
        noiseStream.Substream=b+1;
        z=randn(noiseStream,canonical,1);
        lo=max(firstSample,b*canonical);
        hi=min(firstSample+count-1,(b+1)*canonical-1);
        target=(lo:hi)'-firstSample+1;
        source=(lo:hi)'-b*canonical+1;
        y(target)=y(target)+single(sigma*z(source));
    end
end
end
