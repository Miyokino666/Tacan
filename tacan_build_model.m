function [model,report] = tacan_build_model(cfg)
% Build a complete pulse-event representation of one received TACAN station.
% TOA is the leading-edge 50%-V point, NOT the Gaussian peak time.
% No propagation delay, Doppler, multipath, or RF hardware errors are assumed.
assert(cfg.duration>0 && cfg.channelX>=1 && cfg.channelX<=126 && mod(cfg.channelX,1)==0);
assert(cfg.a1>=0.12 && cfg.a1<=0.30 && cfg.a2>=0.12 && cfg.a2<=0.30 ...
    && cfg.a1+cfg.a2<=0.55,'Nominal modulation-depth limits exceeded.');
assert(cfg.pulseWidth>=3e-6 && cfg.pulseWidth<=4e-6);
assert(cfg.dotDuration>=0.1 && cfg.dotDuration<=0.125);
assert(cfg.noiseStdRF>=0 && cfg.noiseStdBaseband>=0);
stream=RandStream('mt19937ar','Seed',cfg.seed);
T=cfg.duration; pw=cfg.pulseWidth;
if cfg.channelX<=63
    fc=(961+cfg.channelX)*1e6;
else
    fc=(1087+cfg.channelX)*1e6;
end
if isfield(cfg,'rfHalfBandwidthHz'), halfBand=cfg.rfHalfBandwidthHz;
else, halfBand=1e6; end
fLow=fc-halfBand; fHigh=fc+halfBand;
% A positive RF band must fit strictly inside one Nyquist zone, so that its
% real-signal replicas do not overlap. Effective band, not infinite support.
zone=floor(fLow/(cfg.fsRF/2));
assert(fLow>zone*cfg.fsRF/2 && fHigh<(zone+1)*cfg.fsRF/2, ...
    'RF band crosses a Nyquist-zone boundary; choose another Fs.');
assert(cfg.fsBaseband>=2e6);

% Keep the requested sine formula, with fixed calibrated phase offsets.
% At north, negative-slope midpoints align with the leading 50% points of
% main pulse #10 and auxiliary pulse #12 (both 132 us after group start).
% theta(t)=theta0+alpha(t); beta(t)=beta0+9*alpha(t).
theta0=2*pi*15*132e-6-pi;
beta0=2*pi*135*132e-6-pi;

groupStart=(0:ceil(T*135)-1)'/135;
groupStart=groupStart(groupStart<T);
isMain=mod((0:numel(groupStart)-1)',9)==0;
pairStart=[]; pairType=strings(0,1); groupId=[];
lastLeading=zeros(size(groupStart));
for g=1:numel(groupStart)
    if isMain(g), n=12; spacing=30e-6; tag="main";
    else, n=6; spacing=24e-6; tag="auxiliary"; end
    p=groupStart(g)+(0:n-1)'*spacing;
    pairStart=[pairStart;p]; pairType=[pairType;repmat(tag,n,1)]; %#ok<AGROW>
    groupId=[groupId;repmat(g,n,1)]; %#ok<AGROW>
    lastLeading(g)=p(end)+12e-6;
end

% Schedule occupancy at 0.1-us resolution: references reserve their ENTIRE
% burst, including Gaussian support, so no lower-priority pulse is inserted.
tick=1e-7; bins=ceil(T/tick)+1;
blocked=false(bins,1); normalBusy=false(bins,1);
support=2.5*pw;
for g=1:numel(groupStart)
    blocked=mark(blocked,groupStart(g)+pw/2-support, ...
        lastLeading(g)+pw/2+support,tick);
end
[onIntervals,morseText]=morseIntervals(cfg);
keyed=false(bins,1);
for k=1:size(onIntervals,1)
    keyed=mark(keyed,onIntervals(k,1),onIntervals(k,2)-tick/10,tick);
end

% ID cadence is phase-locked to 135 Hz: 10 ID groups per sector period.
% Each key-down group comprises ID pair + equalizer pair 100 us later.
idGrid=(1:ceil(T*1350))'/1350;
idGrid=idGrid(idGrid+112e-6+pw/2+support<T);
for k=1:numel(idGrid)
    t=idGrid(k);
    if ~any(t>=onIntervals(:,1) & t+112e-6+pw/2+support<onIntervals(:,2)), continue; end
    if isBlocked(blocked,t+pw/2-support,t+112e-6+pw/2+support,tick), continue; end
    pairStart=[pairStart;t;t+100e-6]; %#ok<AGROW>
    pairType=[pairType;"identification";"equalizer"]; %#ok<AGROW>
    groupId=[groupId;0;0]; %#ok<AGROW>
end
unavailable=blocked|keyed;

% Synthetic interrogations received AT the station; reply leading edge is
% exactly 50 us later. All accepted/rejected queries are exported.
q=[]; aircraft=[];
for a=1:cfg.aircraftCount
    qt=rand(stream)/cfg.interrogationRatePerAircraft;
    while qt<T
        q(end+1,1)=qt; aircraft(end+1,1)=a; %#ok<AGROW>
        qt=qt+(0.8+0.4*rand(stream))/cfg.interrogationRatePerAircraft;
    end
end
[q,order]=sort(q); aircraft=aircraft(order);
accepted=false(size(q)); reason=repmat("outside record",size(q));
for k=1:numel(q)
    t=q(k)+50e-6;
    lo=t+pw/2-support; hi=t+12e-6+pw/2+support;
    if hi>=T, continue; end
    if isBlocked(unavailable,lo,hi,tick)
        reason(k)="reference/identification priority"; continue;
    end
    if normalBusy(min(bins,max(1,round(t/tick)+1)))
        reason(k)="dead time"; continue;
    end
    accepted(k)=true; reason(k)="accepted";
    pairStart(end+1,1)=t; pairType(end+1,1)="reply"; groupId(end+1,1)=0;
    normalBusy=mark(normalBusy,t-cfg.deadTime,t+cfg.deadTime,tick);
end

% Fill the remaining ordinary-pair budget each second. 2700 pairs/s refers
% to replies+squitter, NOT references or Morse pairs. During key-down both
% replies and squitter are suppressed. Randomized packing with a hard-core
% 60-us exclusion is the traffic model; no measured squitter CDF is claimed.
for sec=0:ceil(T)-1
    l=sec; r=min(T,sec+1);
    onLength=sum(max(0,min(r,onIntervals(:,2))-max(l,onIntervals(:,1))));
    target=round(cfg.normalPairRate*(r-l-onLength));
    have=nnz(pairType=="reply" & pairStart>=l & pairStart<r);
    attempts=0;
    while have<target
        attempts=attempts+1;
        assert(attempts<max(100000,1000*target),'Unable to pack requested ordinary pair rate.');
        t=l+(r-l)*rand(stream);
        if t+12e-6+pw/2+support>=T || t+pw/2-support<0, continue; end
        if normalBusy(min(bins,max(1,round(t/tick)+1))) || ...
                isBlocked(unavailable,t+pw/2-support,t+12e-6+pw/2+support,tick), continue; end
        pairStart(end+1,1)=t; pairType(end+1,1)="squitter"; groupId(end+1,1)=0;
        normalBusy=mark(normalBusy,t-cfg.deadTime,t+cfg.deadTime,tick);
        have=have+1;
    end
end
[pairStart,order]=sort(pairStart); pairType=pairType(order); groupId=groupId(order);
valid=pairStart+12e-6<T;
pairStart=pairStart(valid); pairType=pairType(valid); groupId=groupId(valid);
pairID=(1:numel(pairStart))';
pairs=table(pairID,pairStart,pairType,groupId, ...
    'VariableNames',{'PairID','TOA_s','Type','ReferenceGroupID'});
toa=reshape([pairStart pairStart+12e-6].',[],1);
type=repelem(pairType,2); id=repelem(pairID,2);
[toa,order]=sort(toa); type=type(order); id=id(order);
peak=toa+pw/2;
alpha=cfg.bearingStartDeg+(cfg.bearingEndDeg-cfg.bearingStartDeg)*peak/T;
theta=theta0+alpha*pi/180; beta=beta0+9*alpha*pi/180;
amp=1+cfg.a1*sin(2*pi*15*peak-theta)+cfg.a2*sin(2*pi*135*peak-beta);
pulses=table(toa,peak,type,id,amp,alpha,theta,beta, ...
    'VariableNames',{'TOA_s','Peak_s','Type','PairID','Amplitude', ...
    'Bearing_deg','Theta_rad','Beta_rad'});
refType=repmat("auxiliary",numel(groupStart),1); refType(isMain)="main";
refs=table((1:numel(groupStart))',groupStart,refType,lastLeading, ...
    'VariableNames',{'GroupID','TOA_s','Type','LastLeading_s'});
interrogations=table(q,aircraft,q+50e-6,accepted,reason, ...
    'VariableNames',{'StationArrival_s','AircraftID','ScheduledReply_s','Accepted','Reason'});
tt=linspace(0,T,round(T*1000)+1)';
bearing=cfg.bearingStartDeg+(cfg.bearingEndDeg-cfg.bearingStartDeg)*tt/T;
truth=table(tt,bearing,theta0+bearing*pi/180,beta0+9*bearing*pi/180, ...
    'VariableNames',{'Time_s','Bearing_deg','Theta_rad','Beta_rad'});
model=struct('cfg',cfg,'fcHz',fc,'interrogationHz',(1024+cfg.channelX)*1e6, ...
    'theta0',theta0,'beta0',beta0,'pulses',pulses,'pairs',pairs, ...
    'references',refs,'interrogations',interrogations,'truth',truth, ...
    'identOnIntervals',onIntervals,'morseText',morseText, ...
    'rfDefinition','sum_k A_k*g(t-Peak_k)*cos(2*pi*fc*t); Gaussian truncated at +/-2.5 FWHM');
model.effectiveRfBandHz=[fLow fHigh];
model.aliasCarrierHz=abs(mod(fc+cfg.fsRF/2,cfg.fsRF)-cfg.fsRF/2);
model.nyquistZone=zone+1;
model.spectralInversion=mod(zone+1,2)==0;
types=unique(pairType); pairCount=arrayfun(@(s) nnz(pairType==s),types);
report=struct('counts',table(types,pairCount,2*pairCount, ...
    'VariableNames',{'Type','Pairs','Pulses'}),'mainGroups',nnz(isMain), ...
    'auxiliaryGroups',nnz(~isMain),'ordinaryPairs',nnz(pairType=="reply"|pairType=="squitter"));
end

function mask=mark(mask,a,b,tick)
    lo=max(1,floor(a/tick)+1); hi=min(numel(mask),ceil(b/tick)+1);
    if hi>=lo, mask(lo:hi)=true; end
end
function yes=isBlocked(mask,a,b,tick)
    lo=max(1,floor(a/tick)+1); hi=min(numel(mask),ceil(b/tick)+1);
    yes=a<0 || b>(numel(mask)-1)*tick || any(mask(lo:hi));
end
function [intervals,text]=morseIntervals(cfg)
    abc='ABCDEFGHIJKLMNOPQRSTUVWXYZ';
    codes={'.-','-...','-.-.','-..','.','..-.','--.','....','..','.---', ...
        '-.-','.-..','--','-.','---','.--.','--.-','.-.','...','-', ...
        '..-','...-','.--','-..-','-.--','--..'};
    name=upper(char(cfg.identifier)); assert(numel(name)==3 && all(ismember(name,abc)));
    offsets=zeros(0,2); cursor=0; text='';
    for c=1:3
        code=codes{find(abc==name(c),1)}; text=[text code ' ']; %#ok<AGROW>
        for s=1:numel(code)
            len=cfg.dotDuration*(1+2*(code(s)=='-'));
            offsets(end+1,:)=[cursor cursor+len]; %#ok<AGROW>
            cursor=cursor+len;
            if s<numel(code), cursor=cursor+cfg.dotDuration; end
        end
        if c<3, cursor=cursor+3*cfg.dotDuration; end
    end
    assert(cursor<=5,'Three-letter ID must finish within 5 seconds.');
    intervals=zeros(0,2);
    for start=cfg.identStart:cfg.identPeriod:cfg.duration
        a=offsets+start; a(:,1)=max(a(:,1),0); a(:,2)=min(a(:,2),cfg.duration);
        intervals=[intervals;a(a(:,2)>a(:,1),:)]; %#ok<AGROW>
    end
end
