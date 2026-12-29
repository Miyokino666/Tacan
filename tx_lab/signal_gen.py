"""Streaming synthetic X-mode test envelope. All times follow the sample counter."""
import numpy as np

FS = 5_000_000
BLOCK = 250_000
DT = BLOCK/FS
SCALE = 16000
WIDTH = 3.5e-6
OFFSETS = np.arange(-44, 46)
CARRIER = np.tile(np.exp(2j*np.pi*np.arange(20)/20), BLOCK//20)
ORIGIN = .001  # keep reference bursts away from 50 ms block boundaries


class Motion:
    def __init__(self, start, stop, seconds, route):
        if not (0 <= start < 360 and 0 <= stop < 360 and .05 <= seconds <= 86400):
            raise ValueError("角度范围 [0,360)，时间范围 0.05 到 86400 秒")
        self.start, self.stop, self.seconds = start, stop, seconds
        d = (stop-start)%360
        self.delta = {"最短": d if d <= 180 else d-360,
                      "顺时针": d, "逆时针": -((start-stop)%360)}[route]

    def at(self, elapsed):
        if np.isscalar(elapsed) and elapsed >= self.seconds:
            return self.stop
        return (self.start+self.delta*np.minimum(elapsed/self.seconds,1))%360


def reference(k):
    # 20 blocks per second. 15 main groups + 120 auxiliary groups.
    base = (k%20)*DT
    ids = np.arange(135)
    times = ORIGIN + ids/135 - base
    mask = (times>=0) & (times<DT)
    times, ids = times[mask], ids[mask]
    main = ids%9 == 0
    ref = np.concatenate([t+np.arange(12 if m else 6)*(30e-6 if m else 24e-6)
                          for t,m in zip(times, main)])
    return ref, times, np.where(main,342e-6,132e-6)


REFS = [reference(k) for k in range(20)]


def pulses(k, rng):
    ref, starts, spans = REFS[k%20]
    # Randomized background pairs. Keep the whole burst and inter-pair guard clear.
    candidates = (np.arange(150)+rng.uniform(.18,.82,150))*(DT/150)
    dist = candidates[:,None]-starts
    allowed = candidates[~np.any((dist>-80e-6) & (dist<spans+70e-6),axis=1)]
    normal = rng.choice(allowed, min(135,len(allowed)), replace=False)
    pairs = np.concatenate((ref,normal))
    return np.concatenate((pairs,pairs+12e-6))+WIDTH/2


def make_block(k, rng, motion, elapsed):
    p = pulses(k,rng)
    radial = motion.at(elapsed+p)+180
    phase = 2*np.pi*(15*((k%20)*DT+p-ORIGIN-132e-6)-radial/360)
    gain = 1 - .21*np.sin(phase) - .21*np.sin(9*phase)
    center = p[:,None]*FS
    index = np.floor(center).astype(np.int64)+OFFSETS
    delta = index-center
    keep = abs(delta)<=2.5*WIDTH*FS
    amp = gain[:,None]*np.exp((-4*np.log(2)/(WIDTH*FS)**2)*delta**2)
    y = np.zeros(BLOCK)
    np.add.at(y,index[keep],amp[keep])
    if not np.isfinite(y).all() or y.max()*SCALE >= 32767:
        raise ValueError("sample overflow")
    return np.rint((y*SCALE*CARRIER).view(np.float64)).astype('<i2').reshape(-1,2)
