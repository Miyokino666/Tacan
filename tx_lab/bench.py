"""Windows libiio 0.x, TX1 only. Default action is offline."""
import ctypes as c
from pathlib import Path
import os
import time
import numpy as np
from signal_gen import BLOCK, FS

P, S, Z = c.c_void_p, c.c_char_p, c.c_size_t
LO = 1_000_000_000
MUTE = -89.75


def library():
    options = [Path(r"D:\Program Files\IIO Oscilloscope\bin\libiio.dll"),
               Path(r"C:\Program Files\IIO Oscilloscope\bin\libiio.dll"),
               Path(r"C:\Program Files\Analog Devices\libiio\libiio.dll")]
    if os.getenv("IIO_DLL"):
        options.insert(0, Path(os.environ["IIO_DLL"]))
    path = next((p for p in options if p.is_file()), None)
    if not path:
        raise RuntimeError("Set IIO_DLL to the full path of libiio.dll (0.x)")
    print("DLL:", path)
    dll = c.CDLL(str(path.resolve()))
    def bind(name, result, *args):
        f = getattr(dll, "iio_"+name)
        f.argtypes, f.restype = args, result
        setattr(dll, name, f)
    bind("create_context_from_uri", P, S)
    bind("context_destroy", None, P)
    bind("context_set_timeout", c.c_int, P, c.c_uint)
    bind("context_find_device", P, P, S)
    bind("device_find_channel", P, P, S, c.c_bool)
    bind("channel_attr_read", c.c_ssize_t, P, S, P, Z)
    bind("channel_attr_write", c.c_ssize_t, P, S, S)
    bind("channel_enable", None, P)
    bind("device_create_buffer", P, P, Z, c.c_bool)
    bind("buffer_start", P, P)
    bind("buffer_step", c.c_ssize_t, P)
    bind("buffer_push", c.c_ssize_t, P)
    bind("buffer_destroy", None, P)
    return dll


def check(value, name):
    if not value:
        raise RuntimeError("Missing "+name)
    return value


def stream(lib, uri, frames=None, stage=lambda _: None, stop=None):
    ctx = check(lib.create_context_from_uri(uri.encode()), "IIO context")
    buf = None
    armed = False
    def channel(dev, name):
        return check(lib.device_find_channel(dev, name.encode(), True), name)
    def read(ch, name):
        s = c.create_string_buffer(256)
        if lib.channel_attr_read(ch, name.encode(), s, len(s)) <= 0:
            raise RuntimeError("Cannot read "+name)
        return float(s.value.split()[0])
    def setval(ch, name, value):
        if lib.channel_attr_write(ch, name.encode(), str(value).encode()) < 0:
            raise RuntimeError("Write failed: "+name)
        actual = read(ch, name)
        if abs(actual-value) > .001 or not np.isfinite(actual):
            raise RuntimeError(f"{name}: expected {value}, got {actual}")
    try:
        if lib.context_set_timeout(ctx, 3000) < 0:
            raise RuntimeError("timeout setup failed")
        stage("读取板卡参数")
        phy = check(lib.context_find_device(ctx,b"ad9361-phy"), "PHY")
        dac = check(lib.context_find_device(ctx,b"cf-ad9361-dds-core-lpc"), "DAC")
        lo = channel(phy, "altvoltage1")
        tx = [channel(phy, f"voltage{i}") for i in range(2)]
        iq = [channel(dac, f"voltage{i}") for i in range(2)]
        tones = [channel(dac, f"altvoltage{i}") for i in range(8)]
        info = (read(lo,"frequency"), read(tx[0],"sampling_frequency"), read(iq[0],"sampling_frequency"))
        if frames is None:
            return info
        if stop is not None and stop.is_set():
            return
        stage("配置发送板")
        armed = True
        for ch in tx:
            setval(ch, "hardwaregain", MUTE)
        for ch in tones:
            setval(ch,"scale",0)
        setval(tones[0],"raw",0)
        setval(tx[0],"sampling_frequency",FS)
        setval(tx[0],"rf_bandwidth",3_000_000)
        setval(lo,"frequency",LO)
        if read(iq[0],"sampling_frequency") != FS:
            raise RuntimeError("TX DMA must be 5000000. Disable FPGA interpolation.")
        for ch in iq:
            lib.channel_enable(ch)
        buf = check(lib.device_create_buffer(dac,BLOCK,False), "noncyclic buffer")
        if lib.buffer_step(buf) != 4:
            raise RuntimeError("Expected 16-bit I + 16-bit Q")
        silence = np.zeros((BLOCK,2), dtype="<i2")
        def push(data):
            dest = check(lib.buffer_start(buf),"buffer address")
            c.memmove(dest, data.ctypes.data, data.nbytes)
            n = lib.buffer_push(buf)
            if n != data.nbytes:
                raise RuntimeError(f"Short push: {n}/{data.nbytes}")
        push(silence)
        if stop is not None and stop.is_set():
            return
        setval(tx[0],"hardwaregain",-60)
        for data in frames:
            if data.shape != (BLOCK,2) or data.dtype != np.dtype('<i2') or not data.flags.c_contiguous:
                raise ValueError("invalid IQ block")
            push(data)
        for _ in range(5):
            push(silence)
        time.sleep(.25)
    finally:
        failures = []
        if armed:
            for ch in tx:
                try:
                    setval(ch,"hardwaregain",MUTE)
                except Exception as exc:
                    failures.append(str(exc))
        if buf:
            lib.buffer_destroy(buf)
        lib.context_destroy(ctx)
        if failures:
            raise RuntimeError("Could not confirm TX attenuation. Power off TX: "+str(failures))
