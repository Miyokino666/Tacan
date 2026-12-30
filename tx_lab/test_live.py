"""Offline tests. No board, disk capture or RF output."""
import queue
import threading
import time
import unittest
from unittest.mock import Mock, patch
import ctypes as c
import bench
import numpy as np
from live import frames
from signal_gen import BLOCK, FS, DT, Motion, SCALE, REFS, ORIGIN, pulses, make_block


class TestLive(unittest.TestCase):
    def test_iio_stream(self):
        lib=Mock()
        lib.context_set_timeout.return_value=0
        lib.device_find_channel.side_effect=lambda dev,name,out: name
        lib.buffer_step.return_value=4
        buf=c.create_string_buffer(BLOCK*4)
        lib.buffer_start.return_value=c.addressof(buf)
        attrs={(b'voltage0',b'rf_port_select'):b'A', (b'voltage0',b'hardwaregain'):b'-60 dB'}
        def write(ch,name,value):
            attrs[ch,name]=value
            return len(value)
        def read(ch,name,dest,n):
            dest.value=attrs.get((ch,name),b'5000000')
            return len(dest.value)
        lib.channel_attr_write.side_effect=write
        lib.channel_attr_read.side_effect=read
        info=bench.stream(lib,"fake")
        lib.channel_attr_write.assert_not_called()
        sample=make_block(0,np.random.default_rng(1),Motion(0,0,1,'最短'),0)
        lib.buffer_push.return_value=BLOCK*4
        with patch('bench.time.sleep'):
            bench.stream(lib,"fake",iter([sample]),expected=info)
        self.assertEqual(lib.buffer_push.call_count,7)
        self.assertFalse(any(buf.raw))
        lib.buffer_push.return_value=-1
        with self.assertRaisesRegex(RuntimeError,"Short push"):
            bench.stream(lib,"fake",iter([sample]),expected=info)
        self.assertEqual(lib.buffer_destroy.call_count,2)
        attrs[b'voltage0',b'hardwaregain']=b'-70 dB'
        with self.assertRaisesRegex(RuntimeError,'参数变化'):
            bench.stream(lib,"fake",iter([sample]),expected=info)
        for key,value,reason in [(b'sampling_frequency',b'16000000','DMA'),(b'rf_port_select',b'B','Port')]:
            attrs[b'voltage0',key]=value
            fresh=bench.stream(lib,"fake")
            with self.assertRaisesRegex(RuntimeError,reason):
                bench.stream(lib,"fake",iter([sample]),expected=fresh)
            attrs.pop((b'voltage0',key))
        self.assertEqual(lib.device_create_buffer.call_count,2)
        lib.channel_attr_write.assert_not_called()

    def test_routes(self):
        self.assertEqual(Motion(350,10,2,'最短').at(1),0)
        self.assertEqual(Motion(350,10,2,'逆时针').at(1),180)
        self.assertEqual(Motion(10,350,2,'顺时针').at(1),180)
        self.assertEqual(Motion(10,350,2,'最短').at(8),350)
        self.assertEqual(Motion(50,50,2,'逆时针').at(.5),50)

    def test_commands(self):
        cmd,evt=queue.Queue(),queue.Queue()
        stop=threading.Event()
        g=frames(Motion(0,100,1,'最短'),cmd,evt,stop)
        next(g)
        cmd.put(('retarget',(0,15,.1,'最短')))
        for expected in [5,10,15,15]:
            next(g)
            self.assertAlmostEqual(evt.get_nowait()[1][0],expected)
        cmd.put(('restart',(90,110,.1,'最短')))
        next(g)
        evt.get_nowait()
        cmd.put(('hold',None))
        for _ in range(3):
            next(g)
            self.assertAlmostEqual(evt.get_nowait()[1][0],100)
        stop.set()
        self.assertRaises(StopIteration,next,g)

    def test_continuous(self):
        self.assertEqual(sum(len(x[0]) for x in REFS),15*12+120*6)
        rng=np.random.default_rng(3)
        for k in range(400):
            p=np.sort(pulses(k,rng))
            self.assertGreater(p[0]*FS,45)
            self.assertLess(p[-1]*FS,BLOCK-46)
            np.testing.assert_allclose(np.diff(p)[::2],12e-6,atol=1e-12)

    def test_decode_iq(self):
        start=time.perf_counter()
        rng=np.random.default_rng(5)
        for a in (0,115,150,359):
            mag,times=[],[]
            for k in range(20):
                iq=make_block(k,rng,Motion(a,a,1,'最短'),0)
                self.assertEqual(iq.shape,(BLOCK,2))
                self.assertEqual(iq.dtype,np.dtype('<i2'))
                y=np.hypot(*iq.astype(float).T)/SCALE
                idx=np.flatnonzero((y[1:-1]>y[:-2]) & (y[1:-1]>=y[2:]) & (y[1:-1]>.4))+1
                times.extend(k*DT+idx/FS-ORIGIN-.000132)
                mag.extend(y[idx])
            x=2*np.pi*15*np.array(times)
            mat=np.column_stack([np.ones_like(x),np.sin(x),np.cos(x),np.sin(9*x),np.cos(9*x)])
            _,s,c,s9,c9=np.linalg.lstsq(mat,mag,rcond=None)[0]
            for u,v,n in [(s,c,1),(s9,c9,9)]:
                error=(np.degrees(np.arctan2(-v,u))-a*n+180)%360-180
                self.assertLess(abs(error),.1)
                self.assertAlmostEqual(np.hypot(u,v),.21,places=3)
        print(f"Generated and decoded 4 s in {time.perf_counter()-start:.3f} s")


if __name__=='__main__':
    unittest.main()
