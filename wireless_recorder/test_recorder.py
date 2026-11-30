"""Synthetic protocol tests. No physical vehicle data is generated or claimed."""
import json
from pathlib import Path
import random
import struct
import tempfile
import unittest
import zipfile
from recorder_core import *

class RecorderTest(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.base=Path(self.tmp.name)
        self.profiles=self.base/'profiles';self.profile='a'*64
        (self.profiles/self.profile).mkdir(parents=True)
        (self.profiles/self.profile/'profile.json').write_text('{}')
        self.rec=Recorder(self.base/'runs',self.profiles)
        self.seq=0;self.sample_seq=0
        self.send(3,self.profile.encode(),0)

    def tearDown(self):
        self.rec.close();self.tmp.cleanup()

    def send(self,kind,data,now):
        p=packet(kind,self.seq,data);self.seq+=1
        self.rec.feed(p,now)

    def sample(self,ms,mode,run=1,now=None,fault=0):
        self.sample_seq+=1
        vals=[ms,run,self.sample_seq,max(0,ms-10),ms//10,0,
              mode,fault,0,1,100,80,0,1]+[1.,1.,40.,40.,41.,39.,40.,38.,5000.,5000.,1400.,0.]
        self.send(1,SAMPLE.pack(*vals),ms/1000 if now is None else now)

    def image(self,ms,run=1):
        gray=bytes(i%256 for i in range(5640));bits=b'\x55'*2880
        lines=bytes([20]*120+[94]*120+[168]*120)
        data=gray+bits+lines
        for offset in range(0,len(data),192):
            self.send(2,struct.pack('<5I',run,1,ms,len(data),offset)+data[offset:offset+192],ms/1000)

    def test_fragmented_parser_and_resync(self):
        raw=packet(3,1,b'a'*64);bad=bytearray(packet(3,2,b'b'*64));bad[-1]^=3
        stream=b'garbage'+raw+bad+packet(3,3,b'c'*64)
        p=Parser();out=[];rng=random.Random(2)
        while stream:
            n=rng.randrange(1,17);out+=p.feed(stream[:n]);stream=stream[n:]
        self.assertEqual([x[1] for x in out],[b'a'*64,b'c'*64])
        self.assertEqual(p.stats['crc_errors'],1);self.assertEqual(p.stats['packet_gaps'],1)

    def test_run_stop_archive_and_images(self):
        self.sample(20,0,run=0);self.sample(40,1)
        for ms in range(60,1060,20):self.sample(ms,2)
        self.image(1000);self.sample(1060,0)
        for ms in range(1080,3080,20):self.sample(ms,0)
        self.rec.tick(3.2)
        self.assertEqual(len(self.rec.done),1)
        z,s=self.rec.done[0]
        self.assertEqual(s['stop_reason'],'stop_button');self.assertFalse(s['incomplete'])
        self.assertTrue(s['basic_analysis_ready']);self.assertEqual(s['complete_images'],1)
        self.assertEqual(s['max_sample_gap_ms'],20)
        with zipfile.ZipFile(z) as f:
            self.assertTrue(any(n.endswith('telemetry.csv') for n in f.namelist()))
            self.assertTrue(any(n.endswith('_gray.png') for n in f.namelist()))
            self.assertTrue(any(n.endswith('report.html') for n in f.namelist()))
            for info in f.infolist():
                self.assertEqual(info.CRC,zlib.crc32(f.read(info.filename)))
        self.assertFalse(list((self.base/'runs').glob('*进行中')))
        self.sample(3100,1,run=2);self.sample(3120,2,run=2);self.sample(3140,3,run=2)
        self.rec.tick(5.3)
        self.assertEqual(len(self.rec.done),2);self.assertTrue(self.rec.done[1][0].name.startswith('第002次'))

    def test_disconnect_never_success(self):
        self.sample(20,2);self.rec.tick(4)
        self.assertEqual(self.rec.done[0][1]['stop_reason'],'link_lost_or_power_off')
        self.assertTrue(self.rec.done[0][1]['incomplete'])
        self.assertTrue(self.rec.done[0][1]['connected_mid_run'])

    def test_fault_and_reboot(self):
        self.sample(20,1);self.sample(40,2);self.sample(60,4,fault=2)
        self.rec.tick(2.1)
        self.assertEqual(self.rec.done[0][1]['stop_reason'],'fault_LINE')
        self.sample(100,1,run=2);self.sample(120,2,run=2)
        self.sample(10,0,run=0,now=.2)
        self.assertEqual(self.rec.done[1][1]['stop_reason'],'device_restart_or_timer_wrap')

    def test_missing_image_chunks_not_exported(self):
        a=ImageAssembler();data=b'x'*IMAGE_SIZE
        for offset in range(0,len(data),192):
            if offset==192:continue
            result=a.feed(struct.pack('<5I',1,1,20,len(data),offset)+data[offset:offset+192])
            self.assertIsNone(result)
        self.assertEqual(len(a.pending),1)

    def test_crash_recovery(self):
        self.sample(20,1);self.sample(40,2)
        w=self.rec.writer;w.csv_file.close();w.raw.close();w.events.close();self.rec.writer=None
        recovered=recover_interrupted(self.base/'runs')
        self.assertEqual(len(recovered),1)
        summary=json.loads((recovered[0].with_suffix('')/'summary.json').read_text('utf-8'))
        self.assertTrue(summary['incomplete']);self.assertEqual(summary['stop_reason'],'receiver_or_pc_terminated')

    def test_png_pixels(self):
        file=self.base/'test.png';png_gray(file,2,2,b'\0\xff\x10\x20')
        self.assertEqual(file.read_bytes()[:8],b'\x89PNG\r\n\x1a\n')

if __name__=='__main__':unittest.main(verbosity=2)
