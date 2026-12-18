"""Run the real firmware with an isolated clock, NUS, IMU, ADC, PWM and flash."""

import asyncio
import binascii
import contextlib
import csv
import io
import os
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest.mock import AsyncMock, patch

os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import ota_upload as ota
import telemetry_receiver as console
from PyQt6.QtWidgets import QApplication, QMainWindow
from telemetry_gui import BLEReceiver, TelemetryDashboard
from telemetry_gui.widgets.virtual import VirtualPanel
from virtual_proxi import Robot, build


def setUpModule():
    global binary, app
    tmp = tempfile.TemporaryDirectory()
    unittest.addModuleCleanup(tmp.cleanup)
    binary = build(tmp.name, sanitize=True)
    app = QApplication.instance() or QApplication([])


class DanceTests(unittest.TestCase):
    def setUp(self):
        self.bot = b = Robot(binary)
        self.addCleanup(b.close)
        b.attach()
        b.step(900)

    def info(self):
        packet = self.bot.nus("DANCE?")[0]
        self.assertTrue(packet.startswith(b"DANCE:"))
        return tuple(map(int, packet[6:].split(b",")))

    def tap(self):
        b = self.bot
        b.hid(buttons=0x800)
        b.step(50)
        b.hid()
        b.step(50)

    def start(self):
        self.tap()
        self.tap()
        self.assertEqual(self.info()[1], 1)

    def test_dashboard_arm_expiry_replay_and_stops(self):
        b=self.bot
        def ask(index=3):
            reply=b.nus(f"DANCE:ARM{index}")[0].decode().strip()
            self.assertTrue(reply.startswith(f"DARM:{index},"),reply)
            return "DANCE:GO"+reply.split(",")[-1]
        b.nus("DANCE:F1")
        for cmd in ("DANCE:ARM4","DANCE:ARM30","DANCE:GO0000","DANCE:ARM","DANCE:START"):
            self.assertNotEqual(b.nus(cmd)[0].split(b",")[1],b"1")
        cmd=ask()
        b.step(920)
        self.assertNotEqual(b.nus(cmd)[0].split(b",")[1],b"1")
        cmd=ask()
        b.nus("DANCE:STOP")
        self.assertNotEqual(b.nus(cmd)[0].split(b",")[1],b"1")
        cmd=ask()
        b.nus("DANCE:R1")
        self.assertNotEqual(b.nus(cmd)[0].split(b",")[1],b"1")
        cmd=ask(4)
        b.command("fault 6")
        b.step(230)
        self.assertNotEqual(b.nus(cmd)[0].split(b",")[1],b"1")
        b.command("fault 0")
        b.step(900)
        b.nus("DANCE:F1")
        cmd=ask()
        self.assertEqual(b.nus(cmd)[0].split(b",")[1],b"1")
        for _ in range(34):
            b.nus("DANCE:K")
            b.step(150)
        self.assertNotEqual(b.state["pwm"],[0,0])
        b.step(770)
        self.assertEqual(self.info()[1],11)
        self.assertEqual(b.state["pwm"],[0,0])
        b.hid()
        b.step(500)
        self.assertNotEqual(b.nus(cmd)[0].split(b",")[1],b"1")
        b.nus("DANCE:0")
        cmd=ask(0)
        b.nus(cmd)
        b.step(685)  # 600 ms beat plus the 50 ms scheduler and driver latency
        self.assertNotEqual(b.state["pwm"],[0,0])
        b.step(200)
        self.assertEqual(b.state["pwm"],[0,0])
        self.assertEqual(self.info()[1],11)

    def test_all_live_starts_can_be_interrupted(self):
        for index,code in enumerate(("0","1","2","F1","R1","H1030")):
            with self.subTest(code=code), Robot(binary) as b:
                b.attach()
                b.step(900)
                b.nus("DANCE:"+code)
                ticket=b.nus(f"DANCE:ARM{index}")[0].decode().strip().split(",")[-1]
                started=b.nus("DANCE:GO"+ticket)[0].split(b",")
                self.assertEqual(int(started[1]),1)
                for _ in range(45):
                    b.nus("DANCE:K")
                    b.step(150)
                    if any(b.state["pwm"]):break
                self.assertTrue(any(b.state["pwm"]))
                b.hid(buttons=0x800)
                b.step(50)
                self.assertEqual(b.state["pwm"],[0,0])
                self.assertEqual(int(b.nus("DANCE?")[0].split(b",")[1]),3)

    def test_floor_protocol_and_local_authority(self):
        import dance_sync as sync
        b = self.bot
        for cmd in ("F", "F2", "R11", "H0360", "H101", "H0+12", "H1999", "H1000extra"):
            self.assertEqual(sync.message(b.nus("DANCE:" + cmd)[0].decode())[3], 0)
        self.assertEqual(sync.command(5, True, 5), "DANCE:H1005")
        self.assertEqual(sync.command(3, False, 5), "DANCE:F0")
        self.assertRaises(ValueError, sync.command, 5, True, 360)
        self.assertIsNone(sync.message("DANCE:5,1,123,1,44,720"))
        self.assertIsNone(sync.message("DANCE:4,1,40000,1,44,0"))
        self.assertIsNone(sync.message("DANCE:3,1,40,1,44,3"))
        self.assertEqual(sync.elapsed_ms(900, 2**32-140),40)
        self.assertEqual(sync.delta(350,10),-20)
        self.assertEqual(sync.delta(10,350),20)
        b.nus("DANCE:H1015")
        self.tap()
        self.tap()
        self.assertEqual(self.info()[1],11)
        for _ in range(10):
            b.nus("DANCE:K")
            b.step(130)
            self.assertEqual(b.state["pwm"],[0,0])
        b.nus("DANCE:H1015")
        b.nus("DANCE:K")
        self.start()
        self.assertEqual(self.info()[-1],31)
        b.step(600)
        self.assertEqual(self.info()[1],11)
        self.assertEqual(b.state["pwm"],[0,0])

    def test_clock_latency_rejection(self):
        from dance_sync import Clock
        c=Clock()
        c.update(100,10.09,10.11)
        c.update(215,10.19,10.24)
        c.update(500,10.49,10.51)
        c.update(750,10.54,10.99)
        self.assertAlmostEqual(c.read(11),1000,delta=2)

    def test_full_floor_shows_with_and_without_quiet_profile(self):
        import dance_sync as sync
        from telemetry_gui.ble_bridge import parse_telemetry
        b=self.bot
        for mode,expected in (("F1",6),("R1",4),("F0",6),("R0",4)):
            b.nus("DANCE:"+mode)
            b.nus("DANCE:K")
            self.start()
            index,state,ms,ok,origin,config=self.info()
            self.assertEqual(config,int(mode[-1]))
            take=sync.Take(index,origin,config,True)
            steps=[]
            prev=0
            turns=set()
            sounding=set()
            for i in range(800):
                b.nus("DANCE:K")
                for p in b.step(100):
                    if p[0]==171:
                        t=parse_telemetry(p)
                        take.append(t, sync.elapsed_ms(t["timestamp_ms"],origin)+8)
                walk,turn=b.state["pwm"]
                self.assertFalse(walk and turn)
                if walk and not prev:steps.append(walk)
                prev=walk
                turns.add(turn)
                if b.state["speaker"]:
                    self.assertGreaterEqual(b.state["ms"]-origin,1000)
                    sounding.add(b.state["speaker"])
                if self.info()[1]!=1:break
            self.assertGreater(len(sounding),6)
            self.assertEqual(b.state["speaker"],0)
            self.assertEqual(self.info()[1],2)
            self.assertEqual(b.state["pwm"],[0,0])
            self.assertLess(abs(b.state['angle']),3)
            self.assertEqual(b.state["collisions"],0)
            self.assertEqual(max(map(abs,turns)),68 if config else 84)
            power=68 if config else 88
            self.assertEqual(steps,[power,-power]*expected)
            self.assertTrue(take.errors)
            self.assertLess(max(take.errors.values()),5)
            self.assertAlmostEqual(take.rows[-1]["ms"],sync.DURATIONS[index-3],delta=150)
            with tempfile.TemporaryDirectory() as dest:
                path,summary=take.save("Ende",dest)
                self.assertIn('8 ms',summary)
                with path.open(encoding="utf-8-sig") as file:
                    rows=list(csv.DictReader(file,delimiter=';'))
                self.assertEqual(len(rows),len(take.rows))
                self.assertEqual(rows[-1]['quelle'],"Simulation")
            b.step(800)

    def test_floor_response_first_turn_and_return(self):
        # The first floor measurement moved ~21 degrees after 400 ms.
        for mode in ("F1","R1"):
            with Robot(binary) as b:
                b.attach()
                b.step(900)
                b.command("response 230 110")
                b.command("drive_tau 100")
                b.nus("DANCE:"+mode)
                ticket=b.nus("DANCE:ARM"+("3" if mode=="F1" else "4"))[0].decode().strip().split(",")[-1]
                started=b.nus("DANCE:GO"+ticket)[0].split(b",")
                self.assertEqual(int(started[1]),1)
                first=[]
                for i in range(1520):
                    if not i%3:
                        state=int(b.nus("DANCE:K")[0].split(b",")[1])
                        if state!=1:break
                    b.step(50)
                    if mode=="F1" and 5000<=(i+1)*50<5600 and b.state["turn"]:
                        first.append(i)
                self.assertEqual(state,2)
                if mode=="F1":self.assertIn(len(first),[3,4])
                self.assertLess(abs(b.state["angle"]),3)
                self.assertEqual(b.state["pwm"],[0,0])

    def test_heading_command_absolute_wrap_and_coast(self):
        from dance_sync import delta
        b=self.bot
        for target in (350,12,30,1,180):
            b.nus(f"DANCE:H1{target:03}")
            b.nus("DANCE:K")
            self.start()
            for i in range(180):
                b.nus("DANCE:K")
                b.step(100)
                self.assertEqual(b.state["pwm"][0],0)
                if self.info()[1]!=1:break
            self.assertEqual(self.info()[1],2)
            self.assertLess(abs(delta(target,b.state["angle"])),4)
            self.assertEqual(b.state["pwm"],[0,0])
            b.step(750)

    def test_floor_music_duration_volume_and_cancellation(self):
        from proxi_sounds import notes
        for event, ticks in ((176,14630),(177,6500)):
            tone=notes(event,100)
            self.assertEqual(len(tone),ticks)
            self.assertGreater(len(set(tone[:,0])),10)
            self.assertLessEqual(max(tone[:,1]),500)
            self.assertFalse(notes(event,0).any())
        b=self.bot
        b.nus("DANCE:F1")
        b.nus("DANCE:K")
        self.start()
        for i in range(12):
            b.nus("DANCE:K")
            b.step(100)
        sounding=False
        for _ in range(23):
            b.step(20)
            sounding |= b.state["speaker"]>0
        self.assertTrue(sounding)
        b.nus("DANCE:STOP")
        b.step(30)
        self.assertEqual(b.state["speaker"],0)

    def test_foot_strike_cuts_pulse_but_persistent_shock_stops(self):
        for fault,duration,stop in [(10,50,False),(10,240,True),(11,70,True)]:
            with self.subTest(fault=fault,duration=duration), Robot(binary) as b:
                b.attach()
                b.step(900)
                b.nus("DANCE:F1")
                ticket=b.nus("DANCE:ARM3")[0].decode().strip().split(",")[-1]
                b.nus("DANCE:GO"+ticket)
                for _ in range(88):
                    b.nus("DANCE:K")
                    b.step(150)
                self.assertEqual(b.state["pwm"],[68,0])
                b.command(f"fault {fault}")
                b.step(duration)
                b.command("fault 0")
                b.step(100)
                self.assertEqual(b.state["pwm"],[0,0])
                self.assertEqual(int(b.nus("DANCE?")[0].split(b",")[1]),14 if stop else 1)
                b.nus("DANCE:STOP")

    def test_synchronised_turn_stops(self):
        for fault in ("fault 1","fault 6","pause_sensor 1","link 0","stop","silence"):
            with self.subTest(fault=fault), Robot(binary) as b:
                b.attach()
                b.step(900)
                b.nus("DANCE:H1090")
                for _ in range(2):
                    b.nus("DANCE:K")
                    b.hid(buttons=0x800)
                    b.step(50)
                    b.hid()
                    b.step(50)
                for _ in range(12):
                    b.nus("DANCE:K")
                    b.step(100)
                self.assertTrue(b.state['turn'])
                if fault=="stop":b.nus("DANCE:STOP")
                elif fault!="silence":b.command(fault)
                for _ in range(18):
                    if fault not in ("silence","link 0"):b.nus("DANCE:K")
                    b.step(100)
                self.assertEqual(b.state["pwm"], [0,0])
                if fault=="fault 1":
                    self.assertEqual(int(b.nus("DANCE?")[0].split(b',')[1]),13)
                b.step(1000)
                self.assertEqual(b.state["pwm"], [0,0])

    def test_selection_and_unconfirmed_commands_never_start(self):
        b=self.bot
        self.assertEqual(self.info(),(0,0,0,1))
        for expected in [1,2,0]:
            b.hid(share=True)
            b.hid(share=True)
            b.hid()
            self.assertEqual(self.info()[0],expected)
        for cmd in ("DANCE:START","DANCE:3","DANCE:00","DANCE:-1","DANCE:0junk"):
            self.assertTrue(b.nus(cmd)[0].endswith(b",0\r\n"))
        for _ in range(5):
            b.hid(buttons=0x800)
            b.step(180)
        b.hid()
        self.tap()
        self.assertNotEqual(self.info()[1],1)
        b.step(700)
        self.start()
        self.assertTrue(b.nus("DANCE:2")[0].endswith(b",0\r\n"))
        b.hid(share=True)
        b.hid()
        self.assertEqual(self.info()[:2],(0,1))
        b.step(560)
        self.assertNotEqual(b.state["pwm"], [0,0])
        b.nus("DANCE:STOP")
        self.assertEqual(b.state["pwm"], [0,0])
        self.assertEqual(self.info()[1],3)
        b.step(6000)
        self.assertEqual(b.state["pwm"], [0,0])

    def test_complete_scores_and_muted_audio(self):
        from proxi_sounds import scores, library, dance_audio, RATE
        import numpy as np
        b=self.bot
        for index,score in enumerate(scores()):
            b.nus(f"DANCE:{index}")
            self.start()
            seen=set()
            advances=[]
            moving=False
            leds=set()
            sounding=False
            for _ in range(score.duration//50+2):
                b.step(50)
                sounding |= bool(b.state["speaker"])
                leds.add(b.state["leds"])
                walk,turn=b.state["pwm"]
                self.assertIn(walk, (-88,0,88))
                self.assertFalse(walk and turn)
                if walk and not moving:
                    advances.append(walk)
                moving = bool(walk)
                seen.add(turn)
            self.assertEqual(advances, [] if index == 0 else [88,-88,88,-88])
            self.assertEqual(seen,{-92,-84,0,84,92})
            self.assertGreater(score.duration, 18000)
            self.assertTrue(sounding)
            expected={library().dance_lights(v.icon,half) for v in score.beat[:score.count] for half in [0,1]}
            self.assertTrue(expected.issubset(leds))
            self.assertEqual(self.info()[:2],(index,2))
            self.assertEqual(b.state["pwm"],[0,0])
            self.assertEqual(b.state["speaker"],0)
            pcm=dance_audio(index)
            self.assertEqual(len(pcm),score.duration*RATE//1000)
            self.assertGreater(np.max(np.abs(pcm)),2000)
            self.assertFalse(dance_audio(index,0).any())
            self.assertEqual(sum(v.pulse for v in score.beat[:score.count] if not (v.forward or v.backward)),0)
            for beat in score.beat[:score.count]:
                self.assertLessEqual(beat.ms,score.period-150)
                if beat.pulse:
                    self.assertLess(beat.phrase,0x1000)
            for beat in score.beat[:score.count]:
                cells=[library().dance_lights(beat.icon,i) for i in [0,1]]
                self.assertTrue(all(0<n<(1<<25) for n in cells))
                self.assertNotEqual(*cells)
        b.nus("VOL=0")
        self.start()
        for _ in range(22):
            b.step(50)
            self.assertEqual(b.state["speaker"],0)
        self.tap()
        self.assertEqual(self.info()[1],3)

    def test_sample_sync_and_paired_steps(self):
        from proxi_sounds import scores, dance_audio, notes, RATE
        import numpy as np
        for index,s in enumerate(scores()):
            dry=dance_audio(index,motors=False)
            wet=dance_audio(index)
            self.assertLess(np.max(np.abs(wet)),32767)
            stride=s.period*RATE//1000
            for i,beat in enumerate(s.beat[:s.count]):
                sl=slice(i*stride,(i+1)*stride)
                if beat.pulse:
                    self.assertTrue(np.any(dry[sl]!=wet[sl]))
                if i == 0:
                    np.testing.assert_array_equal(dry[sl],wet[sl])
                if beat.forward:
                    self.assertFalse(s.beat[i+1].pulse)
                    self.assertTrue(s.beat[i+2].backward)
                if beat.backward:
                    self.assertGreaterEqual(i,2)
                    self.assertTrue(s.beat[i-2].forward)
                if beat.forward or beat.backward:
                    freq=notes(32+index*48+i)[:,0]
                    self.assertIn(853 if beat.forward else 526, freq)
                    self.assertEqual(beat.arrow,"↑" if beat.forward else "↓")

    def test_motor_breaks_and_recorded_overtones(self):
        from proxi_sounds import motor_hit, notes, dance_audio
        import numpy as np
        for name in ("left","right","forward","reverse","run","spin"):
            hit = motor_hit(name)
            self.assertGreater(len(hit), 48000 if name in ("run","spin") else 10000)
            self.assertGreater(np.max(abs(hit)), 8000)
        self.assertIn(448, notes(33)[:,0])
        self.assertIn(907, notes(32+48+5)[:,0])
        for beat in range(20,24):
            self.assertIn(818 if beat%2 else 783,notes(32+48+beat)[:,0])
        dry=dance_audio(1,motors=False)
        wet=dance_audio(1)
        self.assertGreater(np.max(abs((wet-dry)[480000:550000])),1000)

    def test_stop_during_backstep(self):
        b=self.bot
        b.nus("DANCE:1")
        self.start()
        b.step(4000)
        self.assertEqual(b.state["pwm"],[-88,0])
        b.stop()
        self.assertEqual(b.state["pwm"],[0,0])
        b.step(1000)
        self.assertNotEqual(self.info()[1],1)

    def test_interrupts_and_no_automatic_resume(self):
        b=self.bot
        for reason in ("menu","stick","lateral","trigger","pad","dpad","B","bumpers","sticks","dashboard","near","ir","imu"):
            with self.subTest(reason=reason):
                b.hid()
                b.step(500)
                self.start()
                b.step(560)
                self.assertTrue(b.state["pwm"][1])
                if reason=="menu": b.hid(buttons=0x800)
                if reason=="stick": b.hid(walk=80)
                if reason=="lateral": b.hid(lateral=80)
                if reason=="trigger": b.hid(turn=-90)
                if reason=="dpad": b.hid(dpad=1)
                if reason=="pad": b.command("pad 0")
                if reason=="dashboard": b.command("link 0")
                if reason=="B": b.stop()
                if reason=="bumpers": b.hid(buttons=0xc0)
                if reason=="sticks": b.hid(buttons=0x6000)
                if reason=="near": b.command("fault 6")
                if reason=="ir": b.command("pause_ir 1")
                if reason=="imu": b.command("pause_sensor 1")
                b.step(360 if reason in ("ir","imu","near") else 30)
                self.assertEqual(b.state["pwm"],[0,0])
                self.assertEqual(b.state["nav"],0)
                if reason=="dashboard": b.command("link 1")
                self.assertNotEqual(self.info()[1],1)
                if reason=="pad": b.attach()
                if reason=="near": b.command("fault 0")
                if reason=="ir": b.command("pause_ir 0")
                if reason=="imu": b.command("pause_sensor 0")
                b.hid()
                b.step(1200)
                self.assertEqual(b.state["pwm"],[0,0])

    def test_forward_clearance_and_timeout(self):
        b=self.bot
        b.nus("DANCE:1")
        b.command("echo 17000 17000")
        b.step(1000)
        self.tap(); self.tap()
        self.assertEqual(self.info()[1],8)
        self.assertEqual(b.state["pwm"],[0,0])
        b.command("echo 1000 1000")
        b.step(1200)
        self.start()
        b.step(3010)
        self.assertEqual(b.state["pwm"],[88,0])
        b.command("echo 17000 17000")
        b.step(130)
        self.assertEqual(self.info()[1],8)
        self.assertEqual(b.state["pwm"],[0,0])
        b.step(1800)
        self.assertEqual(b.state["pwm"],[0,0])

    def test_guards_and_keyboard_stop(self):
        b=self.bot
        b.command("fault 6")
        b.step(300)
        self.tap(); self.tap()
        self.assertEqual(self.info()[1],4)
        b.command("fault 0"); b.step(1500)
        for _ in range(2):
            b.command("key 0 1"); b.step(100); b.command("key 0 0"); b.step(100)
        b.command("kb 0")
        b.hid()
        self.start()
        self.assertIn(b"IRERR:BUSY\r\n",b.nus("IRMODE:3"))
        self.assertIn(b"CAL:BUSY\r\n",b.nus("CALSAFE"))
        self.assertIn(b"FFT:BUSY\r\n",b.nus("FFT:10:060:0023"))
        self.assertIn(b"MAG:BUSY\r\n",b.nus("MTRAIN"))
        self.assertIn(b"BENCH:BUSY\r\n",b.nus("BENCH:FFT:10:060:0023"))
        self.assertIn(b"SFX:BUSY\r\n",b.nus("SFX:1"))
        b.step(560)
        b.command("kb 41")
        self.assertEqual(self.info()[1],3)
        self.assertEqual(b.state["pwm"],[0,0])
        b.command("kb 0"); b.hid()
        b.nus("FFT:00:060:0023")
        self.tap(); self.tap()
        self.assertNotEqual(self.info()[1],1)
        b.nus("FFTX")
        b.start();b.step(100)
        self.tap();self.tap()
        self.assertNotEqual(self.info()[1],1)
        b.stop()


class XboxBumpers(unittest.TestCase):
    # Xbox report byte 13, before HID button remapping.
    LB = 0x40
    RB = 0x80

    def robot(self):
        bot = Robot(binary)
        self.addCleanup(bot.close)
        bot.attach()
        bot.step(900)
        return bot

    def stopped(self, bot):
        self.assertEqual(bot.state["pwm"], [0, 0])
        self.assertEqual(bot.state["queue"], 0)

    def test_horizontal_sticks_and_diagonal_drive(self):
        for axis in ("lateral", "right_x"):
            for sign in (-1, 1):
                with self.subTest(axis=axis, sign=sign):
                    bot = self.robot()
                    bot.hid(**{axis: sign * 9})
                    bot.step(110)
                    self.stopped(bot)
                    bot.hid(**{axis: sign * 85})
                    bot.step(175)
                    self.assertGreater(sign * bot.state["turn"], 0)
                    self.assertEqual(bot.state["walk"], 0)
                    bot.hid()
                    bot.step(50)
                    self.stopped(bot)
                    vertical = "walk" if axis == "lateral" else "right_y"
                    bot.hid(**{axis: 70, vertical: sign * 70})
                    bot.step(150)
                    self.assertGreater(bot.state["turn"], 0)
                    self.assertGreater(sign * bot.state["walk"], 0)
                    bot.hid(buttons=0xc0, **{axis: 70})
                    self.stopped(bot)
                    bot.hid(**{axis: 70})
                    bot.step(100)
                    self.stopped(bot)
                    self.assertFalse(bot.state["enabled"])
                    bot.hid()
                    self.assertTrue(bot.state["enabled"])
                    bot.close()

    def test_horizontal_takeover_and_trigger_priority(self):
        bot = self.robot()
        bot.start()
        bot.step(1450)
        self.assertTrue(bot.state["walk"])
        bot.hid(right_x=-80)
        bot.step(110)
        self.assertEqual(bot.state["nav"], 0)
        self.assertLess(bot.state["turn"], 0)
        bot.hid(walk=80, right_x=-80, turn=90)
        bot.step(140)
        self.assertGreater(bot.state["turn"], 0)
        self.assertGreater(bot.state["walk"], 0)
        bot.hid(lateral=80, right_x=-90)
        bot.step(140)
        self.assertGreater(bot.state["turn"], 0)
        bot.hid()
        bot.step(100)
        self.stopped(bot)
        bot.hid(buttons=self.LB)
        bot.step(500)
        bot.hid(buttons=self.LB, right_x=80)
        bot.step(50)
        self.stopped(bot)
        self.assertEqual(bot.state["nav"], 0)

    def test_turn_speed_braking_and_load(self):
        # Gain, coast, drive time constant, minimum effective PWM, deadline.
        for gain, coast, tau, threshold, deadline in (
            (100, 200, 600, 0, 4500),
            (150, 350, 600, 0, 4000),
            (230, 110, 100, 0, 3500),
            (100, 200, 600, 70, 7000),
        ):
            for button, sign in ((self.LB, 1), (self.RB, -1)):
                with self.subTest(gain=gain, load=threshold, button=button):
                    bot = self.robot()
                    bot.command(f"response {gain} {coast}")
                    bot.command(f"drive_tau {tau}")
                    bot.command(f"turn_threshold {threshold}")
                    bot.hid(buttons=button)
                    bot.step(50)
                    bot.hid()
                    peak = 0
                    for _ in range(deadline // 50 - 1):
                        bot.step(50)
                        self.assertFalse(bot.state["walk"])
                        peak = max(peak, abs(bot.state["turn"]))
                        self.assertLess(sign * bot.state["angle"], 94)
                        if bot.state["nav"] == 0:
                            break
                    self.assertGreaterEqual(peak, 90)
                    self.assertEqual(bot.state["nav"], 0)
                    self.stopped(bot)
                    bot.step(700)
                    self.assertAlmostEqual(sign * bot.state["angle"], 90, delta=3)
                    bot.close()

    def test_turn_rechecks_one_bad_sample_but_never_restarts_a_walk(self):
        for fault, symbol in ((2, "I"), (4, "M")):
            with self.subTest(fault=fault):
                bot = self.robot()
                bot.hid(buttons=self.RB)
                bot.step(850)
                self.assertTrue(bot.state["turn"])
                bot.command(f"fault {fault}")
                bot.step(50)
                self.stopped(bot)
                bot.command("fault 0")
                bot.step(5000)
                self.assertEqual(bot.state["walk"], 80)
                self.assertAlmostEqual(bot.state["angle"], -90, delta=6)
                bot.command(f"fault {fault}")
                bot.step(100)
                self.stopped(bot)
                self.assertEqual(bot.state["stop_icon"], symbol)
                bot.command("fault 0")
                bot.step(1200)
                self.stopped(bot)
                self.assertEqual(bot.state["nav"], 8)
                bot.close()

    def test_held_turn_with_reflection_and_range_change(self):
        from ir_fit import device_fit
        from telemetry_gui.widgets.ir_points import point_row

        rows = [point_row(cm, 3, [(n+1, side, 1, 3600, 6, 400, 6, 5, mv, 0)
                                 for side in ("L", "R")])
                for n, (cm, mv) in enumerate(((10, 2900), (20, 750), (25, 390),
                                             (30, 250), (40, 115), (50, 65)))]
        fit = device_fit(rows)
        for button in (self.LB, self.RB):
            with self.subTest(button=button):
                bot = self.robot()
                self.assertTrue(fit.confirms(bot.nus(fit.test_command)[0].decode()))
                bot.command("echo 250000 250000")
                bot.step(1200)
                bot.hid(buttons=button)
                bot.step(5000)
                self.assertEqual(bot.state["walk"], 68)
                bot.command("echo 65000 65000")
                bot.step(1500)
                self.assertEqual(bot.state["walk"], 80)
                bot.command("echo 250000 65000")
                bot.step(120)
                self.assertEqual(bot.state["walk"], 68)
                bot.command("echo 250000 2900000")
                bot.step(120)
                self.stopped(bot)
                self.assertEqual(bot.state["fast"][1], 100)
                self.assertEqual(bot.state["stop_icon"], "!")
                bot.command("echo 65000 65000")
                bot.step(1500)
                self.stopped(bot)
                bot.close()

    def test_tap_both_directions_across_north(self):
        from telemetry_gui.ble_bridge import parse_telemetry

        for button, sign in ((self.LB, 1), (self.RB, -1)):
            with self.subTest(button=button):
                bot = self.robot()
                bot.command(f"disturb {-sign * 30}")
                bot.step(3200)
                start = bot.state["angle"]
                heading = bot.state["heading"]
                bot.hid(buttons=button)
                bot.step(65)
                self.stopped(bot)
                bot.hid()  # A release before motion still requests the turn.
                frames = bot.step(350)
                self.assertEqual(bot.state["nav"], 2)
                targets = [parse_telemetry(p)["target_heading"] for p in frames if p[0] == 171]
                self.assertAlmostEqual(targets[-1], (heading + sign * 90) % 360, delta=.2)
                bot.step(15000)
                self.assertEqual(bot.state["nav"], 0)
                self.stopped(bot)
                self.assertAlmostEqual(bot.state["angle"] - start, sign * 90, delta=6)
                self.assertEqual((bot.state["x"], bot.state["y"]), (0, 0))

    def test_hold_once_and_release_even_without_repeat_reports(self):
        for button, sign in ((self.LB, 1), (self.RB, -1)):
            with self.subTest(button=button):
                bot = self.robot()
                bot.hid(buttons=button)
                states = set()
                for i in range(310):
                    if i % 7 == 0:
                        bot.hid(buttons=button)
                    bot.step(50)
                    states.add(bot.state["nav"])
                    if bot.state["walk"]:
                        break
                    self.assertEqual((bot.state["x"], bot.state["y"]), (0, 0))
                self.assertEqual(states, {2, 6, 1})
                self.assertEqual(bot.state["pwm"][0], 80)
                self.assertAlmostEqual(bot.state["angle"], sign * 90, delta=6)
                bot.step(4000)
                self.assertEqual(bot.state["nav"], 1)
                self.assertEqual(bot.state["walk"], 80)
                self.assertGreater(sign * bot.state["y"], 200)
                bot.hid()
                self.stopped(bot)
                bot.step(1000)
                self.assertEqual(bot.state["nav"], 0)
                self.stopped(bot)

    def test_release_while_verifying_revokes_forward_motion(self):
        bot = self.robot()
        bot.hid(buttons=self.LB)
        for _ in range(260):
            bot.step(50)
            if bot.state["nav"] == 6:
                break
        self.assertEqual(bot.state["nav"], 6)
        bot.hid()
        bot.step(2000)
        self.assertEqual(bot.state["nav"], 0)
        self.stopped(bot)
        self.assertEqual((bot.state["x"], bot.state["y"]), (0, 0))

    def test_emergency_chord_and_neutral_rearm(self):
        bot = self.robot()
        bot.hid(buttons=self.LB)
        bot.step(75)
        self.stopped(bot)
        bot.hid(buttons=self.LB | self.RB)
        self.stopped(bot)
        bot.hid(buttons=self.RB)
        bot.step(1000)
        self.stopped(bot)
        self.assertFalse(bot.state["enabled"])
        bot.hid()
        bot.hid(buttons=self.RB)
        bot.step(500)
        self.assertTrue(bot.state["turn"])
        bot.hid(buttons=self.LB | self.RB)
        self.stopped(bot)
        bot.hid()
        bot.step(1500)
        self.stopped(bot)

    def test_interruption_never_restarts_or_scans(self):
        for event in ("pad 0", "fault 1", "fault 2", "fault 3", "fault 6",
                      "key 1 1", "hid 0000", "stick", "dpad", "menu", "reverse"):
            with self.subTest(event=event):
                bot = self.robot()
                bot.hid(buttons=self.LB)
                bot.step(500)
                self.assertTrue(bot.state["turn"])
                if event == "stick":
                    bot.hid(walk=80)
                elif event == "dpad":
                    bot.hid(dpad=1)
                elif event == "menu":
                    bot.hid(buttons=0x800)
                elif event == "reverse":
                    bot.hid(buttons=self.RB)
                else:
                    bot.command(event)
                bot.step(3900 if event=="fault 1" else 350)
                self.stopped(bot)
                self.assertIn(bot.state["nav"], (0,8))
                bot.command("fault 0")
                bot.step(1400)
                self.stopped(bot)
                self.assertEqual((bot.state["x"], bot.state["y"]), (0, 0))
                bot.close()

    def test_forward_stops_on_obstacle_no_detour_or_late_restart(self):
        bot = self.robot()
        bot.hid(buttons=self.RB)
        bot.step(9500)
        self.assertEqual(bot.state["walk"], 80)
        bot.command("fault 6")
        bot.step(150)
        self.stopped(bot)
        self.assertEqual(bot.state["nav"], 8)
        bot.command("fault 0")
        for _ in range(6):
            bot.hid(buttons=self.RB)
            bot.step(350)
            self.stopped(bot)
        bot.hid()
        bot.step(500)
        self.stopped(bot)

    def test_held_on_connection_and_blocked_starts(self):
        bot = self.robot()
        bot.command("pad 0")
        bot.command("pad 1")
        bot.hid(buttons=self.LB)
        bot.hid(buttons=self.LB)
        bot.step(800)
        self.stopped(bot)
        bot.hid()
        bot.command("fault 6")
        bot.step(300)
        bot.hid(buttons=self.LB)
        bot.step(400)
        self.stopped(bot)
        self.assertEqual(bot.state["nav"], 8)
        bot.hid()
        bot.command("fault 0")
        bot.step(1400)
        bot.hid(buttons=self.RB)
        bot.step(550)
        self.assertEqual(bot.state["nav"], 2)
        bot.stop()


class Startup(unittest.TestCase):
    def test_first_boot_events_are_read_only_and_survive_reconnect(self):
        from boot_report import BootTimes, parse_boot

        with Robot(binary, early_boot=True) as bot:
            first = parse_boot(bot.nus("BOOT?")[0].decode())
            self.assertEqual(first, BootTimes(0, 0, 0, 100, 100, None))
            bot.step(25)
            bot.nus("VER")
            once = bot.nus("BOOT?")[0]
            self.assertEqual(parse_boot(once.decode()).version_query, 125)
            bot.command("link 0")
            bot.step(250)
            bot.command("link 1")
            bot.nus("VER")
            self.assertEqual(bot.nus("BOOT?")[0], once)
            self.assertEqual(bot.state["pwm"], [0, 0])
            self.assertEqual(bot.state["ota"], 0)
        for packet in ("BOOT:1,2,3", "BOOT:1,0,20,30,40,50,bad", "BOOT:1,-2,2,3,4,5,6",
                       "BOOT:2,1,2,3,4,5,6", "BOOT:1,2147483648,2,3,4,5,6"):
            self.assertIsNone(parse_boot(packet))

    def test_version_available_before_ir_warmup(self):
        with Robot(binary, early_boot=True) as bot:
            self.assertEqual(bot.state["ms"], 100)
            self.assertFalse(bot.state["enabled"])
            self.assertEqual(bot.state["pwm"], [0, 0])
            self.assertTrue(bot.nus("VER")[0].startswith(b"VER:1.0.0-ble.57,SLOT:A,"))
            self.assertFalse(bot.state["valid"][0])
            bot.step(1750)
            self.assertTrue(all(bot.state["valid"]))
            self.assertFalse(bot.state["enabled"])
            self.assertEqual(bot.state["pwm"], [0, 0])

    def test_reconnect_during_checkmark_requires_neutral(self):
        with Robot(binary, early_boot=True) as bot:
            bot.command("pad 1")
            bot.hid(walk=100, lateral=90)
            bot.step(100)
            self.assertFalse(bot.state["enabled"])
            self.assertEqual(bot.state["pwm"], [0, 0])
            bot.hid()
            bot.step(1300)
            self.assertEqual(bot.state["robot"], 2)
            self.assertEqual(bot.state["pwm"], [0, 0])
            self.assertTrue(bot.state["enabled"])

    def test_no_autonomous_start_with_cold_ir(self):
        with Robot(binary, early_boot=True) as bot:
            bot.attach()
            bot.hid(buttons=0x40)
            bot.step(100)
            self.assertEqual(bot.state["nav"], 8)
            self.assertEqual(bot.state["pwm"], [0, 0])
            bot.step(2000)
            self.assertEqual(bot.state["pwm"], [0, 0])
            self.assertEqual(bot.state["nav"], 8)


class Integrated(unittest.TestCase):
    def setUp(self):
        self.bot = b = Robot(binary)
        self.addCleanup(b.close)
        b.attach()
        b.step(900)

    def stopped(self):
        s = self.bot.state
        self.assertEqual((s["walk"], s["turn"], s["pwm"], s["queue"]), (0, 0, [0, 0], 0))

    def test_auto_motor_calibration_end_to_end(self):
        from mag_protocol import State, decode_mag

        b = self.bot
        b.command("fixture")
        b.nus("MAG?")
        b.step(100)
        self.assertIn(b"BENCH:1\r\n", b.nus("BENCH?"))
        b.nus("BENCH:M:1234")
        seen = set()
        for i in range(90):
            if i % 4 == 0:
                b.nus("MAG?")
            b.nus("BENCH:K:1234")
            b.hid()
            data = b.step(200)
            seen.add(tuple(b.state["pwm"]))
            last = [decode_mag(p) for p in data if p[0] == 174][-1]
            if last["state"] != State.TRAIN:
                break
        self.assertEqual(last["state"], State.READY)
        self.assertEqual(last["progress"], 204)
        self.assertEqual(seen, {(0, 0), (84, 0), (-84, 0), (0, 84), (0, -84),
                                (52, 0), (-52, 0), (0, 52), (0, -52)})
        self.assertFalse(last["flags"] & 4)
        b.step(100)
        self.stopped()
        b.nus("MAPPLY")
        data = b.step(200)
        self.assertEqual([decode_mag(p) for p in data if p[0] == 174][-1]["state"], State.APPLIED)

    def test_auto_fft_acquisition_and_stop(self):
        import mag_spectrum as fft

        b = self.bot
        self.assertIn(b"BENCH:BUSY\r\n", b.nus("BENCH:FFT:00:060:0023"))
        self.assertIn(b"BENCH:BUSY\r\n", b.nus("BENCH:FFT:20:101:0023"))
        b.nus("BENCH:FFT:23:060:0023")
        b.nus("BENCH:K:0024")
        b.step(200)
        self.stopped()
        frames = []
        for i in range(31):
            b.nus("BENCH:K:0023")
            frames.extend(b.step(200))
            if i == 2:
                self.assertEqual(b.state["pwm"], [0, -60])
        end = [fft.decode(p) for p in frames if p[0] == 177][-1]
        self.assertEqual((end["id"], end["phase"], end["count"]), (23, 4, 512))
        self.stopped()

    def test_bench_stops_on_lost_lease_disconnect_abort_and_manual_input(self):
        for stop in ("timeout", "dashboard", "pad", "gamepad", "button", "abort", "sensor"):
            with self.subTest(stop=stop), Robot(binary) as b:
                b.attach()
                b.step(900)
                b.nus("BENCH:FFT:10:060:0123")
                b.nus("BENCH:K:0123")
                b.step(200)
                self.assertEqual(b.state["pwm"], [60, 0])
                if stop == "dashboard":
                    b.command("link 0")
                elif stop == "pad":
                    b.command("pad 0")
                elif stop == "gamepad":
                    b.hid(walk=-90)
                elif stop == "button":
                    b.stop()
                elif stop == "sensor":
                    b.command("fault 3")
                elif stop == "abort":
                    b.nus("FFTX")
                b.step(900 if stop == "timeout" else 150)
                self.assertEqual(b.state["pwm"], [0, 0])
                b.nus("BENCH:K:0123")
                b.step(200)
                self.assertEqual(b.state["pwm"], [0, 0])

    def test_bench_denies_active_drive_and_missing_calibration(self):
        b = self.bot
        b.hid(walk=80)
        b.step(100)
        self.assertIn(b"BENCH:BUSY\r\n", b.nus("BENCH:FFT:10:060:1234"))
        b.hid()
        b.step(100)
        b.nus("MAG?")
        b.nus("BENCH:M:0123")
        for _ in range(6):
            b.nus("BENCH:K:0123")
            b.step(200)
            self.stopped()
        b.command("fixture")
        b.nus("BENCH:M:0124")
        for _ in range(4):
            b.nus("BENCH:K:0124")
            b.step(200)
        self.assertEqual(b.state["pwm"], [84, 0])
        b.nus("MCANCEL")
        self.stopped()

    def test_controller_saturation_and_watchdog(self):
        b = self.bot
        for direction in [-1, 1]:
            b.hid(walk=100 * direction, turn=90 * direction)
            b.step(100)
            self.assertEqual(b.state["walk"], 100 * direction)
            self.assertGreater(b.state["turn"] * direction, 0)
            b.step(800)
            self.stopped()
        b.hid(walk=80)
        b.step(100)
        b.command("suspend 1")
        b.command("full")
        self.assertEqual(b.state["queue"], 4)
        b.hid()
        self.stopped()
        self.assertFalse(b.state["enabled"])
        b.command("suspend 0")
        b.hid(walk=100)
        b.step(100)
        self.stopped()
        b.hid()
        self.assertTrue(b.state["enabled"])

    def test_autonomous_queue_stop_has_no_replay(self):
        b = self.bot
        b.start()
        b.step(1200)
        self.assertGreater(b.state["walk"], 0)
        b.command("suspend 1")
        b.command("full")
        b.step(100)
        self.assertEqual(b.state["nav"], 8)
        self.stopped()
        b.command("suspend 0")
        b.step(2000)
        self.stopped()
        b.hid(walk=-80)
        b.step(80)
        self.assertLess(b.state["walk"], 0)
        self.assertEqual(b.state["nav"], 0)

    def test_stop_overrides_dpad_and_disconnect(self):
        b = self.bot
        for code in (0xC0, 0x6000):
            b.hid(walk=90)
            b.step(80)
            b.hid(dpad=1, buttons=code)
            self.stopped()
            self.assertFalse(b.state["enabled"])
            b.hid()
        b.start()
        b.step(1400)
        b.command("link 0")
        b.step(80)
        self.assertTrue(b.state["walk"])  # Losing the dashboard alone isn't an emergency stop.
        b.command("pad 0")
        self.stopped()
        self.assertFalse(b.state["enabled"])
        b.command("link 1")
        b.attach()
        b.start()
        b.step(900)
        b.stop()
        self.stopped()
        self.assertEqual(b.state["nav"], 0)

    def test_sensor_fault_injection(self):
        b = self.bot
        for fault in ("fault 2", "fault 3", "fault 4", "fault 6", "pause_ir 1", "pause_sensor 1"):
            with self.subTest(fault=fault):
                b.start()
                b.step(1100)
                self.assertGreater(b.state["walk"], 0)
                b.command(fault)
                b.step(350 if fault.startswith("pause") else 110)
                self.assertEqual(b.state["nav"], 8)
                self.stopped()
                b.command(fault.split()[0] + " 0")
                b.step(1600)
                self.assertEqual(b.state["nav"], 8)
                self.stopped()
        b.command("fault 2")
        b.step(100)
        b.start()
        self.assertEqual(b.state["nav"], 8)

    def test_real_adc_and_ir_calibration(self):
        b = self.bot
        b.command("world 3")
        b.step(950)
        before = b.state["fast"]
        b.command("fault 5")
        b.step(300)
        self.assertGreater(min(b.state["gain"]), 1)
        self.assertLess(max(abs(a - c) for a, c in zip(before, b.state["fast"])), 4)
        self.assertTrue(210 < before[0] < 230)
        self.assertEqual(b.nus("IRADC")[0][0], 0xAD)
        b.command("ircal")
        b.step(100)
        self.assertFalse(b.state["valid"][0])
        b.command("world 0")
        b.step(300)
        b.command("irend")
        b.command("fault 0")
        b.step(1700)
        self.assertEqual(b.state["gain"], [1, 1])
        self.assertTrue(b.state["valid"][0])

    def test_openings_and_survey(self):
        for scene, angle in [(1, 40), (2, -40), (5, 180), (3, None), (0, None)]:
            with self.subTest(scene=scene), Robot(binary) as b:
                b.attach()
                b.command(f"world {scene}")
                b.step(900)
                b.start(survey=scene == 0)
                maximum = 0
                for _ in range(90):
                    packets = b.step(1000)
                    maximum = max(
                        maximum,
                        max(
                            (
                                abs(console.parse_telemetry(p)["motor_linear"])
                                for p in packets
                                if p[0] == 171
                            ),
                            default=0,
                        ),
                    )
                    if b.state["nav"] in (8, 9) or b.state["walk"]:
                        break
                s = b.state
                if angle is None:
                    self.assertEqual(s["nav"], 8 if scene else 9)
                    self.assertEqual(
                        (s["walk"], s["turn"], s["x"], s["y"], maximum), (0, 0, 0, 0, 0)
                    )
                    if not scene:
                        self.assertLess(abs(s["angle"]), 6)
                else:
                    self.assertLess(abs((s["angle"] - angle + 180) % 360 - 180), 7)
                    self.assertGreater(s["walk"], 0)
                    b.step(8000)
                    self.assertEqual(b.state["collisions"], 0)
                self.assertEqual(s["valid"], [1, 1])

    def test_jam_and_wall(self):
        b = self.bot
        b.command("world 3")
        b.command("fault 1")
        b.step(750)
        b.start()
        b.step(5500)
        self.assertEqual(b.state["nav"], 8)
        self.stopped()
        b.stop()
        b.command("world 4")
        b.command("fault 0")
        b.step(1800)
        b.start()
        b.step(12000)
        self.assertTrue(250 < b.state["x"] < 460)
        self.assertEqual(b.state["collisions"], 0)
        self.assertEqual(b.state["walk"], 0)

    def test_known_blind_spot_is_observable(self):
        b = self.bot
        b.command("world 6")
        b.start()
        b.step(20000)
        # Negative control. A weak reflector can fool BOTH front receivers.
        self.assertGreater(b.state["collisions"], 0)
        self.assertLessEqual(b.state["x"], 620.001)
        b.stop()
        self.stopped()

    def test_manual_turns_buttons_calibration(self):
        b = self.bot
        for code in (1, 2, 8, 16):
            b.hid(buttons=code)
            b.step(80)
            b.hid()
        for direction in (3, 7, 5):
            b.start()
            b.step(1400)
            b.hid(dpad=direction)
            b.step(400)
            self.assertEqual(b.state["nav"], 2)
            self.assertEqual(b.state["walk"], 0)
            b.stop()
            b.step(1200)
        b.command("pad 0")
        b.command("key 0 1")
        b.step(1200)
        b.command("key 0 0")
        self.assertEqual(b.state["robot"], 1)
        b.command("key 0 1")
        b.step(1100)
        b.command("key 0 0")
        self.assertEqual(b.state["robot"], 0)
        b.command("key 0 1")
        b.command("key 1 1")
        b.step(5400)
        b.command("key 0 0")
        b.command("key 1 0")
        b.step(1400)
        b.command("key 1 1")
        b.step(3400)
        b.command("key 1 0")
        self.assertTrue(b.state["calibrating"])
        b.step(34000)
        self.assertFalse(b.state["calibrating"])
        self.stopped()

    def test_sender_to_dashboard_and_console(self):
        b = self.bot
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        win.radar.connected(True)
        frames = []
        tele = []
        threads = []
        ir = []
        rx.radar_received.connect(frames.append)
        rx.packet_received.connect(tele.append)
        rx.thread_stats_received.connect(threads.append)
        rx.ir_received.connect(ir.append)
        b.start()
        b.nus("RADAR?")
        stream = b.step(1450) + b.nus("IRADC")
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            path = Path(d) / "data.csv"
            cli = console.TelemetryReceiver(str(path))
            data = b"".join(stream)
            for i in range(0, len(data), 7):
                cli.handle_notification(None, data[i : i + 7])
                rx._handle_notification(None, data[i : i + 7])
            cli.close()
            with path.open() as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(len(rows), len(tele))
            self.assertEqual(cli.thread_packet_count, len(threads))
            self.assertEqual(threads[-1]["timestamp_ms"], tele[-1]["timestamp_ms"])
            self.assertEqual(int(rows[-1]["motor_linear"]), tele[-1]["motor_linear"])
            self.assertEqual(cli.rate, 20)
        self.assertEqual(len(ir), 1)
        self.assertEqual(frames[-1]["state"], b.state["nav"])
        self.assertGreater(len(frames), 10)
        self.assertGreater(tele[-1]["motor_linear"], 0)
        self.assertEqual(tele[-1]["raw_accel"][2], 999)
        b.command("pause_ir 1")
        b.command("pause_sensor 1")
        for p in b.step(500):
            rx._handle_notification(None, p)
        self.assertTrue(tele[-1]["heading_stale"] and tele[-1]["ir_stale"])
        self.assertFalse(win.ir_sensors.isEnabled())

    def test_sound_preview_with_neutral_pad_and_motion_guards(self):
        b = self.bot
        self.stopped()
        self.assertIn(b"SFX:OK\r\n", b.nus("SFX:7"))
        b.step(40)
        self.assertGreater(b.state["speaker"], 0)
        self.stopped()
        b.hid(walk=80)
        b.step(80)
        self.assertIn(b"SFX:MOTION\r\n", b.nus("SFX:1"))
        self.assertIn(b"SFX:OK\r\n", b.nus("SFX:0"))
        b.hid()
        b.step(100)
        self.assertIn(b"SFX:INVALID\r\n", b.nus("SFX:12"))
        self.assertIn(b"SFX:INVALID\r\n", b.nus("SFX:no"))
        b.nus("VOL=0")
        self.assertIn(b"SFX:MUTED\r\n", b.nus("SFX:7"))
        b.nus("VOL=70")
        b.start()
        self.assertIn(b"SFX:MOTION\r\n", b.nus("SFX:7"))
        b.stop()
        b.step(80)
        self.assertIn(b"CAL:OK\r\n", b.nus("CALSAFE"))
        self.assertIn(b"SFX:BUSY\r\n", b.nus("SFX:7"))

    def test_nus_requests_and_audio(self):
        b = self.bot
        for cmd, prefix in [
            ("VER", "VER:1.0.0-ble.57"),
            ("CAL", "CAL:BUSY"),
            ("PIDGET", "PID:KP="),
            ("PID:KP=1,KI=0.1,KD=0.2,IMAX=1,DMAX=2,YMAX=10", "PID:KP=1.00"),
            ("PID:YMAX=0", "PID:ERR"),
            ("PIDSAVE", "PID:SAVED"),
            ("IMU", "IMU:OFF"),
            ("IMUON", "IMU:ON"),
            ("IMUOFF", "IMU:OFF"),
            ("IRD", "IRD:OFF"),
            ("IRD", "IRD:ON"),
            ("TELE", "TELE:OFF"),
            ("TELEON", "TELE:ON"),
            ("TELEOFF", "TELE:OFF"),
            ("HELP", "CMD:"),
            ("xx", "ERR:UNKNOWN"),
            ("VOL?", "VOL:100"),
            ("VOL=200", "VOL:ERR"),
            ("VOL=60", "VOL:60"),
            ("SFX:1", "SFX:OK"),
        ]:
            self.assertTrue(b.nus(cmd + "\n")[0].startswith(prefix.encode()), cmd)
        b.command("fault 7")
        self.assertIn(b"PID:ERR\r\n", b.nus("PIDSAVE"))
        b.command("fault 0")
        b.command("pad 0")
        b.step(1000)
        b.nus("SFX:7")
        b.step(40)
        self.assertTrue(b.state["speaker"])
        b.nus("SFX:0")
        b.nus("VOL=0")
        b.step(50)
        self.assertEqual(b.state["speaker"], 0)
        self.assertTrue(b.nus("CAL")[0].startswith(b"CAL:OK"))


def image(slot=1, length=5011):
    base = (0x2000, 0x3F000)[slot]
    return (
        struct.pack("<II", 0x20010000, base + 65)
        + b"FWVER=1.0.0-ble.57\0"
        + bytes(range(256)) * ((length + 255) // 256)
    )[:length]


def manifest(data, op=1):
    return struct.pack("<BBII16s", 240, op, len(data), zlib.crc32(data), b"1.0.0-ble.57")


def block(index, data):
    part = data[(index - 1) * 224 : index * 224].ljust(224, b"\xff")
    return struct.pack("<BBHH", 240, 2, index, binascii.crc_hqx(part, 65535)) + part


def response(bot, cmd):
    return next(x for x in bot.nus(cmd) if x[0] == 240)


class Flash(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.flash = Path(folder.name) / "flash.bin"
        self.data = image()
        self.tmp = folder.name

    def test_ota_interlocks_gamepad_and_keyboard_through_resume(self):
        for source in ("turn", "keyboard", "pad"):
            with self.subTest(source=source), Robot(binary) as b:
                b.attach()
                b.step(900)
                InputAndIRTests.connect_keyboard(b)
                b.hid()
                if source == "turn":
                    b.hid(buttons=64)
                elif source == "keyboard":
                    b.command("kb 82")
                else:
                    b.hid(walk=80)
                b.step(350)
                self.assertTrue(any(b.state["pwm"]))
                self.assertEqual(response(b, b"\xf0\x03")[1], 4)
                self.assertTrue(any(b.state["pwm"]))
                self.assertEqual(response(b, manifest(b""))[1], 16)
                self.assertTrue(any(b.state["pwm"]))
                self.assertEqual(response(b, manifest(self.data))[1], 1)
                self.assertEqual(b.state["pwm"], [0, 0])
                self.assertFalse(b.state["enabled"])
                self.assertEqual(b.state["nav"], 0)
                self.assertEqual(b.state["queue"], 0)
                self.assertTrue(b.state["connected"])
                b.command("link 0")
                for _ in range(3):
                    b.hid()
                    b.hid(walk=90)
                    b.command("kb 0")
                    b.command("kb 82")
                    b.step(100)
                    self.assertFalse(b.state["enabled"])
                    self.assertEqual(b.state["pwm"], [0, 0])
                b.command("link 1")
                self.assertEqual(response(b, manifest(self.data, 8))[1], 1)
                self.assertEqual(response(b, b"\xf0\x04")[1], 0)
                b.hid(walk=90)
                b.command("kb 82")
                b.step(200)
                self.assertFalse(b.state["enabled"])
                self.assertEqual(b.state["pwm"], [0, 0])
                b.hid()
                b.command("kb 0")
                b.hid(walk=80)
                b.step(100)
                self.assertGreater(b.state["walk"], 0)

    def test_backup_cannot_replay_keyboard_or_gamepad(self):
        with Robot(binary, self.flash) as b:
            data = image(length=224)
            self.assertEqual(response(b, manifest(data))[1], 1)
            self.assertEqual(response(b, block(1, data))[1], 2)
            self.assertEqual(response(b, b"\xf0\x05")[1], 5)
        with Robot(binary, self.flash) as b:
            b.attach()
            b.step(900)
            InputAndIRTests.connect_keyboard(b)
            b.hid()
            b.command("kb 82")
            b.step(100)
            self.assertTrue(b.state["walk"])
            self.assertEqual(response(b, b"\xf0\x06")[1], 1)
            self.assertFalse(b.state["enabled"])
            for index, expected in ((1, 16), (0, 7), (1, 8)):
                b.hid(walk=80)
                b.command("kb 82")
                b.step(100)
                self.assertEqual(b.state["pwm"], [0, 0])
                packet = response(b, struct.pack("<BBH", 240, 7, index))
                self.assertEqual(packet[1], expected)
            b.command("kb 82")
            b.step(400)
            self.assertFalse(b.state["enabled"])
            b.hid()
            b.command("kb 0")
            b.command("kb 82")
            b.step(100)
            self.assertEqual(b.state["walk"], 80)

    def test_checkpoint_error_is_reported(self):
        with Robot(binary) as b:
            data = image(length=4096 * 7)
            self.assertEqual(response(b, manifest(data))[1], 1)
            for i in range(1, 128):
                self.assertEqual(response(b, block(i, data))[1], 2)
            b.command("fault 12")  # Fail the checkpoint write after data verification.
            self.assertEqual(response(b, block(128, data)), b"\xf0\x03\x80\x00\x04")
            self.assertEqual(b.state["slot"], 0)
            self.assertFalse(b.state["enabled"])
            self.assertEqual(b.state["ota"], 0)

    def test_page_reuse_blank_tail_padding_and_wear(self):
        data = image(length=4096 * 3 + 17)
        old = bytearray(b"\xff" * (512 * 1024))
        start = 0x3f000
        # Identical first page, blank second, mismatched third. The last
        # page matches the 17-byte payload but contains stale padding.
        old[start:start+4096] = data[:4096]
        old[start+8192:start+16384] = bytes(8192)
        old[start+12288:start+12288+17] = data[-17:]
        self.flash.write_bytes(old)
        with Robot(binary, self.flash) as b:
            self.assertEqual(response(b, manifest(data))[1], 1)
            self.assertEqual(b.state["flash_ops"], [0, 0, 1, 1])
            for i in range(1, (len(data)+223)//224+1):
                self.assertEqual(response(b, block(i, data))[1], 2)
            self.assertEqual(b.state["flash_ops"], [2, 33, 1, 2])
            self.assertEqual(response(b, b"\xf0\x05")[1], 5)
            self.assertEqual(b.state["flash_ops"], [2, 33, 2, 2])
        raw = self.flash.read_bytes()
        self.assertEqual(raw[start:start+16384], data.ljust(16384, b"\xff"))
        self.assertEqual(raw[:start], old[:start])
        self.assertEqual(raw[0x7e000:], old[0x7e000:])

    async def test_stage_without_reboot_and_activate_later(self):
        for size in (256, 384, 512):
            with self.subTest(batch=size):
                path = Path(self.tmp) / f"flash-{size}.bin"
                data = image(length=4096 * 2 + 17)
                expected = 2 * ((4096 + size - 1) // size) + 1
                with (Robot(binary, path) as b, contextlib.redirect_stdout(io.StringIO()),
                      patch.object(ota, "tqdm")):
                    b.attach()
                    b.step(900)
                    client = ota.OtaUploader()
                    client.client = b
                    b.notify = client._notification_handler
                    self.assertTrue(await client.upload_firmware(
                        data, "1.0.0-ble.57", flash_batch=size, stage_only=True))
                    self.assertEqual(client.last_timing["flash_batch"], size)
                    self.assertTrue(client.last_timing["staged"])
                    self.assertEqual(b.state["flash_ops"], [0, expected, 1, 2])
                    self.assertEqual(b.state["pwm"], [0, 0])
                    self.assertFalse(b.state["enabled"])
                    self.assertEqual(b.state["slot"], 0)
                    self.assertEqual(b.state["slots"], [1, 0])
                    self.assertEqual(b.state["ota"], 4)
                    self.assertFalse(b.state["reboot"])
                    self.assertEqual(response(b, b"\xf0\x05")[1], 16)
                    self.assertFalse(b.state["reboot"])
                    self.assertEqual(b.state["robot"], 2)
                    b.command("pad 0")
                self.assertEqual(path.read_bytes()[0x3f000:0x3f000+len(data)], data)
                # A power cycle between staging and activation keeps the old image.
                with (Robot(binary, path) as b, contextlib.redirect_stdout(io.StringIO()),
                      patch.object(ota, "tqdm")):
                    self.assertEqual(b.state["slot"], 0)
                    self.assertEqual(b.state["ota"], 4)
                    client = ota.OtaUploader()
                    client.client = b
                    b.notify = client._notification_handler
                    self.assertFalse(await client.upload_firmware(
                        data[:-1], "1.0.0-ble.57", resume_from=1))
                    self.assertFalse(b.state["reboot"])
                    self.assertTrue(await client.upload_firmware(
                        data, "1.0.0-ble.57", resume_from=1))
                    self.assertEqual(client.last_timing["payload_bytes"], 0)
                    self.assertEqual(b.state["flash_ops"][0:2], [0, 0])
                    self.assertEqual((b.state["slot"], b.state["reboot"]), (1, 1))

    def test_batch_is_bounded_and_resume_returns_to_256(self):
        data = image(length=8192)
        with Robot(binary) as b:
            for n in (0, 1, 255, 257, 513, 1024, 4096, 65535):
                self.assertEqual(response(b, manifest(data) + struct.pack("<H", n)),
                                 b"\xf0\x10\x07")
            self.assertEqual(b.state["flash_ops"], [0, 0, 0, 0])
            self.assertEqual(response(b, manifest(data) + struct.pack("<H", 512))[1], 1)
            for i in range(1, 20):
                self.assertEqual(response(b, block(i, data))[1], 2)
            self.assertEqual(b.state["flash_ops"][1], 8)
            b.command("link 0")
            b.command("link 1")
            self.assertEqual(response(b, manifest(data, 8) + struct.pack("<H", 512))[1], 16)
            self.assertEqual(response(b, manifest(data, 8))[1], 1)
            for i in range(20, 38):
                self.assertEqual(response(b, block(i, data))[1], 2)
            self.assertEqual(b.state["flash_ops"][1], 8 + 16)
            self.assertEqual(response(b, b"\xf0\x0a"), b"\xf0\x0a")
            self.assertFalse(b.state["reboot"])

    def test_stage_checks_crc_vector_and_inactive_slot(self):
        data = image(length=227)
        for actual, code in ((image(0, 227), 16), (data[:-1] + b"x", 6)):
            with self.subTest(code=code), Robot(binary) as b:
                self.assertEqual(response(b, manifest(data) + struct.pack("<H", 512))[1], 1)
                for i in range(1, 3):
                    self.assertEqual(response(b, block(i, actual))[1], 2)
                self.assertEqual(response(b, b"\xf0\x0a")[1], code)
                self.assertFalse(b.state["reboot"])
                self.assertEqual((b.state["slot"], b.state["slots"]), (0, [1, 0]))

    async def test_full_crc_returns_both_values_even_when_all_pages_are_skipped(self):
        # Preload the *wrong* bytes in B, then send them with valid block CRCs.
        # Only the full comparison with INIT can catch this mismatch.
        want = self.data
        for stage, offset in ((False, 4095), (True, len(want) - 1)):
            actual = bytearray(want)
            actual[offset] ^= 1
            flash = bytearray(b"\xff" * (512 * 1024))
            flash[0x3f000:0x3f000 + len(actual)] = actual
            self.flash.write_bytes(flash)
            with self.subTest(stage=stage), Robot(binary, self.flash) as b:
                self.assertEqual(response(b, manifest(want) + struct.pack("<H", 512))[1], 1)
                for i in range(1, (len(want) + 223) // 224 + 1):
                    self.assertEqual(response(b, block(i, actual))[1], 2)
                self.assertEqual(b.state["flash_ops"][:2], [0, 0])
                client = ota.OtaUploader()
                client.client = b
                b.notify = client._notification_handler
                with contextlib.redirect_stdout(io.StringIO()):
                    result = await client.validate(stage_only=stage)
                self.assertEqual(result, (False, (zlib.crc32(want), zlib.crc32(actual))))
                self.assertEqual((b.state["slot"], b.state["slots"]), (0, [1, 0]))
                self.assertFalse(b.state["reboot"])

    async def test_no_silent_fallback_to_reboot_or_unsupported_write_size(self):
        with Robot(binary) as b, contextlib.redirect_stdout(io.StringIO()):
            client = ota.OtaUploader()
            client.client = b
            def legacy(sender, packet):
                if packet.startswith(b"VER:"):
                    packet = b"VER:1.0.0-ble.50,SLOT:A,A:50,B:49,WIN:8\r\n"
                client._notification_handler(sender, packet)
            b.notify = legacy
            for kwargs in (dict(stage_only=True), dict(flash_batch=512),
                           dict(flash_batch=384), dict(flash_batch=4096)):
                self.assertFalse(await client.upload_firmware(self.data, "1.0.0-ble.57", **kwargs))
            self.assertEqual(b.state["flash_ops"], [0, 0, 0, 0])
            self.assertEqual(b.state["ota"], 0)
            client._send_command = AsyncMock(return_value=b"\xf0\x05")
            self.assertEqual(await client.validate(stage_only=True), (False, None))
            self.assertEqual(client._send_command.await_count, 1)
            self.assertEqual(client._send_command.await_args.args[0], b"\xf0\x0a")

    def test_late_erase_error_and_corrupt_tail_block_commit(self):
        data = image(length=4096)
        for fault in (8, 9, 13):
            memory = bytearray(b"\xff" * (512 * 1024))
            memory[0x3f000:0x40000] = bytes(4096)
            self.flash.write_bytes(memory)
            with self.subTest(fault=fault), Robot(binary, self.flash) as b:
                self.assertEqual(response(b, manifest(data))[1], 1)
                for i in range(1, 19):
                    self.assertEqual(response(b, block(i, data))[1], 2)
                b.command(f"fault {fault}")
                self.assertEqual(response(b, block(19, data)), b"\xf0\x03\x13\x00\x04")
                self.assertEqual(b.state["slot"], 0)
                self.assertFalse(b.state["enabled"])
                self.assertFalse(b.state["reboot"])

    def test_torn_checkpoint_preserves_previous_verified_pages(self):
        data = image(length=61001)
        with Robot(binary, self.flash) as b:
            self.assertEqual(response(b, manifest(data))[1], 1)
            for i in range(1, 257):
                self.assertEqual(response(b, block(i, data))[1], 2)
            self.assertEqual(b.state["flash_ops"], [0, 14 * 16, 1, 3])
        raw = bytearray(self.flash.read_bytes())
        raw[0x7d000 + 2 * 44 + 40] ^= 1  # Damage the CRC of checkpoint 256.
        self.flash.write_bytes(raw)
        with Robot(binary, self.flash) as b:
            self.assertEqual(response(b, manifest(data, 8))[4:6], b"\x80\x00")
            for i in range(129, 257):
                self.assertEqual(response(b, block(i, data))[1], 2)
            # Already identical pages are verified again without reprogramming.
            self.assertEqual(b.state["flash_ops"], [0, 0, 0, 1])
        with Robot(binary, self.flash) as b:
            self.assertEqual(response(b, manifest(data, 8))[4:6], b"\x00\x01")
            for i in range(257, (len(data)+223)//224+1):
                self.assertEqual(response(b, block(i, data))[1], 2)
            self.assertEqual(response(b, b"\xf0\x05")[1], 5)
        self.assertEqual(self.flash.read_bytes()[0x3f000:0x3f000+len(data)], data)

    def test_last_ack_can_be_repeated(self):
        data = image(length=311)
        with Robot(binary) as b:
            self.assertEqual(response(b, manifest(data))[1], 1)
            for i in (1, 1, 2, 2):
                self.assertEqual(response(b, block(i, data)), struct.pack("<BBH", 240, 2, i))
            self.assertEqual(response(b, b"\xf0\x05")[1], 5)

    async def test_ack_paces_data_and_mtu_checked_before_init(self):
        client = ota.OtaUploader()
        client._send_command = AsyncMock(return_value=b"\xf0\x02\x01\x00")
        with patch.object(ota.asyncio, "sleep", new=AsyncMock()) as sleep:
            self.assertTrue(await client.send_block(1, bytes(224)))
            sleep.assert_not_awaited()
        client.client = unittest.mock.Mock()
        client.client.services.get_characteristic.return_value.max_write_without_response_size = 182
        self.assertFalse(await client.upload_firmware(self.data, "1.0.0-ble.57"))
        self.assertEqual(client._send_command.await_count, 1)
        self.assertEqual(ota.OtaError.describe(3), "SIZE_ERROR")
        self.assertEqual(ota.OtaError.describe(4), "FLASH_ERROR")
        self.assertEqual(ota.OtaError.describe(99), "UNKNOWN")

    async def test_status_reports_build_without_resuming_and_abort_is_explicit(self):
        from types import SimpleNamespace
        with Robot(binary) as b, contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(response(b, manifest(self.data))[1], 1)
            b.command("link 0")
            b.command("link 1")
            client = ota.OtaUploader()
            client.client = b
            b.notify = client._notification_handler
            with (patch.object(ota, "OtaUploader", return_value=client),
                  patch.object(client, "connect", new=AsyncMock(return_value=True)),
                  patch.object(client, "disconnect", new=AsyncMock())):
                args = SimpleNamespace(address=None, abort=False)
                self.assertEqual(await ota.main_status(args), 0)
                self.assertIn("VER:1.0.0-ble.57,SLOT:A", output.getvalue())
                self.assertEqual(b.state["ota"], 4)
                args.abort = True
                self.assertEqual(await ota.main_status(args), 0)
                self.assertEqual(b.state["ota"], 0)
                self.assertFalse(b.state["enabled"])

    async def test_ota_scan_and_transport_failures(self):
        from types import SimpleNamespace
        device = SimpleNamespace(name=ota.DEVICE_NAME, address="virtual")
        client = ota.OtaUploader()
        with (contextlib.redirect_stdout(io.StringIO()),
              patch.object(ota.BleakScanner, "discover", new=AsyncMock()) as scan,
              patch.object(ota, "BleakClient") as factory):
            scan.return_value = {"x": (device, None), "y": (device, None)}
            self.assertFalse(await client.connect())
            factory.assert_not_called()
            scan.return_value = {"x": (device, None)}
            radio = factory.return_value
            radio.is_connected = True
            radio.connect = AsyncMock()
            radio.start_notify = AsyncMock()
            radio.stop_notify = AsyncMock()
            radio.disconnect = AsyncMock()
            radio.services.get_service.return_value = None
            self.assertFalse(await client.connect())
            radio.disconnect.assert_awaited_once()
            radio.services.get_service.return_value = True
            self.assertTrue(await client.connect())
            self.assertIs(factory.call_args.args[0], device)
            radio.write_gatt_char = AsyncMock(side_effect=ota.BleakError("disconnected"))
            self.assertIsNone(await client.query_version())
            self.assertIsNone(await client.query_status())
            await client.disconnect()
            self.assertFalse(client.connected)

    async def test_ota_backup_errors_and_retry_pacing(self):
        client = ota.OtaUploader()
        ready = struct.pack("<BBIH", 240, 1, 8, 1)
        payload = b"abcdefgh"
        chunk = struct.pack("<BBHH", 240, 7, 0, ota.crc16_ccitt(payload)) + payload
        with (contextlib.redirect_stdout(io.StringIO()), patch.object(ota, "tqdm"),
              patch.object(ota.asyncio, "sleep", new=AsyncMock())):
            for replies in ([None], [ready[:-1]], [ready[:-2]+b"\x03\x00"], [ready, None],
                            [ready, b"\xf0\x08"], [ready, chunk[:-1]],
                            [ready, chunk[:-1]+b"x"], [ready, chunk, b"\xf0\x08"]):
                client._send_command = AsyncMock(side_effect=replies)
                self.assertIsNone(await client.backup_firmware())
            ack = b"\xf0\x02\x01\x00"
            for bad in (None, b"\xf0\x03\x01\x00\x01", b"\xf0\x02\x02\x00"):
                client._send_command = AsyncMock(side_effect=[bad, ack])
                self.assertTrue(await client.send_block(1, payload))
                self.assertEqual(client._send_command.await_count, 2)
            for rejection in (b"\xf0\x10\x05", b"\xf0\x03\x01\x00\x04"):
                client._send_command = AsyncMock(return_value=rejection)
                self.assertFalse(await client.send_block(1, payload))
                self.assertEqual(client._send_command.await_count, 1)

    def test_receive_queue_during_flash_stall_and_link_loss(self):
        with Robot(binary) as b:
            self.assertEqual(response(b, manifest(self.data))[1], 1)
            b.command("pause_ota 1")
            for n in range(1, 9):
                self.assertEqual(b.nus(block(n, self.data)), [])
            self.assertEqual(b.nus(b"\xf0\x03"), [])  # Reserved ninth entry
            self.assertEqual(b.nus(block(9, self.data)), [])  # Overflow
            packets = b.command("pause_ota 0")
            self.assertEqual(packets[:8], [struct.pack("<BBH", 240, 2, n) for n in range(1, 9)])
            self.assertEqual(packets[8][:6], b"\xf0\x04\x03\x01\x08\x00")
            self.assertEqual(len(packets), 9)
            self.assertEqual(response(b, block(9, self.data))[1], 2)
            b.command("pause_ota 1")
            b.nus(block(10, self.data))
            b.nus(b"\xf0\x04")
            b.command("link 0")
            b.command("link 1")
            self.assertEqual(b.command("pause_ota 0"), [])
            self.assertEqual(response(b, b"\xf0\x03")[:6], b"\xf0\x04\x04\x01\x09\x00")

    async def test_ram_probe_checks_crc_without_flash_or_motion(self):
        with Robot(binary, self.flash) as b:
            client = ota.OtaUploader()
            client.client = b
            b.notify = client._notification_handler
            before = await client.query_status()
            for width in (1, 2, 4, 8):
                self.assertGreater(await client.benchmark(31, width), 0)
            self.assertEqual(await client.query_status(), before)
            self.assertEqual(b.state["pwm"], [0, 0])
            self.assertFalse(b.state["reboot"])
            packet = ota.data_frame(99, b"x", ota.OtaCommand.TEST)
            self.assertEqual(response(b, packet[:-1]), b"\xf0\x10\x03")
            self.assertEqual(response(b, packet[:-1]+b"x"), b"\xf0\x10\x01")
            self.assertEqual(response(b, manifest(self.data))[1], 1)
            self.assertEqual(response(b, packet), b"\xf0\x10\x05")
            self.assertEqual((await client.query_status())["last_block"], 0)

    async def test_bounded_window_and_serial_fallback(self):
        self.assertEqual(ota.receiver_window(None), 1)
        self.assertEqual(ota.receiver_window("VER:1.0.0-ble.46,SLOT:B"), 1)
        self.assertEqual(ota.receiver_window("VER:1.0.0-ble.47,SLOT:A"), 2)
        self.assertEqual(ota.receiver_window("VER:test,SLOT:A,WIN:99"), 8)
        for loss in ("none", "command", "reply", "crc", "last", "wrong_manifest"):
            with (self.subTest(loss=loss), Robot(binary) as b,
                  contextlib.redirect_stdout(io.StringIO()), patch.object(ota, "tqdm"),
                  patch.object(ota, "OTA_TIMEOUT_FAST", .1)):
                client = ota.OtaUploader()
                client.client = b
                peak = 0
                failed = False
                async def write(uuid, data, response=True):
                    nonlocal failed, peak
                    if data.startswith(b"\xf0\x02"):
                        n = int.from_bytes(data[2:4], "little")
                        peak = max(peak, n-client.last_block_acked)
                        if n == 3 and not failed and loss in ("command", "crc"):
                            failed = True
                            if loss == "command":
                                return
                            data = data[:-1] + bytes([data[-1]^1])
                    b.nus(data)

                def notify(sender, data):
                    nonlocal failed
                    if not failed and (
                        (loss in ("reply", "wrong_manifest") and data == b"\xf0\x02\x03\x00") or
                        (loss == "last" and data == b"\xf0\x02\x17\x00")
                    ):
                        failed = True
                        return
                    if loss == "wrong_manifest" and data.startswith(b"\xf0\x04"):
                        data = data[:12] + bytes([data[12]^1]) + data[13:]
                    client._notification_handler(sender, data)
                b.notify = notify
                b.write_gatt_char = write
                ok = await client.upload_firmware(self.data, "1.0.0-ble.57")
                self.assertEqual(ok, loss != "wrong_manifest")
                self.assertEqual(b.state["reboot"], ok)
                self.assertEqual(peak, 8)
                self.assertEqual(failed, loss != "none")
                self.assertEqual(client.recoveries, int(loss not in ("none", "wrong_manifest")))
                self.assertIsNone(client._responses)

    async def test_windowed_backup_replays_missing_notification(self):
        with (Robot(binary, self.flash) as b, contextlib.redirect_stdout(io.StringIO()),
              patch.object(ota, "tqdm")):
            client = ota.OtaUploader()
            client.client = b
            b.notify = client._notification_handler
            self.assertTrue(await client.upload_firmware(self.data, "1.0.0-ble.57"))
        with (Robot(binary, self.flash) as b, contextlib.redirect_stdout(io.StringIO()),
              patch.object(ota, "tqdm")):
            client = ota.OtaUploader()
            client.client = b
            misses = 0
            def notify(sender, data):
                nonlocal misses
                if data.startswith(b"\xf0\x07\x02\x00"):
                    misses += 1
                    if misses == 1:
                        return
                client._notification_handler(sender, data)
            b.notify = notify
            await client.query_version()
            self.assertEqual(await client.backup_firmware(), self.data)
            self.assertEqual(misses, 2)
            self.assertEqual(b.state["ota"], 0)

    async def test_real_uploader_backup_and_slot_guard(self):
        with (
            Robot(binary, self.flash) as b,
            contextlib.redirect_stdout(io.StringIO()),
            patch.object(ota, "tqdm"),
            patch.object(ota.asyncio, "sleep", new=AsyncMock()),
        ):
            client = ota.OtaUploader()
            client.client = b
            b.notify = client._notification_handler
            self.assertEqual((await client.query_status())["target_slot"], 1)
            path = Path(self.tmp) / "test.bin"
            path.write_bytes(self.data)
            data, version = ota.load_firmware(str(path))
            self.assertEqual(version, "1.0.0-ble.57")
            self.assertFalse(await client.upload_firmware(image(0), version))
            self.assertEqual(b.state["ota"], 0)
            self.assertTrue(await client.upload_firmware(data, version))
            measured = client.last_timing
            self.assertEqual((measured["payload_bytes"], measured["window"]), (len(data), 8))
            self.assertAlmostEqual(measured["total_s"], sum(measured[k] for k in
                                   ("init_s", "transfer_s", "validation_s")))
            self.assertEqual((b.state["slot"], b.state["reboot"]), (1, 1))
        with (
            Robot(binary, self.flash) as b,
            contextlib.redirect_stdout(io.StringIO()),
            patch.object(ota, "tqdm"),
        ):
            client = ota.OtaUploader()
            client.client = b
            b.notify = client._notification_handler
            self.assertEqual(b.state["versions"], [0, 57])
            self.assertEqual(await client.backup_firmware(), self.data)
            self.assertEqual(b.state["ota"], 0)
            self.assertEqual((await client.query_status())["target_slot"], 0)
            self.assertFalse(await client.matches_inactive_slot(self.data))
            self.assertTrue(await client.matches_inactive_slot(image(0)))
            self.assertTrue(
                await client.init_transfer(len(image(0)), zlib.crc32(image(0)), version)
            )
            await client.abort()
            self.assertEqual(b.state["ota"], 0)
        raw = self.flash.read_bytes()
        self.assertEqual(raw[:0x3F000], b"\xff" * 0x3F000)
        self.assertEqual(raw[0x3F000 : 0x3F000 + len(data)], data)
        self.assertEqual(raw[0x7E000:], b"\xff" * 8192)

    async def test_resume_from_durable_checkpoint(self):
        data = image(length=35911)
        with Robot(binary, self.flash) as b:
            self.assertEqual(response(b, manifest(data))[1], 1)
            for i in range(1, 151):
                self.assertEqual(response(b, block(i, data))[1], 2)
        with (
            Robot(binary, self.flash) as b,
            contextlib.redirect_stdout(io.StringIO()),
            patch.object(ota, "tqdm"),
            patch.object(ota.asyncio, "sleep", new=AsyncMock()),
        ):
            client = ota.OtaUploader()
            client.client = b
            b.notify = client._notification_handler
            status = await client.query_status()
            self.assertEqual(status["last_block"], 128)
            self.assertEqual(status["received_size"], 128 * 224)
            self.assertEqual(b.state["ota"], 4)
            self.assertFalse(await client.upload_firmware(data[:-1], "1.0.0-ble.57", 150))
            self.assertTrue(await client.upload_firmware(data, "1.0.0-ble.57", 150))
            self.assertEqual(b.state["versions"], [0, 57])
        self.assertEqual(self.flash.read_bytes()[0x3F000 : 0x3F000 + len(data)], data)

    def test_disconnect_resume_and_reboot_before_validation(self):
        data = self.data
        with Robot(binary, self.flash) as b:
            response(b, manifest(data))
            response(b, block(1, data))
            b.command("link 0")
            b.command("link 1")
            self.assertEqual(response(b, b"\xf0\x03")[2], 4)
            self.assertEqual(response(b, manifest(data, 8))[4:6], b"\x01\x00")
            for i in range(2, 24):
                self.assertEqual(response(b, block(i, data))[1], 2)
            self.assertEqual(b.state["progress"], 100)
        with Robot(binary, self.flash) as b:
            self.assertEqual(response(b, manifest(data, 8))[2], 5)
            self.assertEqual(response(b, b"\xf0\x05")[1], 5)
            self.assertEqual(b.state["slot"], 1)

    def test_corruption_sequence_and_faults(self):
        data = image(length=224)
        with Robot(binary) as b:
            for cmd in [
                b"\xf0\xfe",
                b"\xf0\x01",
                b"\xf0\x05",
                b"\xf0\x06",
                b"\xf0\x07",
                manifest(b""),
            ]:
                self.assertEqual(response(b, cmd)[1], 16)
            b.attach()
            self.assertEqual(response(b, manifest(data))[1], 1)
            self.assertFalse(b.state["enabled"])
            self.assertEqual(response(b, b"\xf0\x04")[1], 0)
            b.command("pad 0")
            for fault in (7, 8):
                b.command(f"fault {fault}")
                self.assertEqual(response(b, manifest(data))[1], 16)
                self.assertEqual(b.state["slot"], 0)
            b.command("fault 0")
            response(b, manifest(data))
            pkt = block(1, data)
            for cmd in (block(2, data), pkt[:-1] + b"\x7f", pkt[:6] + b"ab", block(0, data)):
                self.assertEqual(response(b, cmd)[1], 3)
            b.command("fault 7")
            self.assertEqual(response(b, pkt)[1], 3)
            self.assertEqual(b.state["robot"], 0)
            b.command("fault 0")
            for actual, code in [(image(0, 224), 16), (data[:-2] + b"xx", 6)]:
                self.assertEqual(response(b, manifest(data))[1], 1)
                self.assertEqual(response(b, block(1, actual))[1], 2)
                self.assertEqual(response(b, b"\xf0\x05")[1], code)
                self.assertEqual(b.state["slots"], [1, 0])
                self.assertFalse(b.state["reboot"])
            response(b, manifest(data))
            response(b, pkt)
            b.command("fault 9")
            self.assertEqual(response(b, b"\xf0\x05")[1], 16)
            self.assertEqual(b.state["slot"], 0)
            b.command("fault 0")
            self.assertEqual(response(b, b"\xf0\x04")[1], 0)

    def test_damaged_checkpoint_is_ignored(self):
        with Robot(binary, self.flash) as b:
            response(b, manifest(self.data))
        memory = bytearray(self.flash.read_bytes())
        memory[0x7D008] ^= 1
        self.flash.write_bytes(memory)
        with Robot(binary, self.flash) as b:
            self.assertEqual(b.state["ota"], 0)
            self.assertEqual(response(b, manifest(self.data, 8))[1], 16)
            self.assertEqual(b.state["slot"], 0)


class VirtualUI(unittest.IsolatedAsyncioTestCase):
    async def test_dashboard_controls_and_simulation_export(self):
        import radar_protocol as rp

        win = TelemetryDashboard(BLEReceiver())
        self.addCleanup(win.close)
        win.virtual_panel = v = VirtualPanel(win, binary)
        win.resize(1280, 840)
        QMainWindow.show(win)
        await asyncio.sleep(0)
        v.pause.click()
        self.assertTrue(v.single.isEnabled())
        before = v.elapsed
        v.single.click()
        self.assertEqual(v.elapsed, before + 50)
        v.go.click()
        v.pause.click()
        for _ in range(6):
            v.advance(1000)
        app.processEvents()
        self.assertEqual(win.radar.frame["state"], 3)
        self.assertGreater(win.packet_count, 100)
        self.assertIn("Simulation", win.radar.mode.text())
        v.fault.setCurrentIndex(1)
        for _ in range(4):
            v.advance(1000)
        self.assertEqual(win.radar.frame["state"], 8)
        self.assertEqual(v.bot.state["walk"], 0)
        with (
            tempfile.TemporaryDirectory() as d,
            patch.object(rp, "ROOT", Path(d)),
            patch("telemetry_gui.widgets.radar.QDesktopServices.openUrl"),
        ):
            win.radar.save()
            path = next(Path(d).glob("demo-*/radar.json"))
            self.assertTrue(rp.load_frames(path)[1])
            self.assertGreater(path.with_name("ansicht.png").stat().st_size, 5000)
            with patch(
                "telemetry_gui.widgets.radar.QFileDialog.getOpenFileName",
                return_value=(str(path), ""),
            ):
                win.radar.open_recording()
                self.assertTrue(win.radar.replay)
                win.radar.decision()
                self.assertEqual(win.radar.frame["state"], 8)
                win.radar.return_live()
        v.scene.setCurrentIndex(0)
        await asyncio.sleep(0)
        v.scan.click()
        v.pause.click()
        v.advance(1400)
        self.assertEqual(v.bot.state["walk"], 0)
        v.stop.click()
        self.assertEqual(v.bot.state["nav"], 0)
        self.assertEqual(v.bot.state["turn"], 0)
        v.reset_button.click()
        v.pause.click()
        v.go.click()
        v.pause.click()
        v.advance(1200)
        win.tab_widget.setCurrentIndex(0)
        app.processEvents()
        self.assertTrue(win.motors.isEnabled())
        self.assertGreater(win.grab().width(), 900)
        win._on_refresh_pid()
        await asyncio.sleep(0)
        win._on_send_pid(win.pid_tuning.get_parameters())
        await asyncio.sleep(0)
        self.assertFalse(win._pending_pid_params)
        self.assertTrue(win.logger.virtual)
        with tempfile.TemporaryDirectory() as folder, contextlib.chdir(folder):
            win.record_button.click()
            v.advance(1100)
            win.record_button.click()
            self.assertGreater(next(Path(folder).glob("simulation-*")).stat().st_size, 800)
        v.fault.setCurrentText("Telemetrie getrennt")
        self.assertFalse(win.radar.online)
        n = win.packet_count
        v.advance(200)
        self.assertEqual(win.packet_count, n)
        v.fault.setCurrentText("Controller getrennt")
        v.advance(150)
        self.assertFalse(v.go.isEnabled())
        self.assertEqual(v.bot.state["walk"], 0)
        self.assertGreater(win.packet_count, n)
        v.fault.setCurrentIndex(0)
        self.assertTrue(v.go.isEnabled())
        for i in range(win.tab_widget.count()):
            win.tab_widget.setCurrentIndex(i)
            app.processEvents()
            win.grab()
        await asyncio.sleep(0)
        win.close()
        self.assertIsNone(v.bot)

    async def test_advertised_name_and_legacy_scan_fallback(self):
        from telemetry_gui import ble_bridge as bridge
        from types import SimpleNamespace
        rx = BLEReceiver()
        current = SimpleNamespace(name=None, address="virtual")
        legacy = SimpleNamespace(name="IMU-Sensor", address="old")
        async def scan(test, timeout):
            self.assertEqual(timeout, rx.SCAN_TIMEOUT)
            self.assertFalse(test(legacy, SimpleNamespace(local_name=None)))
            self.assertFalse(test(current, SimpleNamespace(local_name="Ozzy clone")))
            self.assertTrue(test(current, SimpleNamespace(local_name="Ozzy")))
            return current
        async def scan_old(test, timeout):
            test(legacy, SimpleNamespace(local_name=None))
            return None
        with patch.object(bridge.BleakScanner, "find_device_by_filter", scan):
            self.assertIs(await rx._find_robot(), current)
        with patch.object(bridge.BleakScanner, "find_device_by_filter", scan_old):
            self.assertIs(await rx._find_robot(), legacy)

    async def test_reconnect_uses_fresh_discovery_after_private_address_changes(self):
        from types import SimpleNamespace
        from telemetry_gui import ble_bridge as bridge

        rx = BLEReceiver()
        rx.RECONNECT_DELAY = 60  # a successful session must skip failure backoff
        peers = [SimpleNamespace(name="Ozzy", address=n) for n in ("first", "second")]
        opened = []
        rx.target = "1234ABCD"
        def advertised(key):
            return SimpleNamespace(local_name="Ozzy",
                service_data={bridge.NUS_SERVICE_UUID: bytes.fromhex(key)[::-1]})

        class Client:
            is_connected = True

            def __init__(self, device, *, services, disconnected_callback):
                opened.append(device)
                self.lost = disconnected_callback

            async def __aenter__(self):
                return self

            async def __aexit__(self, *exc):
                if len(opened) >= 2:
                    rx.auto_reconnect = False

            async def start_notify(self, uuid, callback):
                self.notify = callback

            async def write_gatt_char(self, uuid, data, response):
                assert data == b"LINK?"
                self.notify(None, b"LINK:1,1234ABCD,15000,0,400,247,N\r\n")
                asyncio.get_running_loop().call_later(.01, self.lost, self)

        async def scan(test, timeout):
            device = peers[len(opened)]
            self.assertFalse(test(device, advertised("01234567")))
            self.assertFalse(test(device, None))
            self.assertTrue(test(device, advertised(rx.target)))
            return device
        changes = []
        rx.connection_changed.connect(lambda on, name: changes.append(on))
        with (
            patch.object(bridge.BleakScanner, "find_device_by_filter", scan),
            patch.object(bridge, "BleakClient", Client),
        ):
            await asyncio.wait_for(rx.connect(), 1)
        self.assertEqual(opened, peers)
        self.assertEqual(changes, [True, False, True, False])

    async def test_firmware_link_report_and_telemetry_recovery(self):
        from proxi_ble import Peer, parse_link
        with Robot(binary) as b:
            info = parse_link(b.nus("LINK?")[0])
            self.assertEqual((info.ident, info.interval_us, info.latency, info.timeout_ms,
                              info.mtu, info.mode), ("1234ABCD", 30000, 0, 4000, 247, "N"))
            b.nus("TELEOFF")
            self.assertEqual(parse_link(b.nus("LINK?")[0]).mode, "S")
            rx = BLEReceiver()
            rx.client = b
            rx.peer = Peer(b, "Ozzy", info.ident)
            await rx._subscribe()
            self.assertEqual(rx.link.ident, info.ident)
            self.assertEqual(parse_link(b.nus("LINK?")[0]).mode, "N")
            b.step(180)
            self.assertGreater(rx.packet_count, 0)
            self.assertFalse(any(b.state["pwm"]))

    async def test_boot_times_in_dashboard_and_cli(self):
        with Robot(binary) as b:
            rx = BLEReceiver()
            win = TelemetryDashboard(rx)
            self.addCleanup(win.close)
            rx.client = b
            b.notify = rx._handle_notification
            rx.connection_changed.emit(True, "Virtueller Proxi")
            await win.links._read_diagnostics()
            self.assertFalse(win.links.boot.isHidden())
            self.assertIn("10000 ms", win.links.boot.text())
            rx.connection_changed.emit(False, "")
            self.assertTrue(win.links.boot.isHidden())
            client = ota.OtaUploader()
            client.client = b
            b.notify = client._notification_handler
            self.assertEqual((await client.query_boot()).link, 10000)
            # InputLinks now requests VER to gate dashboard pairing by build.
            self.assertEqual((await client.query_boot()).version_query, 10000)
            await client.query_version()
            self.assertIsNotNone((await client.query_boot()).version_query)

    async def test_connect_retry_fragments_disconnect_no_physical_radio(self):
        from types import SimpleNamespace

        from telemetry_gui import ble_bridge as bridge

        rx = BLEReceiver()
        rx.RECONNECT_DELAY = 0
        device = SimpleNamespace(name="Ozzy", address="local")
        async def discover(test, timeout):
            if found.await_count > 1 and test(device, None):
                return device
        found = AsyncMock(side_effect=discover)
        changes = []
        errors = []
        frames = []
        rx.connection_changed.connect(lambda on, n: changes.append(on))
        rx.error_occurred.connect(errors.append)
        rx.radar_received.connect(frames.append)
        with Robot(binary) as b:

            class Client:
                def __init__(self, address, **kwargs):
                    self.address = address

                async def __aenter__(self):
                    return b

                async def __aexit__(self, *args):
                    pass

            with (
                patch.object(bridge.BleakScanner, "find_device_by_filter", found),
                patch.object(bridge, "BleakClient", Client),
            ):
                task = asyncio.create_task(rx.connect())
                for _ in range(50):
                    if True in changes:
                        break
                    await asyncio.sleep(0.002)
                self.assertIn(True, changes)
                self.assertTrue(await rx.send_command("RADAR?"))
                b.notify = None
                parts = [p for p in b.step(250) if p[0] in (179, 180)]
                rx._handle_notification(None, parts[0])
                await rx._subscribe()
                rx._handle_notification(None, parts[1])
                self.assertFalse(frames)
                rx._handle_notification(None, b"".join(parts[2:]))
                self.assertTrue(frames)
                with patch.object(b, "write_gatt_char", side_effect=OSError("test")):
                    self.assertFalse(await rx.send_command("IRADC"))
                await rx.disconnect()
                await asyncio.wait_for(task, 2)
                self.assertEqual(changes, [False, True, False])
                self.assertEqual(found.await_count, 2)
                self.assertEqual(len(errors), 2)
                self.assertFalse(await rx.send_command("IRADC"))

    async def test_console_receiver_scan_and_stop(self):
        from types import SimpleNamespace

        device = SimpleNamespace(name="Ozzy", address="local")
        with Robot(binary) as b, contextlib.redirect_stdout(io.StringIO()):

            class Client:
                def __init__(self, address, **kwargs):
                    pass

                async def __aenter__(self):
                    return b

                async def __aexit__(self, *args):
                    pass

            async def fast(seconds):
                b.step(300)
                if seconds >= 1:
                    b.is_connected = False

            with (
                patch.object(
                    console.BleakScanner,
                    "find_device_by_filter",
                    AsyncMock(side_effect=lambda test, timeout: device if test(device, None) else None),
                ),
                patch.object(console, "BleakClient", Client),
                patch.object(console.asyncio, "sleep", fast),
            ):
                await console.run_console()

    async def test_real_render_and_sector_geometry(self):
        import math
        from types import SimpleNamespace

        from PyQt6.QtCore import QPointF
        from PyQt6.QtWidgets import QCheckBox

        win = TelemetryDashboard(BLEReceiver())
        self.addCleanup(win.close)
        panel = win.radar
        win.tab_widget.setCurrentWidget(panel)
        win.resize(1250, 845)
        QMainWindow.show(win)
        panel.setup_demo()
        view = panel.view
        follow = panel.findChild(QCheckBox)

        def green_arc(image, deg):
            x, y, r = view.geometry_for_plot()
            angle = math.radians(deg)
            px = x - math.sin(angle) * (r + 3)
            py = y - math.cos(angle) * (r + 3)
            ratio = image.devicePixelRatio()
            color = image.pixelColor(round(px * ratio), round(py * ratio))
            return color.green() > 155 and color.green() > color.red() + 70

        for scene, angle in [(1, -40), (2, 40)]:
            panel.scene.setCurrentIndex(scene)
            panel.decision()
            app.processEvents()
            self.assertEqual(panel.frame["state"], 2)
            for relative in (False, True):
                follow.setChecked(relative)
                app.processEvents()
                image = view.grab().toImage()
                self.assertFalse(image.isNull())
                offset = panel.frame["origin"] - panel.frame["heading"] if relative else 0
                self.assertTrue(green_arc(image, angle + offset))
                self.assertFalse(green_arc(image, -angle + offset))
                x, y, r = view.geometry_for_plot()
                a = math.radians(angle + offset)
                pos = QPointF(x - 0.7 * r * math.sin(a), y - 0.7 * r * math.cos(a))
                view.mouseMoveEvent(SimpleNamespace(position=lambda: pos))
                self.assertEqual(view.selected, panel.frame["chosen"])
                self.assertNotEqual(view.grab().toImage(), image)
                view.leaveEvent(None)
                view.stale = True
                self.assertFalse(green_arc(view.grab().toImage(), angle + offset))
                view.stale = False
            panel.play_pause()
            self.assertTrue(panel.playing)
            panel.timer_base -= 100
            panel.tick()
            self.assertFalse(panel.playing)
            panel.play_pause()
            self.assertEqual(panel.slider.value(), 0)
        panel.scene.setCurrentIndex(3)
        panel.decision()
        self.assertIn("Blockiert", panel.title.text())
        self.assertEqual(panel.frame["width"], 0)
        self.assertTrue(all(not green_arc(view.grab().toImage(), a) for a in range(0, 360, 20)))


class PeripheralTests(unittest.TestCase):
    def test_sensor_thread_fft_over_nus(self):
        import mag_spectrum as fft

        with Robot(binary) as b:
            b.nus("FFT:00:060:0023")
            packets = b.step(6200)
            end = [fft.decode(p) for p in packets if p[0] == 177][-1]
            self.assertEqual((end["id"], end["phase"], end["count"]), (23, 4, 512))
            transfer = fft.Transfer(end)
            b.nus("FFTG:0023:000")
            for p in b.step(3500):
                if p[0] == 178:
                    transfer.add(fft.decode(p))
            record = transfer.finish()
            self.assertAlmostEqual(record.fs, 100, delta=0.1)
            self.assertEqual(record.meta["raw_rms"], 0)
            b.command("fault 3")
            b.nus("FFT:00:060:0024")
            result = [fft.decode(p) for p in b.step(200) if p[0] == 177][-1]
            self.assertEqual(result["phase"], 5)

    def test_driver_and_ir_bench(self):
        with Robot(binary) as b:
            b.command("world 3")
            b.command("diagnostics")
            self.assertEqual(b.state["pwm"], [0, 0])
            self.assertFalse(b.state["enabled"])
            b.command("sysid")
            self.assertFalse(b.state["enabled"])
            self.assertEqual(b.state["pwm"], [0, 0])
            self.assertGreater(b.state["ms"], 40000)

    def test_external_heading_disturbance_is_corrected(self):
        with Robot(binary) as b:
            b.attach()
            b.start()
            b.step(1300)
            b.command("disturb 12")
            turn = []
            for _ in range(11):
                b.step(50)
                turn.append(b.state["turn"])
            self.assertGreater(max(turn), 0)
            self.assertGreaterEqual(min(turn), 0)
            b.step(3000)
            self.assertLess(abs(b.state["angle"]), 8)

    def test_settings_survive_reboot_and_bad_pid_is_ignored(self):
        with tempfile.TemporaryDirectory() as d:
            flash = Path(d) / "nvs"
            with Robot(binary, flash) as b:
                b.nus("PID:KP=2.2,KI=.2,KD=.3,IMAX=2,DMAX=4,YMAX=14")
                b.command("pid_save")
            with Robot(binary, flash) as b:
                self.assertIn(b"KP=2.20,KI=0.200", b.nus("PIDGET")[0])
            raw = flash.read_bytes()
            for offset, substitute in [
                (0, b"\x07"),
                (1, b"\x01"),
                (5, struct.pack("<f", float("nan"))),
            ]:
                bad = bytearray(raw)
                pos = 0x7E000 + offset
                bad[pos : pos + len(substitute)] = substitute
                flash.write_bytes(bad)
                with Robot(binary, flash) as b:
                    self.assertIn(b"KP=0.50", b.nus("PIDGET")[0])


class BenchCheck(unittest.IsolatedAsyncioTestCase):
    async def test_ble_gamepad_monitor_without_usb(self):
        from xbox_check import check_gamepad

        with Robot(binary) as b, contextlib.redirect_stdout(io.StringIO()):

            async def advance(s):
                b.step(round(1000 * s))

            self.assertFalse(await check_gamepad(b, 2, advance))
            b.attach()
            self.assertTrue(await check_gamepad(b, 1, advance))
            b.hid(walk=80)

            async def short(s):
                b.step(250)

            self.assertFalse(await check_gamepad(b, 1, short))
            b.stop()

    async def test_passive_hardware_protocol_in_simulation(self):
        from hardware_check import check

        with Robot(binary) as b:

            async def advance(s):
                b.step(round(1000 * s))

            result = await check(b, advance)
            self.assertGreaterEqual(result["radar"], 29)
            self.assertEqual(result["ir_pairs"], 12)
            self.assertEqual(result["fresh"], 60)
            b.command("fault 2")
            with self.assertRaises(RuntimeError):
                await check(b, advance)
            b.attach()
            with self.assertRaisesRegex(RuntimeError, "Antrieb"):
                await check(b, advance)


class InputAndIRTests(unittest.IsolatedAsyncioTestCase):
    async def test_shared_dashboard_serializes_queries(self):
        class Client:
            is_connected = True

            def __init__(self):
                self.in_flight = 0
                self.peak = 0
                self.commands = []

            async def write_gatt_char(self, uuid, payload, response):
                self.in_flight += 1
                self.peak = max(self.peak, self.in_flight)
                await asyncio.sleep(0.01)
                self.commands.append(payload.strip())
                self.in_flight -= 1

        rx = BLEReceiver()
        rx.client = client = Client()
        result = await asyncio.gather(
            *(rx.send_command(k) for k in ("MAG?", "HID?", "IRCFG?", "IRADC"))
        )
        self.assertEqual(client.peak, 1)
        self.assertTrue(all(result))
        self.assertEqual(client.commands, [b"MAG?", b"HID?", b"IRCFG?", b"IRADC"])

    async def test_real_start_button_using_host_hardware(self):
        import dance_sync as sync
        rx=BLEReceiver()
        win=TelemetryDashboard(rx)
        self.addCleanup(win.close)
        d=win.dance
        d.music.output.setMuted(True)
        QMainWindow.show(win)
        win.tab_widget.setCurrentWidget(d)
        d.timer.stop()
        with Robot(binary) as b, tempfile.TemporaryDirectory() as dest, patch.object(sync,"OUT",Path(dest)):
            b.attach()
            b.step(900)
            rx.client=b
            b.notify=rx._handle_notification
            d.connected(True)
            b.step(100)
            b.nus("DANCE?")
            d.buttons[3].click()
            await asyncio.sleep(.02)
            with patch.object(d.music,"ready",return_value=True),patch.object(d.music,"failed",return_value=False),patch.object(d.music,"sync") as mac_play:
                d.controls()
                self.assertTrue(d.start_robot.isEnabled(),d.live_block())
                d.start_robot.click()
                d.start_robot.click()
                await asyncio.sleep(.01)
                self.assertEqual(d.state,0)
                self.assertTrue(d.confirm_at)
                d.confirm_at-=9
                d.tick()
                self.assertFalse(d.confirm_at)
                d.start_robot.click()
                d.confirm_at-=.6
                d.start_robot.click()
                await asyncio.sleep(.05)
                self.assertEqual(d.state,1,d.info.text())
                self.assertTrue(d.remote)
                self.assertTrue(d.take)
                # Switch tabs while the first short pulse is actually live.
                for i in range(110):
                    if i % 3 == 0:
                        b.nus('DANCE:K')
                    b.step(50)
                    if any(b.state['pwm']):
                        break
                self.assertTrue(any(b.state['pwm']))
                self.assertIn("Ton am Proxi", d.info.text())
                d.draw()
                mac_play.assert_not_called()
                self.assertTrue(all(row["musik_ms"] is None for row in d.take.rows))
                self.assertFalse(d.start_robot.isEnabled())
                win.tab_widget.setCurrentIndex(0)
                await asyncio.sleep(.02)
                self.assertEqual(b.state['pwm'],[0,0])
                self.assertTrue(d.saved.exists())
                self.assertFalse(d.remote)
                self.assertFalse(d.take)
            d.connected(False)
            win.close()

    async def test_synced_dance_take_and_heading_controls(self):
        import dance_sync as sync
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        d=win.dance
        d.music.output.setMuted(True)
        QMainWindow.show(win)
        win.tab_widget.setCurrentWidget(d)
        d.timer.stop()
        with Robot(binary) as b, tempfile.TemporaryDirectory() as dest, patch.object(sync, "OUT", Path(dest)):
            b.attach()
            b.step(900)
            rx.client=b
            rx.virtual=True
            b.notify=rx._handle_notification
            d.connected(True)
            b.step(100)
            b.nus("DANCE?")
            d.buttons[3].click()
            await asyncio.sleep(.02)
            self.assertEqual(d.index,3)
            self.assertEqual(d.expected,(3,1))
            self.assertEqual(b.state["pwm"],[0,0])
            self.assertEqual(d.stage.score[6],100)
            d.slow.click()
            await asyncio.sleep(.02)
            self.assertEqual(d.expected,(3,0))
            with patch.object(d.music,"ready",return_value=True), patch.object(d.music,"failed",return_value=False), patch.object(d.music,"sync") as play:
                d.virtual_start()
                await asyncio.sleep(.01)
                self.assertEqual(d.state,1)
                for _ in range(38):
                    b.step(150)
                    b.nus("DANCE:K")
                self.assertIsNotNone(d.take)
                self.assertGreater(len(d.take.rows),100)
                self.assertTrue(play.called)
                self.assertTrue(d.take.virtual)
                self.assertFalse(d.goal.isEnabled())
                d.stop.click()
                await asyncio.sleep(.02)
                self.assertTrue(d.saved.exists())
                self.assertIn('Simulation',d.saved.read_text())
                self.assertEqual(b.state["pwm"],[0,0])
            b.hid()
            b.step(700)
            d.goal.setValue(350)
            d.face.click()
            await asyncio.sleep(.02)
            self.assertEqual(d.index,5)
            self.assertEqual(d.stage.goal,350)
            self.assertFalse(d.preview.isEnabled())
            self.assertEqual(d.expected,(5,700))
            # Start far from the prior +9 degree pose so the dropout is mid-turn.
            d.goal.setValue(70)
            self.assertIsNone(d.expected)
            d.face.click()
            await asyncio.sleep(.02)
            d.virtual_start()
            await asyncio.sleep(.02)
            for _ in range(11):
                b.step(100)
                b.nus("DANCE:K")
            self.assertTrue(d.take, (d.state, d.expected, b.state, d.info.text()))
            self.assertTrue(b.state["turn"])
            d.last_packet-=1
            d.tick()
            await asyncio.sleep(.02)
            self.assertIsNone(d.take)
            self.assertEqual(b.state["pwm"],[0,0])
            self.assertEqual(d.state,3)
            d.connected(False)
            win.close()

    async def test_dance_panel_virtual_and_local_only(self):
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        d = win.dance
        QMainWindow.show(win)
        win.tab_widget.setCurrentWidget(d)
        d.timer.stop()
        with Robot(binary) as b:
            b.attach()
            b.step(900)
            rx.client=b
            b.notify=rx._handle_notification
            d.connected(True)
            d.tick()
            await asyncio.sleep(.01)
            self.assertTrue(d.supported)
            self.assertTrue(d.simulate.isHidden())
            d.buttons[2].click()
            await asyncio.sleep(.01)
            self.assertEqual((d.index,d.state),(2,0))
            d.virtual_start()
            self.assertNotEqual(b.nus("DANCE?")[0].split(b",")[1],b"1")
            self.assertTrue(d.motor_mix.isChecked())
            d.motor_mix.click()
            self.assertFalse(d.motor_mix.isChecked())
            with patch.object(d.player,"start") as play:
                d.preview.click()
                play.assert_called_once()
                self.assertTrue(d.previewing)
                d.origin-=.9
                d.tick()
                self.assertGreater(d.stage.elapsed,800)
                self.assertEqual(b.state["pwm"],[0,0])
                d.origin-=21
                d.tick()
                self.assertFalse(d.previewing)
            rx.virtual=True
            d.connected(True)
            b.nus("DANCE?")
            self.assertFalse(d.simulate.isHidden())
            d.simulate.click()
            await asyncio.sleep(.01)
            self.assertEqual(d.state,1)
            self.assertFalse(d.preview.isEnabled())
            b.step(330)
            b.nus("DANCE?")
            self.assertEqual(b.state["pwm"],[0,84])
            self.assertEqual(d.stage.index,2)
            self.assertGreater(d.stage.elapsed,400)
            d.stop.click()
            await asyncio.sleep(.01)
            self.assertEqual(d.state,3)
            self.assertEqual(b.state["pwm"],[0,0])
            for bad in ("DANCE:0,1,1", "DANCE:bad", "DANCE:3,1,0,1","DANCE:0,1,-1,1"):
                d.response(bad)
                self.assertEqual(d.state,3)
            d.updated-=3
            d.tick()
            self.assertFalse(d.supported)
            d.connected(False)
            win.close()

    @staticmethod
    def connect_keyboard(b):
        for _ in range(2):
            b.command("key 0 1")
            b.step(100)
            b.command("key 0 0")
            b.step(100)
        b.command("kb 0")

    async def test_held_keyboard_stops_and_never_replays(self):
        for stop in ("kb 0", "kb 41", "kb 44", "kb 1", "kb 81",
                     f"kb {(81 << 16) | 82}", "key 1 1", "kb -1", "kb -2"):
            with self.subTest(stop=stop), Robot(binary) as b:
                self.connect_keyboard(b)
                b.command("kb 82")
                b.step(2300)
                self.assertEqual(b.state["pwm"], [80, 0])
                b.command(stop)
                self.assertEqual(b.state["pwm"], [0, 0])
                b.step(1100)
                self.assertEqual(b.state["pwm"], [0, 0])
                if stop not in ("kb 0", "kb -1", "kb -2"):
                    b.command("key 1 0")
                    b.command("kb 82")
                    b.step(125)
                    self.assertEqual(b.state["pwm"], [0, 0])
                    b.command("kb 0")
                    b.command("kb 82")
                    b.step(100)
                    self.assertEqual(b.state["pwm"], [80, 0])
                    b.command("kb 0")

    async def test_keyboard_cannot_arm_a_missing_motor_driver(self):
        with Robot(binary) as b:
            b.command("motor_missing")
            self.connect_keyboard(b)
            for key in (82, 79):
                b.command(f"kb {key}")
                b.step(1600)
                self.assertFalse(b.state["enabled"])
                self.assertEqual(b.state["pwm"], [0, 0])
                self.assertEqual(b.state["queue"], 0)
                b.command("kb 0")

    async def test_keyboard_watchdog_survives_main_stall_and_release(self):
        with Robot(binary) as b:
            self.connect_keyboard(b)
            b.command("kb 79")
            b.step(1700)
            self.assertEqual(b.state["pwm"], [0, 80])
            b.command("pause_main 1")
            b.step(850)
            self.assertEqual(b.state["pwm"], [0, 0])
            b.command("pause_main 0")
            b.step(850)
            b.command("kb 79")
            b.step(100)
            self.assertEqual(b.state["pwm"], [0, 0])
            b.command("kb 0")
            b.command("kb 79")
            b.step(100)
            self.assertEqual(b.state["pwm"], [0, 80])
            b.command("suspend 1")
            b.command("kb 0")
            self.assertEqual(b.state["pwm"], [0, 0])
            b.command("suspend 0")
            b.step(900)
            self.assertEqual(b.state["pwm"], [0, 0])

    async def test_keyboard_driving_release_disconnect_and_arbitration(self):
        with Robot(binary) as b:
            self.connect_keyboard(b)
            for key, move, turn in [
                (82, 1, 0),
                (20, 1, 0),
                (26, 1, 0),
                (81, -1, 0),
                (22, -1, 0),
                (80, 0, -1),
                (4, 0, -1),
                (79, 0, 1),
                (7, 0, 1),
            ]:
                b.command(f"kb {key}")
                # One physical press. No repeat events across either old timeout.
                for elapsed in (75, 400, 400, 1200):
                    b.step(elapsed)
                    self.assertEqual(b.state["pwm"], [80 * move, 80 * turn])
                b.command("kb 0")
                self.assertEqual(b.state["pwm"], [0, 0])
                for option in (0x04, 0x40):
                    b.command(f"kb {(option << 8) | key}")
                    b.step(1000)
                    self.assertEqual(b.state["pwm"], [68 * move, 68 * turn])
                    b.command("kb 0")
                    self.assertEqual(b.state["pwm"], [0, 0])
            b.command("kb 82")
            b.step(350)
            b.command("kb 82")
            b.step(180)
            self.assertEqual(b.state["pwm"], [80, 0])
            b.command("kb 82")
            b.step(5000)
            self.assertEqual(b.state["pwm"], [80, 0])
            b.command("kb 0")
            b.command("kb 81")
            b.step(50)
            b.command("key 1 1")
            self.assertEqual(b.state["pwm"], [0, 0])
            b.command("key 1 0")
            b.command("kb 0")
            b.attach()
            b.command("kb 82")
            b.step(100)
            self.assertGreater(b.state["walk"], 0)
            b.hid()
            b.step(50)
            self.assertGreater(b.state["walk"], 0)
            b.hid(walk=-90)
            b.step(50)
            self.assertEqual(b.state["pwm"], [0, 0])
            b.command("kb 0")
            b.hid()
            b.hid(walk=80)
            b.step(60)
            b.command("kb 81")
            b.step(50)
            self.assertGreater(b.state["walk"], 0)
            b.hid()
            b.command("kb 0")
            b.step(50)
            b.command("kb 82")
            b.step(70)
            b.command("pad 0")
            self.assertEqual(b.state["pwm"], [0, 0])
            b.command("kb 0")
            b.command("kb 82")
            b.step(70)
            self.assertGreater(b.state["walk"], 0)
            b.command("kb -1")
            self.assertEqual(b.state["pwm"], [0, 0])

    async def test_parallel_keyboard_stop_and_view(self):
        from telemetry_gui.widgets.inputs import parse_status

        with Robot(binary) as b:
            rx = BLEReceiver()
            win = TelemetryDashboard(rx)
            self.addCleanup(win.close)
            rx.client = b
            b.notify = rx._handle_notification
            rx.connection_changed.emit(True, "Virtueller Proxi")
            await asyncio.sleep(0)
            b.attach()
            for _ in range(2):
                b.command("key 0 1")
                b.step(100)
                b.command("key 0 0")
                b.step(100)
            b.command("kb 0")
            b.hid()
            b.step(100)
            status = parse_status(b.nus("HID?")[0].decode().strip())
            self.assertEqual(status[:2], (10, 6))
            self.assertEqual(status[6:8], (1, 1))
            self.assertEqual(status[8:], (1, 0, 1, 1, 0))
            self.assertIsNotNone(parse_status("HID:0,6,0,0,0,0,1,1"))
            self.assertIsNone(parse_status("HID:0,6,0,0,0,0,1,1,0,1,2,1,0"))
            win.links.response("HID:0,0,0,-116,0,0,1,1,0,0,0,1,0")
            self.assertIn("Proxi-Kanal", win.links.panels[1][2].text())
            win.links.response("HID:0,6,0,0,0,0,1,1,0,0,0,1,0")
            self.assertIn("Warte", win.links.panels[1][0].text())
            win.links.response("HID:0,6,0,0,0,0,1,1,0,1,0,2,1")
            self.assertIn("Systemabstürze 1", win.links.info.text())
            self.assertIn("Berichtsformat", win.links.panels[1][0].text())
            win.links.response("HID:0,6,0,0,0,0,1,1,2,0,1,1,0")
            self.assertEqual(win.links.panels[1][0].text(), "Tastatur aktiv")
            self.assertIsNone(parse_status("HID:127,0,1,1,1,1,1,1"))
            b.command("kb 63")
            self.assertIs(win.tab_widget.currentWidget(), win.radar)
            self.assertEqual(b.command("kb 63"), [])
            b.command("kb 0")
            b.command("kb 63")
            b.command("kb 0")
            self.assertEqual(win.tab_widget.currentIndex(), 0)
            with tempfile.TemporaryDirectory() as d, contextlib.chdir(d):
                b.command("kb 62")
                b.command("kb 0")
                self.assertTrue(win.logger.is_logging)
                b.step(200)
                b.command("kb 62")
                b.command("kb 0")
                self.assertFalse(win.logger.is_logging)
            b.start()
            b.step(1100)
            self.assertGreater(b.state["walk"], 0)
            b.command("kb 44")
            self.assertEqual((b.state["walk"], b.state["turn"], b.state["nav"]), (0, 0, 0))
            b.hid()
            b.hid(walk=80)
            b.step(200)
            self.assertEqual(b.state["walk"], 0)
            b.command("kb 0")
            b.hid()
            b.hid(walk=80)
            b.step(100)
            self.assertGreater(b.state["walk"], 0)
            b.command("pad 0")
            self.assertEqual(b.state["walk"], 0)
            self.assertEqual(parse_status(b.nus("HID?")[0].decode().strip())[1], 6)
            self.assertIn(b"KBD:STOP\r\n", b.command("kb 41"))
            b.command("kb -1")
            win.close()

    async def test_calibration_with_parked_gamepad(self):
        with Robot(binary) as b:
            b.attach()
            b.hid(walk=82)
            b.step(80)
            self.assertIn(b"CAL:BUSY\r\n", b.nus("CALSAFE"))
            b.hid()
            b.step(200)
            self.assertIn(b"CAL:OK\r\n", b.nus("CALSAFE"))
            b.hid(walk=82)
            b.step(350)
            self.assertTrue(b.state["calibrating"])
            self.assertFalse(b.state["enabled"])
            self.assertEqual(b.state["pwm"], [0, 0])
            b.nus("MAG?")
            b.nus("MCANCEL")
            b.step(200)
            self.assertFalse(b.state["calibrating"])
            b.hid(walk=90)
            b.step(200)
            self.assertFalse(b.state["enabled"])

    async def test_mode_switch_curve_and_persistence(self):
        with tempfile.TemporaryDirectory() as d:
            flash = Path(d) / "nvs"
            with Robot(binary, flash) as b:
                b.command("world 3")
                for i in [3, 0, 2, 1]:
                    self.assertTrue(b.nus(f"IRMODE:{i}")[0].startswith(f"IRCFG:{i},".encode()))
                    b.step(700)
                    self.assertEqual(b.state["valid"], [1, 1])
                    self.assertTrue(210 <= b.state["fast"][0] <= 230)
                self.assertIn(b"IRERR:MODE\r\n", b.nus("IRMODE:6"))
                self.assertIn(b"IRERR:CURVE\r\n", b.nus("IRSET:1,352,200,10"))
                self.assertIn(
                    b"IRERR:CURVE\r\n",
                    b.nus("IRSET:1,500,700,400,300,200,100,500,400,300,200,100,50"),
                )
                values = "4000,3000,1050,350,230,100,4095,3600,2400,600,300,150"
                self.assertTrue(b.nus("IRSET:1," + values)[0].startswith(b"IRCFG:1,2,1"))
                b.step(450)
                self.assertGreater(b.state["fast"][1], b.state["fast"][0] + 20)
                b.command("fault 7")
                self.assertIn(b"IRERR:FLASH\r\n", b.nus("IRSAVE"))
                b.command("fault 0")
                self.assertTrue(b.nus("IRSAVE")[0].startswith(b"IRCFG:1,2,0"))
                b.attach()
                b.hid(walk=90)
                b.step(100)
                self.assertIn(b"IRERR:BUSY\r\n", b.nus("IRMODE:0"))
                b.stop()
            with Robot(binary, flash) as b:
                self.assertTrue(b.nus("IRCFG?")[0].startswith(b"IRCFG:1,2,0"))
                self.assertTrue(b.nus("IRRESET")[0].startswith(b"IRCFG:1,0,1"))
            raw = bytearray(flash.read_bytes())
            raw[0x7E000 + 140] ^= 2
            flash.write_bytes(raw)
            with Robot(binary, flash) as b:
                self.assertTrue(b.nus("IRCFG?")[0].startswith(b"IRCFG:0,0,0"))

    async def test_waiting_for_pad_allows_ir_and_audio_but_no_automatic_motion(self):
        with Robot(binary) as b:
            b.step(900)
            b.command("pad 1")
            self.assertTrue(b.nus("HID?")[0].startswith(b"HID:9,"))
            for mode in (1, 3, 2, 0):
                self.assertTrue(b.nus(f"IRMODE:{mode}")[0].startswith(f"IRCFG:{mode},".encode()))
                b.step(150)
                self.assertEqual(b.nus("IRADC")[0][1], 3)
            self.assertIn(b"SFX:OK\r\n", b.nus("SFX:7"))
            b.step(40)
            self.assertGreater(b.state["speaker"], 0)
            self.assertIn(b"BENCH:BUSY\r\n", b.nus("BENCH:FFT:10:060:0023"))
            b.nus("BENCH:K:0023")
            b.step(200)
            self.assertEqual(b.state["pwm"], [0, 0])
            self.assertFalse(b.state["enabled"])

    async def test_live_ir_distances_in_centimeters_and_invalidations(self):
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        panel = win.ir_probe
        cfg = panel.setup_panel
        cfg.timer.stop()
        panel.timer.stop()
        QMainWindow.show(win)
        win.tab_widget.setCurrentWidget(panel)
        panel.set_connection(True)
        cfg.response("IRCFG:3,8,0,1")
        cfg.response("IRFIT:3,100,500,9d3dfb70,0")
        frame = dict(motor_linear=0, motor_angular=0, autonav_enabled=False,
                     ir_left_mm=123, ir_right_mm=456, ir_stale=False)
        cfg.motion(frame)
        rows=[(99,side,1,600,0,60,0,0,v,0) for side,v in (("L",12.5),("R",7.25))]
        rx.ir_received.emit(rows)
        cfg.update_buttons()
        panel.poll()
        for bar in (panel.mode_bar, win.ir_modes):
            self.assertIn("12,50 mV · 12,3 cm", bar.levels[0].text())
            self.assertIn("7,25 mV · 45,6 cm", bar.levels[1].text())
        self.assertIn("12,3 cm",panel.detail.text())
        self.assertIn("45,6 cm",panel.detail.text())
        win.set_language("en")
        self.assertIn("Left  12.50 mV · 12.3 cm",win.ir_modes.levels[0].text())
        self.assertIn("Right  7.25 mV · 45.6 cm",panel.mode_bar.levels[1].text())
        self.assertIn("Ambient",panel.detail.text())
        self.assertEqual(cfg.mode,3)
        win.set_language("de")
        self.assertIn("45,6 cm",panel.detail.text())
        cfg.motion(dict(frame, ir_left_mm=100, ir_right_mm=500))
        cfg.update_buttons()
        panel.poll()
        self.assertIn("50,0 cm*",panel.mode_bar.levels[1].text())
        self.assertIn("Messgrenze",panel.detail.text())
        cfg.motion(dict(frame, ir_stale=True))
        cfg.update_buttons()
        panel.poll()
        self.assertNotIn("cm",panel.detail.text())
        self.assertIn("mV · —",panel.mode_bar.levels[0].text())
        cfg.motion(frame)
        cfg.last_motion -= 2
        cfg.update_buttons()
        self.assertNotIn("cm",win.ir_modes.levels[0].text())
        cfg.motion(frame)
        cfg.response("IRCFG:0,8,1,2")
        self.assertIsNone(cfg.latest)
        self.assertEqual(cfg.distances, (None, None))
        self.assertEqual(cfg.max_mm, 550)
        panel.set_connection(False)
        self.assertFalse(panel.detail.text())
        win.close()

    async def test_live_modes_shared_graph_reference_and_calibration_drafts(self):
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        panel = win.ir_probe
        cfg = panel.setup_panel
        cfg.timer.stop()
        QMainWindow.show(win)
        with Robot(binary) as b:
            rx.client = b
            b.notify = rx._handle_notification
            panel.set_connection(True)
            b.step(1000)
            cfg.tick()
            await asyncio.sleep(.01)
            self.assertEqual(cfg.mode, 0)
            self.assertTrue(win.ir_modes.buttons[0].isChecked())
            self.assertFalse(win.ir_modes.buttons[0].isEnabled())
            for _ in range(5):
                b.step(100)
                b.nus("IRADC")
            cfg.update_buttons()
            win.ir_modes.reference.click()
            self.assertIn(0, cfg.references)
            self.assertIn("Δ", win.ir_modes.levels[0].text())
            cfg.history = [[(7, 1), (6, 1)]]
            cfg.data = [[]]
            for i in (1, 2, 3, 0):
                win.ir_modes.buttons[i].click()
                self.assertTrue(cfg.pending)
                cfg.response(f"IRCFG:{cfg.mode},0,0,0")
                self.assertTrue(cfg.pending)
                await asyncio.sleep(.01)
                self.assertEqual(cfg.mode, i)
                self.assertTrue(panel.mode_bar.buttons[i].isChecked())
                self.assertFalse(panel.history)
                self.assertEqual(bool(cfg.history), i == 0)
                b.step(250)
                b.nus("IRADC")
                cfg.update_buttons()
                self.assertIn("mV", win.ir_modes.levels[0].text())
            win.tab_widget.setCurrentWidget(panel)
            panel.mode_bar.buttons[2].click()
            await asyncio.sleep(.01)
            self.assertEqual(cfg.mode, 2)
            self.assertTrue(win.ir_modes.buttons[2].isChecked())
            self.assertIn(b"IRCFG:2,0,1,", b.nus("IRCFG?")[0])
            self.assertNotIn(2,cfg.references)
            cfg.motion(dict(motor_linear=40, motor_angular=0, autonav_enabled=False))
            cfg.update_buttons()
            self.assertTrue(all(not b.isEnabled() for b in panel.mode_bar.buttons))
            panel.set_connection(False)
            self.assertFalse(cfg.references)
            self.assertTrue(all(not b.isEnabled() for b in win.ir_modes.buttons))
            win.close()

    async def test_gui_auto_bench_only_after_click_and_stop_on_tab_exit(self):
        from mag_protocol import State
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        QMainWindow.show(win)
        with Robot(binary) as b:
            b.attach()
            b.command("fixture")
            rx.client = b
            b.notify = rx._handle_notification
            m = win.magnetometer
            win.tab_widget.setCurrentWidget(m)
            m.timer.stop()
            m.connection(True)
            m.page(1)
            b.nus("MAG?")
            b.step(300)
            b.nus("BENCH?")
            m.refresh()
            self.assertTrue(m.automatic.isChecked())
            self.assertFalse(m.action.isEnabled())
            m.armed.click()
            self.assertTrue(m.action.isEnabled())
            self.assertEqual(b.state["pwm"], [0,0])
            m.action.click()
            await asyncio.sleep(.01)
            for _ in range(5):
                b.step(200)
                m.bench.tick()
                await asyncio.sleep(.01)
            self.assertEqual(m.latest["state"], State.TRAIN)
            self.assertEqual(b.state["pwm"],[84,0])
            win.tab_widget.setCurrentIndex(0)
            await asyncio.sleep(.01)
            self.assertEqual(b.state["pwm"],[0,0])
            self.assertIsNone(m.bench.ident)
            b.step(250)
            fft=win.spectrum
            fft.connected(True)
            win.tab_widget.setCurrentWidget(fft)
            b.nus("BENCH?")
            b.nus("FFT?")
            b.step(250)
            fft.records[0]=__import__("mag_spectrum").demo_records()[0]
            fft.redraw()
            self.assertTrue(fft.automatic.isChecked())
            self.assertFalse(fft.buttons[1].isEnabled())
            fft.confirm.click()
            self.assertTrue(fft.buttons[1].isEnabled())
            fft.buttons[1].click()
            await asyncio.sleep(.01)
            b.step(100)
            fft.bench.tick()
            await asyncio.sleep(.01)
            b.step(150)
            self.assertEqual(b.state["pwm"],[60,0])
            fft.cancel_btn.click()
            await asyncio.sleep(.01)
            self.assertEqual(b.state["pwm"],[0,0])
            self.assertIsNone(fft.bench.ident)
            win.close()

    async def test_gui_preview_audio_feedback(self):
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        with Robot(binary) as b:
            b.attach()
            b.step(300)
            rx.client = b
            b.notify = rx._handle_notification
            w = win.sounds
            win.tab_widget.setCurrentWidget(w)
            QMainWindow.show(win)
            w.connected(True)
            w.send("VOL?")
            await asyncio.sleep(.01)
            self.assertTrue(w.play.isEnabled())
            w.slider.setValue(67)
            self.assertTrue(w.play.isEnabled())
            w.play.click()
            await asyncio.sleep(.02)
            self.assertEqual(w.synced, 67)
            self.assertIn("angenommen",w.info.text())
            for event in (8, 10, 7):
                w.buttons[event].click()
                self.assertTrue(w.play.isEnabled())
                w.play.click()
                await asyncio.sleep(.02)
                self.assertTrue(w.play.isEnabled())
                self.assertIn("angenommen",w.info.text())
            w.slider.setValue(0)
            self.assertFalse(w.play.isEnabled())
            w.slider.setValue(65)
            w.apply.click()
            await asyncio.sleep(.01)
            self.assertTrue(w.play.isEnabled())
            w.play.click()
            await asyncio.sleep(.01)
            self.assertIn("angenommen",w.info.text())
            b.step(50)
            self.assertGreater(b.state["speaker"],0)
            b.hid(walk=80)
            b.step(100)
            w.play.click()
            await asyncio.sleep(.01)
            self.assertIn("stillsetzen",w.info.text())
            w.stop()
            await asyncio.sleep(.01)
            b.step(100)
            self.assertEqual(b.state["speaker"],0)
            win.close()

    def _fit_rows(self):
        from telemetry_gui.widgets.ir_points import point_row

        rows = []
        for j, (cm, left, right) in enumerate(((10, 2900, 2450), (20, 750, 700), (25, 390, 380),
                                                (30, 250, 240), (35, 162, 155), (40, 115, 105),
                                                (50, 65, 60))):
            rows.append(point_row(cm, 3, [(j+1,side,1,3600,6,400,6,5,mv,0)
                                          for side,mv in (("L",left),("R",right))]))
        return rows

    async def test_full_range_profile_is_atomic_checked_and_persistent(self):
        from ir_fit import device_fit
        rows = self._fit_rows()
        fit = device_fit(rows)
        self.assertEqual(len(fit.test_command), 161)
        for invalid in (rows[:1], rows[1:], rows[:5], [*rows, [*rows[0][:2],2,*rows[0][3:]]]):
            with self.assertRaises(ValueError):
                device_fit(invalid)
        with tempfile.TemporaryDirectory() as d:
            flash = Path(d)/"nvs"
            with Robot(binary,flash) as b:
                b.step(900)
                cmd = fit.test_command
                for bad in (cmd[:-1],cmd+"a",cmd.replace("IRFIT:3", "IRFIT:1"),cmd[:10]+"z"+cmd[11:]):
                    self.assertIn(b"IRERR:CURVE\r\n",b.nus(bad))
                    self.assertTrue(b.nus("IRCFG?")[0].startswith(b"IRCFG:0,0,0"))
                self.assertTrue(fit.confirms(b.nus(cmd)[0].decode()))
                self.assertIn(b"IRERR:CURVE\r\n",b.nus("IRKEEP:3:00000000"))
                b.attach()
                b.hid(walk=80)
                b.step(100)
                self.assertIn(b"IRERR:BUSY\r\n",b.nus(cmd))
                self.assertIn(b"IRERR:BUSY\r\n",b.nus(fit.save_command))
                b.hid()
                b.step(200)
                b.command("fault 7")
                self.assertIn(b"IRERR:FLASH\r\n", b.nus(fit.save_command))
                b.command("fault 0")
                self.assertTrue(fit.confirms(b.nus(fit.save_command)[0].decode(),saved=True))
            with Robot(binary,flash) as b:
                self.assertTrue(fit.confirms(b.nus("IRFIT?")[0].decode(),saved=True))
                for r in rows:
                    b.command(f"echo {r[4]*1000} {r[5]*1000}")
                    b.step(1800)
                    for key in ("fast","ir"):
                        for mm in b.state[key]:
                            self.assertAlmostEqual(mm,r[3]*10,delta=2)
                b.command("echo 3200000 1000")
                b.step(400)
                self.assertEqual(b.state["fast"],[100,500])
                b.nus("IRMODE:0")
                self.assertFalse(fit.confirms(b.nus("IRFIT?")[0].decode()))
                b.nus("IRMODE:3")
                self.assertTrue(fit.confirms(b.nus("IRFIT?")[0].decode()))
                b.nus("IRRESET")
                self.assertFalse(fit.confirms(b.nus("IRFIT?")[0].decode()))

    async def test_dashboard_sends_and_verifies_fit_before_save(self):
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        panel = win.ir_probe
        win.tab_widget.setCurrentWidget(panel)
        QMainWindow.show(win)
        config = panel.setup_panel
        config.timer.stop()
        with Robot(binary) as b:
            rx.client=b
            b.notify=rx._handle_notification
            panel.set_connection(True)
            b.step(900)
            b.nus("IRCFG?")
            w = panel.points
            w.render(Path("test.csv"), self._fit_rows())
            w.loaded = True
            w.update_status()
            self.assertTrue(w.test.isEnabled())
            self.assertFalse(w.save.isEnabled())
            w.test.click()
            await asyncio.sleep(.02)
            b.nus("IRCFG?")
            b.nus("IRFIT?")
            w.update_status()
            self.assertEqual(config.mode,3)
            self.assertTrue(w.save.isEnabled())
            w.save.click()
            await asyncio.sleep(.02)
            self.assertIn("Gespeichert",w.report.text())
            self.assertFalse(w.save.isEnabled())
            self.assertTrue(w.candidate.confirms(b.nus("IRFIT?")[0].decode(),saved=True))
            win.close()

    async def test_free_ir_points_keep_raw_and_only_fit_on_demand(self):
        import ir_modulation as ir
        import numpy as np
        from telemetry_gui.widgets.ir_points import fit_points, read_points
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        panel = win.ir_probe
        win.tab_widget.setCurrentWidget(panel)
        QMainWindow.show(win)
        config = panel.setup_panel
        panel.set_connection(True)
        config.response("IRCFG:3,0,0,0")
        ui = panel.points
        with tempfile.TemporaryDirectory() as folder, patch.object(ir, "ROOT", Path(folder)):
            for idx, (cm, left, right) in enumerate([(18,1990,1640),(45,.03,-.05),(28,250,130),(28,260,131),(35,259,3)]):
                config.motion(dict(motor_linear=0,motor_angular=0,autonav_enabled=False))
                rx.ir_received.emit([(idx+1,side,1,2400,30,40,30,17,mv,0) for side,mv in [("L",left),("R",right)]])
                ui.distance.setValue(cm)
                panel.poll()
                ui.capture.click()
                self.assertFalse(ui.capture.isEnabled())
                path,rows = ui.series[3]
                self.assertTrue(path.exists())
                self.assertEqual(len(read_points(path)),idx+1)
                self.assertTrue(ui.plot.isHidden())
            self.assertEqual(rows[1][5],-.05)
            self.assertEqual(rows[0][4],1990)
            self.assertEqual(len(list(Path(folder).glob("*.csv"))),1)
            ui.fit.click()
            self.assertTrue(ui.plot.isVisible())
            for i in range(2):
                x,y = fit_points(read_points(path),i)
                self.assertEqual((x[0],x[-1]),(18,45))
                self.assertTrue(np.all(np.diff(y)<=1e-8))
            ui.fit.click()
            ui.clear.click()
            self.assertTrue(path.exists())
            with patch("telemetry_gui.widgets.ir_points.QFileDialog.getOpenFileName",return_value=(str(path),"")):
                ui.open_file.click()
            self.assertTrue(ui.plot.isVisible())
            self.assertFalse(ui.capture.isEnabled())
            ui.fit.click()
            self.assertTrue(panel.chart.isVisible())
            config.response("IRCFG:1,0,1,1")
            panel.poll()
            self.assertFalse(ui.fit.isEnabled())
            self.assertIsNone(fit_points([rows[0]],0))
            win.close()

    async def test_ir_wizard_and_frequency(self):
        import ir_modulation as ir
        from telemetry_gui.widgets.ir_setup import POINTS, N, coefficients

        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        panel = win.ir_probe
        win.tab_widget.setCurrentWidget(panel)
        QMainWindow.show(win)
        config = panel.setup_panel
        panel.set_connection(True)
        panel.pages.setCurrentIndex(2)
        config.response("IRCFG:0,0,0,0")
        config.motion(dict(motor_linear=0, motor_angular=0, autonav_enabled=False))
        samples = [12, 3960, 3020, 1080, 360, 235, 118, 720, 12]
        with tempfile.TemporaryDirectory() as folder, patch.object(ir, "ROOT", Path(folder)):
            for idx, mm in enumerate(POINTS):
                config.collect()
                for j in range(N):
                    config.raw(
                        [
                            (
                                idx * 100 + j,
                                side,
                                1,
                                150,
                                30,
                                40,
                                30,
                                0,
                                (samples[idx] + off) * 150 / 4096,
                                0,
                            )
                            for side, off in [("L", 0), ("R", 2)]
                        ]
                    )
            self.assertTrue(config.file.is_file())
            self.assertEqual(config.valid[0], 3960)
            config.history[2] = config.history[1]
            with self.assertRaises(ValueError):
                coefficients(config.history)
            with patch.object(rx, "send_command", new=AsyncMock(return_value=True)) as send:
                config.upload()
                await asyncio.sleep(0)
                self.assertTrue(send.await_args.args[0].startswith("IRSET:0,3960"))
                config.response("IRCFG:0,1,1,1")
                self.assertTrue(config.persist.isEnabled())
                config.persist.click()
                await asyncio.sleep(0)
                self.assertEqual(send.await_args.args[0], "IRSAVE")
                config.response("IRCFG:0,1,0,1")
                config.reset()
                config.collect()
                config.motion(dict(motor_linear=25, motor_angular=0, autonav_enabled=False))
                self.assertIsNone(config.samples)
        rx.probe = ir.Demo()
        panel.set_connection(True)
        for code in (0, 1, 100, 500, 2000):
            await panel.single_trace(rx.probe, code)
            self.assertEqual(len(panel.lines["L"].getData()[0]), ir.length(code))
        win.close()
