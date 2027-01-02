#!/usr/bin/env python

"""
Test checkArtooAndUpdate.py and stm32loader.py with a pretend STM32.

Runs on a PC with Python 2.7; needs no controller and no pyserial:
    python2 test_checkArtooAndUpdate.py

Both programs run as they are, except that their paths point to a temporary
directory and their delays are left out. "serial" is replaced by the module at
the end of this file, which answers as the STM32's ROM bootloader (GPIO 45 set)
or as the artoo firmware in its flash.
"""

import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = os.path.join(HERE, "..", "..")
OLD = "VERSION=4.0.0;" + "\x00" * 1000
NEW = "VERSION=4.1.0;" + "".join(chr(i % 256) for i in range(3000))
CALIBRATION = "stick calibration"
CAL_ADDR = 127 * 2048


class UpdateTest(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        for d in ("bin", "firmware", "log", "gpio/gpio45", "gpio/gpio46"):
            os.makedirs(self.path(d))
        self.install("sololink/STM32Loader/checkArtooAndUpdate.py")
        self.install("stm32loader/stm32loader.py")
        for f in ("python/slip.py", "stm32/param_stored_vals_msg.py"):
            shutil.copy(os.path.join(TOP, "sololink/flightcode", f), self.path("bin"))
        self.write("bin/serial.py", FAKE_SERIAL)
        self.write("sololink.conf",
                   "[loggers]\nkeys=root,stm32\n[handlers]\nkeys=h\n[formatters]\nkeys=\n"
                   "[logger_root]\nhandlers=h\n"
                   "[logger_stm32]\nqualname=stm32\nhandlers=h\npropagate=0\nlevel=INFO\n"
                   "[handler_h]\nclass=StreamHandler\nargs=(sys.stdout,)\n")
        self.write("firmware/artoo_4.1.0.bin", NEW)
        self.set_flash(OLD)
        self.write("battery", "80")

    def tearDown(self):
        shutil.rmtree(self.dir)

    def path(self, name):
        return os.path.join(self.dir, name)

    def write(self, name, data):
        with open(self.path(name), "wb") as f:
            f.write(data)

    def read(self, name):
        with open(self.path(name), "rb") as f:
            return f.read()

    def install(self, name):
        src = open(os.path.join(TOP, name)).read()
        for old, new in (('"/sys/class/gpio', '"%s/gpio' % self.dir),
                         ('"/firmware', '"%s/firmware' % self.dir),
                         ('"/log/', '"%s/log/' % self.dir),
                         ('"/STM_VERSION', '"%s/STM_VERSION' % self.dir),
                         ('"/etc/', '"%s/' % self.dir),
                         # where the version starts in the file's path
                         ("filename[16", "filename[%d" % (16 + len(self.dir))),
                         ("filename[17", "filename[%d" % (17 + len(self.dir))),
                         ("time.sleep(", "abs("),
                         ("#!/usr/bin/env python", "#!" + sys.executable)):
            src = src.replace(old, new)
        dest = "bin/" + os.path.basename(name)
        self.write(dest, src)
        os.chmod(self.path(dest), 0o755)

    def set_flash(self, firmware):
        self.write("flash", firmware.ljust(CAL_ADDR, "\xff") + CALIBRATION)

    def update(self):
        env = dict(os.environ, FAKE_STM32=self.dir, PYTHONDONTWRITEBYTECODE="1")
        env["PATH"] = self.path("bin") + ":" + env["PATH"]
        p = subprocess.Popen([sys.executable, self.path("bin/checkArtooAndUpdate.py")], env=env,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.log = p.communicate()[0]
        return p.returncode

    def check(self, result, firmware, queued, screen):
        self.assertEqual(self.update(), result, self.log)
        flash = self.read("flash")
        self.assertEqual(flash[:len(firmware)], firmware, self.log)
        self.assertEqual(flash[CAL_ADDR:], CALIBRATION, self.log)
        self.assertEqual(os.path.exists(self.path("firmware/artoo_4.1.0.bin")), queued, self.log)
        self.assertEqual(os.path.exists(self.path("firmware/loaded/artoo_4.1.0.bin")), not queued)
        self.assertEqual(self.read("screen"), screen, self.log)
        self.assertEqual(os.path.exists(self.path("log/updates/READY")), not queued)

    def test_update(self):
        self.check(0, NEW, False, "success")
        self.assertEqual(self.read("STM_VERSION"), "4.1.0\n")
        self.assertEqual(self.log.count("Verification OK"), 1)

    def test_already_running(self):
        self.set_flash(NEW)
        self.write("battery", "0")
        self.check(0, NEW, False, "success")
        self.assertNotIn("Verification", self.log)

    def test_bad_write_is_repeated(self):
        self.write("bad_writes", "2")
        self.check(0, NEW, False, "success")
        self.assertEqual(self.log.count("Verification FAILED"), 2, self.log)

    def test_write_always_bad(self):
        self.write("bad_writes", "99")
        self.assertEqual(self.update(), 1, self.log)
        self.assertEqual(self.log.count("Verification FAILED"), 5, self.log)
        self.assertTrue(os.path.exists(self.path("firmware/artoo_4.1.0.bin")))
        # the next start repairs it
        self.write("bad_writes", "0")
        self.check(0, NEW, False, "success")

    def test_low_battery(self):
        self.write("battery", "29")
        self.check(1, OLD, True, "failed")
        self.assertEqual(self.read("STM_VERSION"), "4.0.0\n")
        # updated once there is enough power
        self.write("battery", "30")
        self.check(0, NEW, False, "success")

    def test_no_battery(self):
        self.write("battery", "0")
        self.check(1, OLD, True, "failed")

    def test_battery_not_measured(self):
        self.write("battery", "65535")
        self.check(0, NEW, False, "success")

    def test_erased_stm32_is_repaired(self):
        self.set_flash("")
        self.write("battery", "0")
        self.check(0, NEW, False, "success")

    def test_cut_short_update_is_repaired(self):
        # The start of NEW is there, so this STM32 answers with its version.
        self.set_flash(NEW[:1024])
        self.write("firmware/artoo_update_unfinished", "")
        self.write("battery", "0")
        self.check(0, NEW, False, "success")
        self.assertFalse(os.path.exists(self.path("firmware/artoo_update_unfinished")))


FAKE_SERIAL = r'''
import os
import re
import struct

PARITY_EVEN = "E"
DIR = os.environ["FAKE_STM32"] + "/"
ACK = "\x79"


def load(name, default=""):
    return open(DIR + name, "rb").read() if os.path.exists(DIR + name) else default


def save(name, data):
    with open(DIR + name, "wb") as f:
        f.write(data)


class Serial:
    def __init__(self, port=None, baudrate=0, timeout=None, **kwargs):
        self.timeout = timeout
        self.rx = ""
        self.tx = ""
        self.cmd = None
        self.addr = None

    def close(self):
        pass

    def flushInput(self):
        self.tx = ""

    def flushOutput(self):
        pass

    def bootloader(self):
        return load("gpio/gpio45/value") == "1"

    def version(self):
        m = re.match("VERSION=(.*?);", load("flash"))
        return m and m.group(1)

    def read(self, n=1):
        if not self.bootloader() and self.version() and len(self.tx) < n:
            # 0xc0 and 0xdb in the gimbal values, to test the SLIP escapes
            self.tx += "\xc0\x0e\xdb\xdc\x01\xdb\xdd\x02" + struct.pack("<H", int(load("battery"))) + "\xc0"
        data, self.tx = self.tx[:n], self.tx[n:]
        return data

    def write(self, data):
        self.rx += data
        if self.bootloader():
            self.rom()
        else:
            self.artoo()

    def artoo(self):
        if not self.version():
            return
        for pkt in self.rx.split("\xc0"):
            if pkt == "\x03":
                self.tx += "\xc0\x03" + "u" * 12 + "\x03\x00" + self.version() + "\xc0"
            elif pkt[:1] == "\x12":
                save("screen", {"\x01": "success", "\x02": "failed"}[pkt[1]])
        self.rx = ""

    def rom(self):
        """The commands stm32loader.py uses, see ST's AN3155."""
        rx = self.rx
        if self.cmd is None:
            if rx == "\x7f":
                self.tx, self.rx = ACK, ""
            elif len(rx) == 2:
                self.rx = ""
                if rx[0] == "\x00":
                    self.tx += ACK + "\x01\x22\x43" + ACK
                elif rx[0] == "\x02":
                    self.tx += ACK + "\x01\x04\x14" + ACK
                else:
                    self.cmd, self.addr = rx[0], None
                    self.tx += ACK
            return
        flash = load("flash")
        if self.cmd == "\x43":  # erase
            if len(rx) == ord(rx[0]) + 3:
                size = (ord(rx[0]) + 1) * 2048
                save("flash", "\xff" * size + flash[size:])
                self.done()
        elif self.addr is None:
            if len(rx) == 5:
                self.addr = struct.unpack(">I", rx[:4])[0] - 0x08000000
                self.tx, self.rx = self.tx + ACK, ""
        elif self.cmd == "\x31":  # write
            if len(rx) == ord(rx[0]) + 3:
                data = rx[1:-1]
                bad = int(load("bad_writes", "0"))
                if bad > 0 and self.addr == 1024:
                    data = "\xaa" + data[1:]
                    save("bad_writes", str(bad - 1))
                save("flash", flash[:self.addr] + data + flash[self.addr + len(data):])
                self.done()
        elif self.cmd == "\x11" and len(rx) == 2:  # read
            self.tx += ACK + flash[self.addr:self.addr + ord(rx[0]) + 1]
            self.cmd, self.rx = None, ""

    def done(self):
        self.tx += ACK
        self.cmd, self.rx = None, ""
'''


if __name__ == "__main__":
    unittest.main()
