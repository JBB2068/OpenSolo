#!/usr/bin/env python
"""
Check and update the gimbal through the autopilot's serial passthrough.

Why: since Copter 4.0 the autopilot makes the gimbal's serial port a private MAVLink channel.
It forwards to that port only messages addressed exactly to the gimbal, and it never forwards
anything the gimbal sends. The bootloader messages (DATA_TRANSMISSION_HANDSHAKE and
ENCAPSULATED_DATA) carry no target at all, so the old way of flashing the gimbal through the
autopilot's USB port cannot work on Copter 4.x, and the gimbal's replies don't come back either.

How: over the autopilot's telemetry port (the Solo's /dev/ttymxc1, SERIAL1) we set SERIAL_PASS1
(USB, SERIAL0) and SERIAL_PASS2 (the gimbal's port). The autopilot then copies bytes between its
USB port and the gimbal port, and we talk to the gimbal (or its bootloader) directly over USB.
When we are done we set SERIAL_PASS2 back to -1 over the telemetry port, which ends the
passthrough and also clears the value the autopilot saved. SERIAL_PASSTIMO is a safety net: if
this script dies, the autopilot ends the passthrough by itself after that many seconds without
USB traffic.

MAVLink: this works with MAVLink1 and MAVLink2 on either link, and with both the MAVLink1-only
pymavlink of Open Solo 4.0 and the MAVLink2 pymavlink of 4.1. We always send MAVLink1, which every
gimbal firmware and the autopilot accept. Received MAVLink2 frames of the few messages we read are
converted to MAVLink1 before pymavlink's v1.0 dialect decodes them, so the same code runs on both.

Flashing: same image preparation as firmware_loader.py, but the loader only finishes once the
bootloader has asked for the block after the last one (it has accepted every block), and only
then sends the exit handshake and waits for the bootloader's 0xFFFF reply.

Speed: the bootloader does not read its serial port while it handles what it has read, and it
stops reading at any pause of about 1 ms. The autopilot passes a block on with such pauses in it, so
a block sent in one go was often lost (up to 9 of 10 times), and every repeat costs 0.25 s. Blocks
are therefore sent in small pieces, with pauses long enough for the bootloader to keep up.
"""

import struct
import time

import serial
from pymavlink.dialects.v10 import ardupilotmega as mavlink

from firmware_helper import append_checksum, load_firmware

GIMBAL_COMPID = mavlink.MAV_COMP_ID_GIMBAL      # 154
USB_BAUD = 230400               # the autopilot sets the gimbal port to the baud the host opens
GCS_SYSID = 255
GCS_COMPID = 190                # MAV_COMP_ID_MISSIONPLANNER, as a ground station
SIZE_MAGIC = 0x42AA5542         # DATA_TRANSMISSION_HANDSHAKE.size: "reset into the bootloader"
EXIT_MAGIC_WIDTH = 0xFFFF       # bootloader reply: "starting the application"
ENCAPSULATED_DATA_FIELD = 253   # the MAVLink field is always 253 bytes
SERIAL_CONTROL_DATA_FIELD = 70  # likewise
SERIAL_CONTROL_SERIAL0 = 100    # SERIAL_CONTROL device number of the autopilot's SERIAL0

# How to send a block: (bytes per piece, seconds between pieces). flash() starts with the first and
# goes to the next one when a block doesn't get through; (0, 0) sends it in one go.
BLOCK_PACES = ((32, 0.008), (16, 0.008), (0, 0))
TRIES_PER_PACE = 3

# crc_extra and MAVLink1 payload length of every message this module reads
MSG_INFO = {
    mavlink.MAVLINK_MSG_ID_HEARTBEAT: (50, 9),
    mavlink.MAVLINK_MSG_ID_PARAM_VALUE: (220, 25),
    mavlink.MAVLINK_MSG_ID_COMMAND_ACK: (143, 3),
    mavlink.MAVLINK_MSG_ID_DATA_TRANSMISSION_HANDSHAKE: (29, 13),
    mavlink.MAVLINK_MSG_ID_GIMBAL_REPORT: (134, 42),
    mavlink.MAVLINK_MSG_ID_STATUSTEXT: (83, 51),
}


def x25crc(data, crc=0xFFFF):
    for b in bytearray(data):
        tmp = (b ^ crc) & 0xFF
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


class Log(object):
    def __init__(self, printer=None):
        self.printer = printer

    def __call__(self, text):
        if self.printer:
            self.printer(text)


class _Writer(object):
    """What pymavlink's MAVLink object writes its frames to."""
    def __init__(self, port):
        self.port = port
        self.piece = 0          # bytes per piece, 0 = everything in one go
        self.pause = 0

    def write(self, buf):
        piece = self.piece or len(buf)
        try:
            for i in range(0, len(buf), piece):
                self.port.write(buf[i:i + piece])
                time.sleep(self.pause)
        except serial.SerialTimeoutException:
            # seen on the bench: after a passthrough the autopilot's USB stopped taking data
            raise IOError("%s is not taking data" % self.port.port)


class Link(object):
    """A serial port that sends MAVLink1 and reads MAVLink1 and MAVLink2."""

    def __init__(self, dev, baud, rtscts=False, src_component=GCS_COMPID):
        # a write timeout, so a port that stops taking data fails instead of hanging forever
        self.port = serial.Serial(dev, baud, timeout=0.05, writeTimeout=2, rtscts=rtscts)
        self.writer = _Writer(self.port)
        self.mav = mavlink.MAVLink(self.writer, GCS_SYSID, src_component)
        self.mav.robust_parsing = True
        self.reset()

    def send_block(self, seq, data, pace):
        self.writer.piece, self.writer.pause = pace
        try:
            self.mav.encapsulated_data_send(seq, data)
        finally:
            self.writer.piece, self.writer.pause = 0, 0

    def set_baud(self, baud):
        self.port.baudrate = baud

    def reset(self):
        """Drop everything received so far and start the counters again."""
        try:
            self.port.reset_input_buffer()
        except AttributeError:
            self.port.flushInput()  # pyserial 2.x
        self.buf = bytearray()
        self.queue = []
        self.mavlink2_seen = False
        # what came in, for the log when nothing useful did
        self.bytes_in = 0
        self.first_bytes = bytearray()
        self.frames = {}
        self.decoded = {}
        self.texts = []

    def stats(self):
        return ("%d bytes in; decoded: %s; status texts: %s; frames seen (version sysid/compid "
                "#msgid): %s; first bytes: %s"
                % (self.bytes_in, self.decoded, self.texts, self.frames,
                   " ".join("%02x" % b for b in self.first_bytes)))

    def _count(self, version, sysid, compid, msgid):
        key = "v%d %d/%d #%d" % (version, sysid, compid, msgid)
        if key in self.frames or len(self.frames) < 40:
            self.frames[key] = self.frames.get(key, 0) + 1

    def close(self):
        try:
            self.port.close()
        except Exception:
            pass

    def flush_input(self):
        self.port.flushInput()
        self.buf = bytearray()
        self.queue = []

    def _decode_v1(self, frame):
        # Feed the whole, checked MAVLink1 frame to pymavlink's own parser. Calling decode()
        # directly doesn't work on the Solo: its pymavlink wants a bytearray there, and its
        # Python 2.7's struct.unpack refuses one.
        try:
            msg = self.mav.parse_char(bytes(frame))
        except Exception:
            msg = None
        if msg is None or msg.get_type() == "BAD_DATA":
            return None
        key = "%d/%d %s" % (msg.get_srcSystem(), msg.get_srcComponent(), msg.get_type())
        self.decoded[key] = self.decoded.get(key, 0) + 1
        if msg.get_type() == "STATUSTEXT" and len(self.texts) < 10:
            text = msg.text
            if not isinstance(text, str):
                text = text.decode("ascii", "replace")
            self.texts.append("%d/%d: %s" % (msg.get_srcSystem(), msg.get_srcComponent(),
                                             text.rstrip("\x00")))
        return msg

    def _parse(self):
        """Take whole frames off self.buf; decode the ones in MSG_INFO."""
        buf = self.buf
        while True:
            # find a start byte
            i = 0
            while i < len(buf) and buf[i] not in (0xFE, 0xFD):
                i += 1
            if i:
                del buf[:i]
            if len(buf) < 2:
                return
            stx, plen = buf[0], buf[1]
            if stx == 0xFE:
                total = plen + 8
                if len(buf) < total:
                    return
                msgid = buf[5]
                info = MSG_INFO.get(msgid)
                if info is not None:
                    self._count(1, buf[3], buf[4], msgid)
                if info is None:
                    # not a message we read: skip one byte (its length can't be trusted unchecked)
                    del buf[:1]
                    continue
                crc = x25crc(buf[1:6 + plen] + bytearray([info[0]]))
                if crc != (buf[6 + plen] | (buf[7 + plen] << 8)):
                    del buf[:1]
                    continue
                msg = self._decode_v1(buf[:total])
                del buf[:total]
                if msg is not None:
                    self.queue.append(msg)
            else:
                if len(buf) < 3:
                    return
                total = plen + 12 + (13 if buf[2] & 0x01 else 0)
                if len(buf) < total:
                    return
                msgid = buf[7] | (buf[8] << 8) | (buf[9] << 16)
                info = MSG_INFO.get(msgid)
                if info is not None:
                    self._count(2, buf[5], buf[6], msgid)
                if info is None:
                    del buf[:1]
                    continue
                crc = x25crc(buf[1:10 + plen] + bytearray([info[0]]))
                if crc != (buf[10 + plen] | (buf[11 + plen] << 8)):
                    del buf[:1]
                    continue
                # MAVLink2 -> MAVLink1: untrim the payload, rebuild header and checksum
                payload = buf[10:10 + plen][:info[1]]
                payload += bytearray(info[1] - len(payload))
                head = bytearray([0xFE, info[1], buf[4], buf[5], buf[6], msgid])
                crc = x25crc(head[1:] + payload + bytearray([info[0]]))
                frame = head + payload + bytearray([crc & 0xFF, crc >> 8])
                del buf[:total]
                self.mavlink2_seen = True
                msg = self._decode_v1(frame)
                if msg is not None:
                    self.queue.append(msg)

    def recv(self, timeout):
        """Return the next decoded message, or None after timeout seconds."""
        end = time.time() + timeout
        while True:
            if self.queue:
                return self.queue.pop(0)
            data = self.port.read(512)
            if data:
                self.bytes_in += len(data)
                if len(self.first_bytes) < 48:
                    self.first_bytes += bytearray(data)[:48 - len(self.first_bytes)]
                self.buf += bytearray(data)
                self._parse()
                if self.queue:
                    continue
            if time.time() >= end:
                return None

    def recv_match(self, match, timeout):
        end = time.time() + timeout
        while True:
            left = end - time.time()
            if left <= 0:
                return None
            msg = self.recv(left)
            if msg is not None and match(msg):
                return msg


def param_id(name):
    """Parameter name as pymavlink wants it (str on Python 2, bytes on Python 3)."""
    return name if str is bytes else name.encode("ascii")


def param_name(msg):
    name = msg.param_id
    if isinstance(name, bytes) and not isinstance(name, str):
        name = name.decode("ascii", "ignore")
    return name.split("\x00")[0]


# ---------------------------------------------------------------- autopilot (telemetry port)

def ap_param_get(ap, name, timeout=3):
    end = time.time() + timeout
    while time.time() < end:
        ap.mav.param_request_read_send(1, 1, param_id(name), -1)
        msg = ap.recv_match(lambda m: m.get_type() == "PARAM_VALUE" and m.get_srcComponent() == 1
                            and param_name(m) == name, 1)
        if msg is not None:
            return msg.param_value
    return None


def ap_param_set(ap, name, value, timeout=3):
    """Set an autopilot parameter; return the value it reports back, or None."""
    end = time.time() + timeout
    while time.time() < end:
        ap.mav.param_set_send(1, 1, param_id(name), float(value), mavlink.MAV_PARAM_TYPE_INT8)
        msg = ap.recv_match(lambda m: m.get_type() == "PARAM_VALUE" and m.get_srcComponent() == 1
                            and param_name(m) == name, 1)
        if msg is not None:
            return msg.param_value
    return None


class Passthrough(object):
    """Autopilot USB <-> gimbal port passthrough, set up and torn down over the telemetry port."""

    def __init__(self, ap, gimbal_serial=4, safety_timeout=60, log=None):
        self.ap = ap
        self.gimbal_serial = gimbal_serial
        self.safety_timeout = safety_timeout
        self.log = log or Log()
        self.saved_timeout = None
        self.active = False
        self.used = False  # a passthrough was set up at some point

    def start(self, link=None):
        """Turn the passthrough on, with the parameters sent over `link` (default: telemetry).

        On the bench (Copter 4.3) the passthrough only worked when it was set up over the USB
        link itself, as the gimbal tools always did; set up over telemetry, it timed out.
        """
        ap = link or self.ap
        comp = ap.mav.srcComponent
        ap.mav.srcComponent = GCS_COMPID
        try:
            return self._start(ap)
        finally:
            ap.mav.srcComponent = comp

    def _start(self, ap):
        timeout = ap_param_get(ap, "SERIAL_PASSTIMO")
        if timeout is None:
            self.log("autopilot has no SERIAL_PASSTIMO (no passthrough support?)")
            return False
        # Use a 60 s timeout for the session, and put the old value back afterwards. On the bench
        # (Copter 4.3) a passthrough with SERIAL_PASSTIMO = 15 twice never connected, while the
        # same steps with 60 worked. 0 (no timeout) is never used: a passthrough left over from
        # an interrupted run would then never end.
        if timeout != self.safety_timeout:
            self.saved_timeout = timeout
            if ap_param_set(ap, "SERIAL_PASSTIMO", self.safety_timeout) != self.safety_timeout:
                self.log("could not set SERIAL_PASSTIMO")
                return False
        if ap_param_set(ap, "SERIAL_PASS1", 0) != 0:
            self.log("could not set SERIAL_PASS1")
            self.stop()
            return False
        self.active = True
        self.used = True
        if ap_param_set(ap, "SERIAL_PASS2", self.gimbal_serial) != self.gimbal_serial:
            self.log("could not set SERIAL_PASS2")
            self.stop()
            return False
        # the autopilot takes over the ports one second after the parameter is set
        time.sleep(2)
        return True

    def stop(self):
        """End the passthrough and leave the autopilot's saved parameters as they were."""
        ok = True
        if self.active:
            if ap_param_set(self.ap, "SERIAL_PASS2", -1, timeout=6) != -1:
                self.log("could not set SERIAL_PASS2 back to -1; the autopilot ends the "
                         "passthrough by itself after SERIAL_PASSTIMO seconds")
                ok = False
            else:
                self.active = False
        if self.saved_timeout is not None:
            if ap_param_set(self.ap, "SERIAL_PASSTIMO", self.saved_timeout) == self.saved_timeout:
                self.saved_timeout = None
            else:
                self.log("could not restore SERIAL_PASSTIMO")
                ok = False
        return ok


def autopilot_armed(ap, timeout=5):
    """True/False from the autopilot's heartbeat, None if it sends none."""
    hb = ap.recv_match(lambda m: m.get_type() == "HEARTBEAT" and m.get_srcComponent() == 1, timeout)
    if hb is None:
        return None
    return bool(hb.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


class _Buffer(object):
    """Collects the frames a pymavlink MAVLink object writes."""
    def __init__(self):
        self.data = bytearray()

    def write(self, buf):
        self.data += bytearray(buf)


def send_gimbal_sysid(ap, gimbal_serial):
    """Give the gimbal its system id (GMB_SYSID = 1) in a MAVLink1 frame, which the autopilot
    writes to the gimbal's port as it is (SERIAL_CONTROL).

    A gimbal starts with system id 0 and the autopilot routes nothing to id 0. The autopilot gives
    it the id, but in MAVLink2 when the port's protocol is 2, and firmware 1.3.6 and older only
    read MAVLink1. The gimbal does not save the id."""
    frame = _Buffer()
    mavlink.MAVLink(frame, GCS_SYSID, GCS_COMPID).param_set_send(
        1, GIMBAL_COMPID, param_id("GMB_SYSID"), 1, mavlink.MAV_PARAM_TYPE_REAL32)
    data = list(frame.data)
    count = len(data)
    data.extend([0] * (SERIAL_CONTROL_DATA_FIELD - count))
    # no flags, timeout or baud: only write; don't lock the port or change its speed
    ap.mav.serial_control_send(SERIAL_CONTROL_SERIAL0 + gimbal_serial, 0, 0, 0, count, data)


def gimbal_version_via_autopilot(ap, gimbal_serial=4, timeout=20):
    """GMB_SWVER asked over the telemetry link (the autopilot routes it to the gimbal and the answer
    back), as "x.y.z", or None. Right after power-up the gimbal may still be starting, so keep
    asking for up to `timeout` seconds. A gimbal that doesn't answer the first requests may have no
    system id yet, so send it that too."""
    end = time.time() + timeout
    asked = 0
    while time.time() < end:
        if asked >= 3:
            send_gimbal_sysid(ap, gimbal_serial)
            time.sleep(0.2)     # until the autopilot has heard the gimbal with its new id
        asked += 1
        ap.mav.param_request_read_send(1, GIMBAL_COMPID, param_id("GMB_SWVER"), -1)
        msg = ap.recv_match(lambda m: m.get_type() == "PARAM_VALUE" and is_gimbal(m)
                            and param_name(m) == "GMB_SWVER", 1)
        if msg is not None:
            return version_from_param(msg.param_value)
    return None


def reboot_autopilot(ap, log=None):
    """Reboot the autopilot (only when disarmed) and wait until it sends heartbeats again."""
    log = log or Log()
    if autopilot_armed(ap) is not False:
        log("autopilot armed or silent, not rebooting it")
        return False
    log("rebooting the autopilot so it talks to the gimbal again")
    for _ in range(3):
        ap.mav.command_long_send(1, 1, mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0,
                                 1, 0, 0, 0, 0, 0, 0)
        ack = ap.recv_match(lambda m: m.get_type() == "COMMAND_ACK", 2)
        if ack is not None:
            break
    else:
        log("autopilot did not acknowledge the reboot")
        return False
    time.sleep(4)
    if autopilot_armed(ap, timeout=40) is None:
        log("autopilot not back after the reboot")
        return False
    log("autopilot back")
    return True


# ---------------------------------------------------------------- gimbal (USB, through passthrough)

def open_gimbal_link(usb_dev):
    # the gimbal tools have always sent as the gimbal's own component id
    return Link(usb_dev, USB_BAUD, src_component=GIMBAL_COMPID)


def is_gimbal(msg):
    return msg.get_srcComponent() == GIMBAL_COMPID


def version_from_param(value):
    b = struct.unpack("4b", struct.pack(">f", value))
    return "%d.%d.%d" % (b[0], b[1], b[2])


def probe(g, timeout=45):
    # 45 s: the gimbal firmware ignores requests while it sends its parameter list (~25 s)
    """Find out what the gimbal is running.

    Returns ("app", "x.y.z"), ("app", None) when the firmware is heard but doesn't answer the
    version request, ("bootloader", handshake message) or (None, None).
    """
    heard_app = False
    start = time.time()
    end = start + timeout
    while time.time() < end:
        # nothing at all from the port: no gimbal attached (a gimbal sends many messages a second,
        # its bootloader a handshake a second), so don't wait the full time
        if g.bytes_in == 0 and time.time() - start > 8:
            break
        # the heartbeat also keeps the passthrough alive
        g.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        g.mav.param_request_read_send(1, GIMBAL_COMPID, param_id("GMB_SWVER"), -1)
        t1 = time.time() + 1
        while time.time() < t1:
            msg = g.recv(t1 - time.time())
            if msg is None or not is_gimbal(msg):
                continue
            kind = msg.get_type()
            if kind == "DATA_TRANSMISSION_HANDSHAKE":
                return "bootloader", msg
            if kind == "PARAM_VALUE" and param_name(msg) == "GMB_SWVER":
                return "app", version_from_param(msg.param_value)
            # anything else from the gimbal (heartbeat, reports, other parameters) means its
            # firmware runs; the version may still come, e.g. in a parameter list it is sending
            heard_app = True
    if heard_app:
        return "app", None
    return None, None


def _handshake(g, timeout):
    return g.recv_match(lambda m: is_gimbal(m) and m.get_type() == "DATA_TRANSMISSION_HANDSHAKE",
                        timeout)


def flash(g, image_path, log=None, progress=None, quiet_limit=30):
    """Load a firmware file into the gimbal. Returns (True, new version or None) or (False, reason)."""
    log = log or Log()
    fw = load_firmware(image_path)
    binary, checksum = append_checksum(fw["binary"])

    h = _handshake(g, 3)
    if h is None or h.width == EXIT_MAGIC_WIDTH:
        # The firmware ignores all input while it sends its parameter list (which the autopilot
        # may have asked for just before the passthrough started; ~2 parameters a second), so
        # keep asking for up to a minute.
        log("asking the gimbal firmware to restart into its bootloader")
        end = time.time() + 60
        while time.time() < end:
            g.mav.data_transmission_handshake_send(mavlink.MAVLINK_TYPE_UINT16_T, SIZE_MAGIC,
                                                   0, 0, 0, 0, 0)
            h = _handshake(g, 2)
            if h is not None and h.width != EXIT_MAGIC_WIDTH:
                break
            h = None
    if h is None:
        return False, "no bootloader handshake"

    block = h.payload
    if block <= 0 or block > ENCAPSULATED_DATA_FIELD:
        return False, "bootloader asked for blocks of %d bytes" % block
    total = (len(binary) + block - 1) // block
    log("bootloader %d.%d, %d bytes in %d blocks of %d, checksum 0x%04X"
        % (h.height >> 8, h.height & 0xFF, len(binary), total, block, checksum))

    # Send each block the bootloader asks for. It erases the flash after block 0, which takes up to
    # 12 s with no handshakes; a heartbeat each quiet second keeps the passthrough alive (the
    # bootloader ignores heartbeats). We only finish once it asks for block number `total`.
    quiet = 0
    pace = 0
    last_seq, tries, repeats = None, 0, 0
    t0 = time.time()
    while True:
        if h is None:
            quiet += 1
            if quiet > quiet_limit:
                return False, "bootloader went quiet"
            g.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        elif h.width != EXIT_MAGIC_WIDTH:
            quiet = 0
            seq = h.width
            if seq >= total:
                break
            if seq == last_seq:
                repeats += 1
                tries += 1
                if tries >= TRIES_PER_PACE:
                    pace = (pace + 1) % len(BLOCK_PACES)
                    tries = 0
            else:
                last_seq, tries = seq, 0
            data = list(binary[seq * block:(seq + 1) * block])
            data.extend([0] * (ENCAPSULATED_DATA_FIELD - len(data)))
            g.send_block(seq, data, BLOCK_PACES[pace])
            if progress:
                progress(seq, total)
        h = _handshake(g, 1)
    log("all %d blocks accepted in %.0f s, %d repeats, last sent as %d bytes every %d ms"
        % (total, time.time() - t0, repeats, BLOCK_PACES[pace][0], BLOCK_PACES[pace][1] * 1000))

    # Ask the bootloader to start the application; it answers width 0xFFFF and resets.
    confirmed = False
    end = time.time() + 6
    while time.time() < end and not confirmed:
        g.mav.data_transmission_handshake_send(mavlink.MAVLINK_TYPE_UINT16_T, 0, 0, 0, 0, 0, 0)
        r = _handshake(g, 0.5)
        if r is not None and r.width == EXIT_MAGIC_WIDTH:
            confirmed = True
    if not confirmed:
        return False, "bootloader did not confirm the start of the application"

    time.sleep(2)
    state, info = probe(g, timeout=15)
    if state == "app":
        return True, info
    if state == "bootloader":
        return False, "gimbal restarted into its bootloader (image rejected)"
    return False, "no answer from the gimbal after the update"
