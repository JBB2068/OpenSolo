#!/usr/bin/env python
from __future__ import print_function

import subprocess, sys, os, time, glob, argparse, clock, signal, ConfigParser
from re import search
from json import loads
SELECT_GPIO = "21"
ENABLE_GPIO = "19"

firmware_ext = "ax"
version_file = "/AXON_VERSION"
# Present while a flash is running. If it is still there at boot, the last update was cut short and
# the gimbal may be stuck in its bootloader, where only the passthrough can reach it.
updating_file = "/AXON_UPDATING"
SOLO_MOUNT_TYPE = 2  # ArduPilot MNT1_TYPE / MNT_TYPE for the 3DR Solo gimbal
sololink_conf = "/etc/sololink.conf"

# The whole check and update must finish in this many seconds. A gimbal stuck in its bootloader
# used to keep the old loader waiting forever, so the Solo never finished booting.
OVERALL_TIMEOUT = 1200  # an update takes about 75 s, but took 10 minutes when most blocks were lost

def setGPIODir(gpio, direction):
    dir_fd = open("/sys/class/gpio/gpio"+str(gpio)+"/direction", "w")
    dir_fd.write(direction)
    dir_fd.close()

def openGPIO(gpio):
    # Check and see if the GPIO is already exported
    if not os.path.isdir("/sys/class/gpio/gpio"+str(gpio)):
        # Otherwise export it
        exp_fd = open("/sys/class/gpio/export", "w")
        exp_fd.write(gpio)
        exp_fd.close()

    setGPIODir(gpio, "out");

def closeGPIO(gpio):
    unexp_fd = open("/sys/class/gpio/unexport", "w")
    unexp_fd.write(gpio)
    unexp_fd.close()

def setGPIO(gpio, value):
    val_fd = open("/sys/class/gpio/gpio"+str(gpio)+"/value", "w")
    val_fd.write(value)
    val_fd.close()

def openSetClose(gpio, value):
    openGPIO(gpio)
    setGPIO(gpio, value)
    closeGPIO(gpio)

def writeVerFile(AxonVersion, AxonRelease):
    verFile = open(version_file,"w")
    verFile.write(AxonVersion + '\n')
    verFile.write(AxonRelease + '\n')
    verFile.close()

def removeVerFile():
    try:
        os.remove(version_file)
    except Exception:
        pass

def setUpdating(on):
    try:
        if on:
            with open(updating_file, "w") as f:
                f.write("%d\n" % time.time())
        elif os.path.exists(updating_file):
            os.remove(updating_file)
    except Exception as e:
        print("cannot %s %s: %s" % ("write" if on else "remove", updating_file, e))

cleanup_actions = []

def disconnectAndExit():
    for action in reversed(cleanup_actions):
        try:
            action()
        except Exception as e:
            print("cleanup failed: %s" % e)
    del cleanup_actions[:]
    openSetClose(ENABLE_GPIO, "1") # disable
    openSetClose(SELECT_GPIO, "0") # uninit
    os.system("echo none > /sys/class/leds/user2/trigger")
    sys.exit()

def overallTimeout(signum, frame):
    print("Gimbal update took longer than %d s, giving up" % OVERALL_TIMEOUT)
    disconnectAndExit()

# return a matching file, or None
def glob_file(pattern):
    files = glob.glob(pattern)
    if len(files) == 0:
        return None
    elif len(files) > 1:
        print("more than one matching filename (%s)" % str(files))
    return files[0]


dev_pattern_usb = "/dev/serial/by-id/usb*"

# return device name or None
def create_usb_serial(timeout=2):
    openSetClose(SELECT_GPIO, "1") # init
    openSetClose(ENABLE_GPIO, "0") # enable
    start_us = clock.gettime_us(clock.CLOCK_MONOTONIC)
    now_us = start_us
    timeout_us = timeout * 1000000
    while glob_file(dev_pattern_usb) is None and (now_us - start_us) < timeout_us:
        now_us = clock.gettime_us(clock.CLOCK_MONOTONIC)
        time.sleep(0.001)
    end_us = clock.gettime_us(clock.CLOCK_MONOTONIC)
    dev_name = glob_file(dev_pattern_usb)
    return dev_name

def versionTuple(text):
    """"1.4.0" -> (1, 4, 0); None if it isn't a version."""
    try:
        return tuple(int(x) for x in str(text).split(".")[:3])
    except Exception:
        return None

def needsUpdate(current, available, forced):
    """Update when forced, when the version is unknown, or when the gimbal runs an older version
    than the file in /firmware (so every gimbal below 1.4.0 gets the MAVLink2 firmware). A gimbal
    running a newer version is left alone; pass a file on the command line to downgrade."""
    if forced:
        return True
    cur, avail = versionTuple(current), versionTuple(available)
    if cur is None or avail is None:
        return True
    if cur > avail:
        print("Gimbal runs %s, newer than %s in /firmware: not downgrading" % (current, available))
    return cur < avail

def solo_config():
    config = ConfigParser.SafeConfigParser()
    config.optionxform = str
    config.read(sololink_conf)
    def get(name, default=None):
        try:
            return config.get("solo", name)
        except Exception:
            return default
    return get

# ---------------------------------------------------------------- passthrough update (Copter 4.x)

def passthroughUpdate(pixhawk_usb, latest, AxonVersion, AxonRelease, forced, search=False):
    """Check and, if needed, update the gimbal through the autopilot's serial passthrough.

    Returns True when it finished (whatever the outcome), False when the passthrough could not be
    set up, so the caller can fall back to the old way."""
    sys.path.insert(0, "/usr/bin/gimbal")
    import gimbal_passthrough as gp

    get = solo_config()
    telem_dev = get("telemDev")
    try:
        telem_baud = int(get("telemBaud"))
    except Exception:
        telem_baud = None
    rtscts = str(get("telemFlow", "True")).lower() in ("true", "1", "yes", "on")
    try:
        gimbal_serial = int(get("gimbalSerial", "4"))
    except Exception:
        gimbal_serial = 4
    if telem_dev is None or telem_baud is None:
        print("telemDev / telemBaud missing from %s" % sololink_conf)
        return False

    try:
        ap = gp.Link(telem_dev, telem_baud, rtscts=rtscts)
    except Exception as e:
        print("Cannot open %s: %s" % (telem_dev, e))
        return False
    cleanup_actions.append(ap.close)

    armed = gp.autopilot_armed(ap)
    if armed is None:
        print("No heartbeat from the autopilot on %s" % telem_dev)
        return False
    if armed:
        print("Autopilot is armed, not touching the gimbal")
        return True

    # Only a 3DR Solo gimbal (mount type 2) on a MAVLink port is ours to check. With no mount, or
    # another gimbal such as a SIYI (its own mount type and serial protocol), leave it alone.
    mount_type = gp.ap_param_get(ap, "MNT1_TYPE")
    if mount_type is None:
        mount_type = gp.ap_param_get(ap, "MNT_TYPE")  # before Copter 4.2
    if mount_type is None or int(mount_type) != SOLO_MOUNT_TYPE:
        print("No Solo gimbal configured on the autopilot (mount type %s), nothing to do"
              % (None if mount_type is None else int(mount_type)))
        removeVerFile()
        return True
    protocol = gp.ap_param_get(ap, "SERIAL%d_PROTOCOL" % gimbal_serial)
    if protocol is None or int(protocol) not in (1, 2):
        print("SERIAL%d is not a MAVLink port (protocol %s), not touching it"
              % (gimbal_serial, None if protocol is None else int(protocol)))
        removeVerFile()
        return True

    # Ask the gimbal its version over telemetry first: the autopilot routes that request to the
    # gimbal and its answer back. Only an update (or a gimbal that doesn't answer) needs the
    # passthrough, and with it the autopilot reboot afterwards.
    semver = gp.gimbal_version_via_autopilot(ap, gimbal_serial)
    if semver is not None:
        print("Current gimbal software version %s (asked through the autopilot)" % semver)
        if not needsUpdate(semver, AxonVersion, forced):
            print("Gimbal firmware is current, not updating.")
            writeVerFile(AxonVersion, AxonRelease)
            return True
    else:
        # No answer: usually no gimbal is attached, or it isn't a Solo gimbal (e.g. a SIYI with the
        # mount type left at 2). Searching through the passthrough costs most of a minute at every
        # boot, so do it only when a gimbal may be stuck in its bootloader: the last flash was cut
        # short, or someone asked (a firmware file or --search on the command line).
        stuck = os.path.exists(updating_file)
        if not (forced or search or stuck):
            print("No gimbal answered through the autopilot, nothing to do. If a Solo gimbal is "
                  "attached but not working, run: loadGimbal.py --search")
            removeVerFile()
            return True
        if stuck:
            print("The last gimbal update did not finish; looking for the gimbal's bootloader")
        print("The gimbal did not answer through the autopilot; checking through the passthrough")

    passthrough =gp.Passthrough(ap, gimbal_serial=gimbal_serial, log=lambda t: print(t))

    # On the bench (Copter 4.3) the autopilot stopped talking to the gimbal after a passthrough
    # (and its USB went dead) until it rebooted: the gimbal then held level but ignored pitch.
    # So once a passthrough has run, reboot the autopilot at the end. Registered before the
    # passthrough's own cleanup, so it runs after it.
    found = [False]  # a gimbal answered through the passthrough

    def reboot_if_used():
        # with no gimbal on the port there is no gimbal link to restore, so no reboot
        if passthrough.used and found[0]:
            gp.reboot_autopilot(ap, log=lambda t: print(t))
    cleanup_actions.append(reboot_if_used)

    # registered first, so it runs after the gimbal link is closed
    cleanup_actions.append(passthrough.stop)

    # Open USB at the gimbal's baud before the passthrough starts: the autopilot gives the gimbal
    # port the baud the host has set on USB at that moment.
    g = gp.open_gimbal_link(pixhawk_usb)
    cleanup_actions.append(g.close)

    # set it up over USB itself (what works on Copter 4.3), else over telemetry
    if not (passthrough.start(g) or passthrough.start()):
        print("Could not set up the autopilot's serial passthrough")
        return False
    print("Autopilot passthrough USB <-> SERIAL%d on" % gimbal_serial)
    # The autopilot gives the gimbal port the USB baud only when the host changes it, so change it
    # now: on the bench the gimbal port otherwise stayed at another baud (only garbage came back).
    g.set_baud(57600)
    time.sleep(0.2)
    g.set_baud(gp.USB_BAUD)
    time.sleep(0.5)
    # forget what the autopilot itself sent on USB before the passthrough took over
    g.reset()

    state, info = gp.probe(g)
    print("From the gimbal port: %s" % g.stats())
    if state is None:
        print("No gimbal found")
        removeVerFile()
        setUpdating(False)  # nothing there to recover; don't search again at every boot
        return True
    found[0] = True
    if state == "bootloader":
        print("Gimbal is in its bootloader")
        semver = None
    else:
        semver = info
        print("Current gimbal software version %s" % semver)
        if g.mavlink2_seen:
            print("Gimbal is talking MAVLink2")
        if not needsUpdate(semver, AxonVersion, forced):
            print("Gimbal firmware is current, not updating.")
            writeVerFile(AxonVersion, AxonRelease)
            setUpdating(False)
            return True

    print("Loading file %s" % os.path.abspath(latest))
    setUpdating(True)
    shown = set()
    def progress(seq, total):
        # the bootloader often asks for a block more than once; show each step once
        if seq % 25 == 0 and seq not in shown:
            shown.add(seq)
            print("  block %d / %d" % (seq, total))
    ok, info = gp.flash(g, latest, log=lambda t: print(t), progress=progress)
    if ok:
        print("Succesfully updated the gimbal, now running %s" % info)
        writeVerFile(AxonVersion, AxonRelease)
        setUpdating(False)
    else:
        print("Unable to update the gimbal: %s" % info)
        removeVerFile()
    return True

# ---------------------------------------------------------------- the old way (Copter 3.x)

def legacyUpdate(pixhawk_usb, latest, AxonVersion, AxonRelease, forced):
    semver = "unknown"
    try:
        output = subprocess.check_output(["/usr/bin/gimbal_setup", "--port=%s" % pixhawk_usb])
        print(output.strip())
        version = search(r"v(\d+.\d+.\d+)", output)
        if version:
            semver = version.group(1)
    except Exception:
        print("Failed to find an attached gimbal, exiting")
        removeVerFile()
        return

    print("Current gimbal software version %s" % semver)

    # Quit early if the gimbal version is the latest (unless called directly with a firmware)
    if not needsUpdate(semver, AxonVersion, forced):
        print("Gimbal firmware is current, not updating.")
        writeVerFile(AxonVersion, AxonRelease)
        return

    print("Loading file %s" % (os.path.abspath(latest)))
    ret = subprocess.call(["/usr/bin/gimbal_setup", "--port=%s" % pixhawk_usb, latest])
    if ret != 0:
        print("Unable to update the gimbal, closing")
    else:
        print("Succesfully updated the gimbal")
        writeVerFile(AxonVersion, AxonRelease)


# ---------------------------------------------------------------- main

print("Gimbal update startup script v2.0.0")

parser = argparse.ArgumentParser()
parser.add_argument("file_specified", nargs='?')
parser.add_argument("--legacy", action="store_true",
                    help="use the old loader through the autopilot (Copter 3.x)")
parser.add_argument("--search", action="store_true",
                    help="if the gimbal doesn't answer through the autopilot, look for it (and its "
                         "bootloader) through the serial passthrough")
args = parser.parse_args()

if args.file_specified and not os.path.isfile(args.file_specified):
    print("File \"%s\" not found" % (args.file_specified))
    sys.exit()

if args.file_specified:
    latest = args.file_specified
else:
    # See what versions we have, sorted by file timestamp
    files = sorted(glob.glob('/firmware/*.%s' % firmware_ext), key=os.path.getmtime)
    if not files:
        print("No Gimbal firmware available for update.")
        sys.exit()

    # Pop the first (newest) firmware from the array
    latest = files[-1]

    # Cleanup old firmwares
    if len(files) > 1:
        for i in range(len(files) - 1):
            print("Removing old firmware: %s" % files[i])
            os.remove(files[i])

# Get the versions from px4 json
latest_json = loads(open(latest).read())
AxonVersion = latest_json['version']
AxonRelease = latest_json['release']

signal.signal(signal.SIGALRM, overallTimeout)
signal.alarm(OVERALL_TIMEOUT)

# Set the LED to a blink pattern so the user knows we're updating
os.system("echo timer > /sys/class/leds/user2/trigger")
os.system("echo 1000 > /sys/class/leds/user2/delay_on")
os.system("echo 100 > /sys/class/leds/user2/delay_off")

pixhawk_usb = create_usb_serial()
if pixhawk_usb is None:
    print("No pixhawk found on USB. Exiting.")
    disconnectAndExit()
else:
    print("Pixhawk found on USB")

forced = bool(args.file_specified)
done = False
if not args.legacy:
    try:
        done = passthroughUpdate(pixhawk_usb, latest, AxonVersion, AxonRelease, forced,
                                 search=args.search)
    except Exception as e:
        print("Passthrough update failed: %s" % e)
        done = True    # don't try the old way on a half-finished passthrough session
if not done:
    print("Using the old loader through the autopilot")
    legacyUpdate(pixhawk_usb, latest, AxonVersion, AxonRelease, forced)

disconnectAndExit()
