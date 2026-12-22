#
# Video and zoom for a camera the autopilot controls through its gimbal, such as a SIYI.
#
# A GoPro in the Solo gimbal is handled by GoProManager instead.
#

import monotonic
from pymavlink import mavutil

from sololink import btn_msg
import shotLogger

logger = shotLogger.logger

# Autopilot parameter values
CAM_TYPE_MOUNT = 4        # CAM1_TYPE: the camera belongs to the gimbal
RC_OPTION_VIDEO = 166     # RC7_OPTION: channel 7 starts and stops recording

# The controller reports the wheel between the preset buttons on channel 5, as
# ZOOM_WHEEL_MIN to ZOOM_WHEEL_MAX. An older controller always sends 1000 there.
# This has to match sololink/flightcode/stm32/RC.cpp.
ZOOM_CHANNEL = 4
ZOOM_WHEEL_MIN = 1001
ZOOM_WHEEL_MAX = 1201
ZOOM_STEP = 2             # percent the wheel has to move before we zoom
ZOOM_INTERVAL = 0.2       # seconds between zoom commands
ZOOM_RETRY = 5.0          # seconds to wait after a refusal (the camera is still starting)

# Holding Pause also makes the controller switch channel 7 (long hold is high)
VIDEO_CHANNEL = 6
PAUSE_SETTLE = 0.4        # seconds for the switched channel to reach us
PAUSE_WINDOW = 1.0        # a switch this recent belongs to the button event


class MountCamera():
    def __init__(self, vehicle):
        self.vehicle = vehicle

        # zoom wheel
        self.zoom = None              # last zoom sent, in percent
        self.nextZoomTime = 0

        # Pause button
        self.videoChannel = None      # last value of channel 7
        self.videoChannelTime = None  # when it last switched
        self.pauseRequest = None      # (start recording?, when to check it)

        vehicle.add_message_listener('COMMAND_ACK', self.ackCallback)

    def isFitted(self):
        return self.vehicle.parameters.get('CAM1_TYPE', wait_ready=False) == CAM_TYPE_MOUNT

    def recordVideo(self, start):
        '''Start or stop recording. The autopilot ignores a repeated start or stop.'''
        if not self.isFitted():
            return

        logger.log("[mount camera]: %s video" % ("Starting" if start else "Stopping"))
        if start:
            self.sendCommand(mavutil.mavlink.MAV_CMD_VIDEO_START_CAPTURE)
        else:
            self.sendCommand(mavutil.mavlink.MAV_CMD_VIDEO_STOP_CAPTURE)

    def handlePauseHold(self, event):
        '''Pause was held: a long hold starts recording, a shorter one stops it'''
        self.pauseRequest = (event == btn_msg.LongHold, monotonic.monotonic() + PAUSE_SETTLE)

    def update(self, channels):
        '''Call this on every tick with the controller's channels, or None without a link'''
        if channels is None or not self.isFitted():
            return

        now = monotonic.monotonic()
        self.updatePause(channels[VIDEO_CHANNEL], now)
        self.updateZoom(channels[ZOOM_CHANNEL], now)

    def updatePause(self, value, now):
        '''
        The autopilot records when channel 7 switches, but a Smart Shot starts
        recording without it. Holding Pause to stop then switches nothing, so
        we have to send that stop ourselves.
        '''
        if value != self.videoChannel:
            if self.videoChannel is not None:
                self.videoChannelTime = now
            self.videoChannel = value

        if self.pauseRequest is None or now < self.pauseRequest[1]:
            return

        start = self.pauseRequest[0]
        self.pauseRequest = None

        # the channel may be set up to do something else
        if self.vehicle.parameters.get('RC7_OPTION', wait_ready=False) != RC_OPTION_VIDEO:
            return

        # A second command this soon would toggle the recording back, because
        # the autopilot does not know the camera's new state yet
        if self.videoChannelTime is None or now - self.videoChannelTime > PAUSE_WINDOW:
            self.recordVideo(start)

    def updateZoom(self, value, now):
        '''The position of the wheel is the zoom: one end is wide, the other is full zoom'''
        if value < ZOOM_WHEEL_MIN or value > ZOOM_WHEEL_MAX or now < self.nextZoomTime:
            return

        zoom = 100.0 * (value - ZOOM_WHEEL_MIN) / (ZOOM_WHEEL_MAX - ZOOM_WHEEL_MIN)
        if self.zoom is not None:
            moved = abs(zoom - self.zoom)
            # always reach the ends of the range
            if moved < ZOOM_STEP and not (moved > 0 and zoom in (0, 100)):
                return

        self.zoom = zoom
        self.nextZoomTime = now + ZOOM_INTERVAL
        self.sendCommand(mavutil.mavlink.MAV_CMD_SET_CAMERA_ZOOM,
                         mavutil.mavlink.ZOOM_TYPE_RANGE, zoom)

    def ackCallback(self, vehicle, name, msg):
        if (msg.command == mavutil.mavlink.MAV_CMD_SET_CAMERA_ZOOM and
                msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED):
            # send the position of the wheel again later
            self.nextZoomTime = monotonic.monotonic() + ZOOM_RETRY
            self.zoom = None

    def sendCommand(self, command, param1=0, param2=0):
        '''For the video commands, param 1 is the camera (0 is the primary one)'''
        msg = self.vehicle.message_factory.command_long_encode(
            0, 1,    # target system, target component
            command, # command
            0,       # confirmation
            param1, param2,
            0, 0, 0, 0, 0  # params 3-7 (unused)
        )
        self.vehicle.send_mavlink(msg)
