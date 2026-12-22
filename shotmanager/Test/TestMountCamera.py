# Unit tests for mountCamera
import os
import sys
import unittest

from mock import Mock, patch
from pymavlink import mavutil

sys.path.append(os.path.realpath('..'))
import mountCamera
from sololink import btn_msg

START = mavutil.mavlink.MAV_CMD_VIDEO_START_CAPTURE
STOP = mavutil.mavlink.MAV_CMD_VIDEO_STOP_CAPTURE
ZOOM = mavutil.mavlink.MAV_CMD_SET_CAMERA_ZOOM


class MountCameraTest(unittest.TestCase):
    def setUp(self):
        self.params = {'CAM1_TYPE': 4, 'RC7_OPTION': 166}
        vehicle = Mock()
        vehicle.parameters.get = lambda name, wait_ready=True: self.params.get(name)
        self.camera = mountCamera.MountCamera(vehicle)
        self.camera.sendCommand = Mock()

        patcher = patch('mountCamera.monotonic.monotonic', lambda: self.now)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.now = 100.0

    def tick(self, seconds=0, wheel=1000, video=1000):
        self.now += seconds
        self.camera.update([1500, 1500, 1500, 1500, wheel, 1520, video, 500])

    def sent(self):
        return [c[0] for c in self.camera.sendCommand.call_args_list]


class TestVideo(MountCameraTest):
    def testStartStop(self):
        self.camera.recordVideo(True)
        self.camera.recordVideo(False)
        self.assertEqual(self.sent(), [(START,), (STOP,)])

    def testOtherCamera(self):
        """ Only a camera on the gimbal can record """
        self.params['CAM1_TYPE'] = 3
        self.camera.recordVideo(True)
        self.assertEqual(self.sent(), [])

    def testHoldWithoutSwitch(self):
        """ Channel 7 was low already, so the autopilot saw nothing """
        self.tick()
        self.camera.handlePauseHold(btn_msg.HoldRelease)
        self.tick(0.1)
        self.assertEqual(self.sent(), [])
        self.tick(0.5)
        self.tick(0.5)
        self.assertEqual(self.sent(), [(STOP,)])

    def testHoldWithSwitch(self):
        """ The autopilot acts on channel 7. A second start would stop it again """
        self.tick()
        self.camera.handlePauseHold(btn_msg.LongHold)
        self.tick(0.1, video=2000)
        self.tick(0.5, video=2000)
        self.assertEqual(self.sent(), [])

    def testChannelUsedForSomethingElse(self):
        self.params['RC7_OPTION'] = 19
        self.tick()
        self.camera.handlePauseHold(btn_msg.LongHold)
        self.tick(0.5)
        self.assertEqual(self.sent(), [])


class TestZoom(MountCameraTest):
    def testRange(self):
        for wheel in (1001, 1101, 1201):
            self.tick(1, wheel)
        self.assertEqual([s[2] for s in self.sent()], [0, 50, 100])

    def testSmallMoves(self):
        """ Ignore noise, but always reach the end """
        for wheel in (1198, 1199, 1198, 1201):
            self.tick(1, wheel)
        self.assertEqual([s[2] for s in self.sent()], [98.5, 100])

    def testRate(self):
        self.tick(1, 1001)
        self.tick(0.1, 1101)
        self.assertEqual(len(self.sent()), 1)
        self.tick(0.2, 1101)
        self.assertEqual(len(self.sent()), 2)

    def testOldController(self):
        self.tick(1, 1000)
        self.assertEqual(self.sent(), [])

    def testNoLink(self):
        self.camera.update(None)
        self.assertEqual(self.sent(), [])

    def testRetryAfterRefusal(self):
        """ The camera may still be starting up """
        self.tick(1, 1101)
        self.camera.ackCallback(None, 'COMMAND_ACK', Mock(command=ZOOM, result=mavutil.mavlink.MAV_RESULT_UNSUPPORTED))
        self.tick(1, 1101)
        self.assertEqual(len(self.sent()), 1)
        self.tick(5, 1101)
        self.assertEqual(len(self.sent()), 2)


if __name__ == '__main__':
    unittest.main()
