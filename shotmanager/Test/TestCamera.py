# Unit tests for camera
import math
import mock
import os
from os import sys, path
import unittest

import dronekit
from dronekit import LocationGlobalRelative
from pymavlink import mavutil
sys.path.append(os.path.realpath('..'))
import camera

class Attitude():
    def __init__( self,  yaw = 0.0 ):
        self.yaw = yaw

# mock vehicle for tests
class Vehicle():
    def __init__( self,  yaw = 0.0, pitch = None ):
        self.attitude = Attitude( yaw )
        self.mount_status = [ pitch, math.degrees( yaw ), 0.0 ]


class TestCameraYaw(unittest.TestCase):
    def testCameraGetYawZeroNoGimbal(self):
        """ retrieve yaw 0 from camera class (no gimbal) """
        v = Vehicle( yaw = 0.0 )
        self.assertEqual( camera.getYaw(v), 0.0 )

    def testCameraGetYaw90NoGimbal(self):
        """ retrieve yaw 90 from camera class (no gimbal) """
        v = Vehicle( yaw = math.radians(90.0) )
        self.assertEqual( camera.getYaw(v), 90.0 )

    def testCameraGetYawZeroWithGimbal(self):
        """ retrieve yaw 0 from camera class (gimbal) """
        v = Vehicle( yaw = 0.0, pitch = 35.2 )
        v.attitude.yaw = math.radians(13.0)
        #self.assertEqual( camera.getYaw(v), 0.0 )
        # for now, we are using vehicle yaw in all cases
        self.assertEqual( camera.getYaw(v), 13.0 )

    def testCameraGetYaw90WithGimbal(self):
        """ retrieve yaw 90 from camera class (gimbal) """
        v = Vehicle( yaw = math.radians(90.0), pitch = 78.3 )
        v.attitude.yaw = math.radians(13.0)
        #self.assertEqual( camera.getYaw(v), 90.0 )
        # for now, we are using vehicle yaw in all cases
        self.assertEqual( camera.getYaw(v), 13.0 )


class TestCameraPitch(unittest.TestCase):
    def testCameraGetPitchNoGimbal(self):
        """ retrieve pitch from camera class (no gimbal) """
        v = Vehicle()
        self.assertEqual( camera.getPitch(v), 0.0 )

    def testCameraGetPitch45(self):
        """ retrieve 45 pitch from camera class """
        v = Vehicle( pitch = 45.0 )
        self.assertEqual( camera.getPitch(v), 45.0 )

    def testCameraGetPitch70(self):
        """ retrieve 70 pitch from camera class """
        v = Vehicle( pitch = 70.0 )
        self.assertEqual( camera.getPitch(v), 70.0 )


class TestPointing(unittest.TestCase):
    """ Commands sent to point the camera, by what kind of gimbal reporting we have seen """
    def setUp(self):
        self.v = mock.create_autospec(dronekit.Vehicle)
        self.v.message_factory = mock.Mock()
        self.v.mount_status = [-20.0, 0.0, 0.0]
        self.v.send_mavlink.reset_mock()
        patcher = mock.patch('camera.gimbalManager', False)
        patcher.start()
        self.addCleanup(patcher.stop)

    def commands(self):
        """ (command, param1, param2, param3) of every COMMAND_LONG sent """
        calls = self.v.message_factory.command_long_encode.call_args_list
        return [(c[0][2],) + c[0][4:7] for c in calls]

    def testMountStatusGimbal(self):
        """ Older Copter: MOUNT_CONTROL tilts the camera and turns the vehicle """
        camera.pointCamera(self.v, -30.0, 90.0)
        self.v.message_factory.mount_control_encode.assert_called_with(0, 1, -3000.0, 0.0, 9000.0, 0)
        self.assertEqual(self.commands(), [])

    def testGimbalManager(self):
        """ Newer Copter: tilt in degrees, turn the vehicle separately with a 0-360 heading """
        camera.gimbalManager = True
        camera.pointCamera(self.v, -30.0, -90.0)
        self.assertEqual(self.commands(), [
            (mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, -30.0, 0, 0),
            (mavutil.mavlink.MAV_CMD_CONDITION_YAW, 270.0, 0, 0)])
        self.assertFalse(self.v.message_factory.mount_control_encode.called)

    def testNoGimbal(self):
        """ No gimbal: only turn the vehicle """
        self.v.mount_status = [None, None, None]
        camera.pointGimbal(self.v, -30.0, 90.0)
        self.assertFalse(self.v.send_mavlink.called)
        camera.pointCamera(self.v, -30.0, 90.0)
        self.assertEqual(self.commands(), [(mavutil.mavlink.MAV_CMD_CONDITION_YAW, 90.0, 0, 0)])

    def testGimbalAttitude(self):
        """ GIMBAL_DEVICE_ATTITUDE_STATUS is handed to DroneKit as MOUNT_STATUS """
        for pitch in (0.0, -45.0, -90.0):
            half = math.radians(pitch) / 2.0
            msg = mock.Mock(q = [math.cos(half), 0.0, math.sin(half), 0.0])
            camera.gimbalAttitudeCallback(self.v, 'GIMBAL_DEVICE_ATTITUDE_STATUS', msg)
            self.assertEqual(self.v.message_factory.mount_status_encode.call_args[0][2], pitch * 100)
        self.v.notify_message_listeners.assert_called_with('MOUNT_STATUS', mock.ANY)
        self.assertTrue(camera.gimbalManager)
