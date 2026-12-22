# Functions to read and point the camera.
# These are factored out so we can handle things like whether we have a gimbal,
# and which gimbal messages the autopilot speaks, in one location

import math

from pymavlink import mavutil

import location_helpers
import shotLogger

logger = shotLogger.logger

# SET_POSITION_TARGET_GLOBAL_INT type_masks (a set bit means "ignore this field").
# On Copter 4.7 a position target without a yaw returns the heading to
# WP_YAW_BEHAVIOR, which cancels any earlier yaw command. Shots that care about
# heading must therefore put the yaw in every position target they send.
POS_VEL_MASK = 0b0000110111000000
POS_VEL_YAW_MASK = 0b0000100111000000

# True once the autopilot reports its gimbal with GIMBAL_DEVICE_ATTITUDE_STATUS.
# Copter 4.3+ sends that in place of MOUNT_STATUS, and Copter 4.7 also dropped
# the MOUNT_CONTROL message in favor of the gimbal manager commands.
gimbalManager = False


def trackGimbal( vehicle ):
    '''Keep vehicle.mount_status and vehicle.gimbal updated on Copter 4.3 and later'''
    vehicle.add_message_listener('GIMBAL_DEVICE_ATTITUDE_STATUS', gimbalAttitudeCallback)


def gimbalAttitudeCallback( vehicle, name, msg ):
    '''DroneKit only understands MOUNT_STATUS, so hand it the same angles in that form'''
    global gimbalManager

    if not gimbalManager:
        logger.log("[camera]: Gimbal detected.")
        gimbalManager = True

    q1, q2, q3, q4 = msg.q
    roll = math.atan2(2.0 * (q1 * q2 + q3 * q4), 1.0 - 2.0 * (q2 * q2 + q3 * q3))
    # rounding can push this just past +/-1 when the camera points straight down
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q1 * q3 - q4 * q2))))
    yaw = math.atan2(2.0 * (q1 * q4 + q2 * q3), 1.0 - 2.0 * (q3 * q3 + q4 * q4))

    mountStatus = vehicle.message_factory.mount_status_encode(
        0, 1,    # target system, target component
        int(round(math.degrees(pitch) * 100)),  # pitch, roll, yaw in centidegrees
        int(round(math.degrees(roll) * 100)),
        int(round(math.degrees(yaw) * 100))
    )
    vehicle.notify_message_listeners('MOUNT_STATUS', mountStatus)


def getYaw( vehicle ):
    # The gimbal has no usable yaw of its own, so the camera always faces the way the vehicle does
    return math.degrees( vehicle.attitude.yaw )


def getPitch( vehicle ):
    if vehicle.mount_status[0]:
        return vehicle.mount_status[0]
    else:
        return 0.0


def hasGimbal( vehicle ):
    return vehicle.mount_status[0] is not None


def setMountMode( vehicle, mode ):
    '''Select what points the gimbal (one of MAV_MOUNT_MODE_*)'''
    msg = vehicle.message_factory.command_long_encode(
        0, 1,    # target system, target component
        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONFIGURE, # command
        0,       # confirmation
        mode,    # param 1 - mount mode
        1, 1, 1, # params 2-4 - stabilize roll, pitch, yaw
        0, 0, 0  # params 5-7 (unused)
    )
    vehicle.send_mavlink(msg)


def releaseGimbal( vehicle ):
    '''Give gimbal control back to the tilt paddle'''
    setMountMode(vehicle, mavutil.mavlink.MAV_MOUNT_MODE_RC_TARGETING)


def pointGimbal( vehicle, pitch, yaw ):
    '''
    Tilt the camera. Pitch and yaw are in degrees.
    Only for shots that also put the yaw in their position targets. Without that
    the vehicle won't turn; use pointCamera instead.
    '''
    if not hasGimbal(vehicle):
        return

    if gimbalManager:
        msg = vehicle.message_factory.command_long_encode(
            0, 1,    # target system, target component
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, # command
            0,       # confirmation
            pitch,   # param 1 - pitch (degrees)
            0,       # param 2 - yaw relative to the vehicle, which does the turning
            0, 0,    # params 3-4 - pitch and yaw rate (not used)
            0, 0,    # param 5 - flags, param 6 (unused)
            0        # param 7 - gimbal id (0 is the primary gimbal)
        )
    else:
        # before Copter 4.3 this turns the vehicle too
        msg = vehicle.message_factory.mount_control_encode(
            0, 1,         # target system, target component
            pitch * 100,  # pitch in centidegrees
            0.0,          # roll not used
            yaw * 100,    # yaw in centidegrees
            0             # save position
        )
    vehicle.send_mavlink(msg)


def pointCamera( vehicle, pitch, yaw ):
    '''Tilt the camera and turn the vehicle. Pitch and yaw are in degrees.'''
    pointGimbal(vehicle, pitch, yaw)

    # MOUNT_CONTROL has already turned the vehicle
    if hasGimbal(vehicle) and not gimbalManager:
        return

    msg = vehicle.message_factory.command_long_encode(
        0, 1,    # target system, target component
        mavutil.mavlink.MAV_CMD_CONDITION_YAW, # command
        0,       # confirmation
        location_helpers.wrapTo360(yaw), # param 1 - target angle (0-360 degrees)
        0,       # param 2 - yaw speed (0 is the autopilot's own limit)
        0,       # param 3 - direction, shortest way round
        0,       # param 4 - absolute angle
        0, 0, 0  # params 5-7 (unused)
    )
    vehicle.send_mavlink(msg)
