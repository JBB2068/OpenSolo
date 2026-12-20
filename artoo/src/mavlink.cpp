#include "mavlink.h"
#include "flightmanager.h"
#include "sologimbal.h"

mavlink_message_t Mavlink::currentMsg;
mavlink_status_t Mavlink::status;

/*
 * MAVLink1 / MAVLink2 (same policy as ArduPilot and sololink):
 * we send MAVLink1 until a MAVLink2 frame arrives from the Solo, then MAVLink2.
 * Solo software before 4.1.0 drops anything but MAVLink1 on its way to the
 * autopilot and never sends us MAVLink2, so with it we stay on MAVLink1.
 * The parser reads both versions either way.
 *
 * Runs from the init_array (see stm32/setup.cpp), before any message is sent.
 */
namespace {
struct StartOnMavlink1 {
    StartOnMavlink1() {
        mavlink_set_proto_version(MAVLINK_COMM_0, 1);
    }
} startOnMavlink1;
}

void Mavlink::onMavlinkData(const uint8_t *bytes, unsigned len)
{
    /*
     * A chunk of mavlink data has arrived.
     *
     * It may or may not contain a complete mavlink packet, so we maintain
     * a mavlink_message_t persistently to assemble packets as they arrive.
     */

    for (unsigned i = 0; i < len; ++i) {
        if (mavlink_parse_char(MAVLINK_COMM_0, bytes[i], &currentMsg, &status)) {

            // the Solo sent MAVLink2, so it takes MAVLink2 back
            if (currentMsg.magic == MAVLINK_STX && mavlink_get_proto_version(MAVLINK_COMM_0) == 1) {
                mavlink_set_proto_version(MAVLINK_COMM_0, 2);
            }

            if (msgIsFromPixhawk(currentMsg)) {
                FlightManager::instance.onPixhawkMavlinkMsg(&currentMsg);

            } else if (msgIsFromSoloLink(currentMsg)) {
                FlightManager::instance.onSoloMavlinkMsg(&currentMsg);

            } else if (msgIsFromSoloGimbal(currentMsg)) {
                SoloGimbal::instance.onMavlinkMsg(&currentMsg);
            }
        }
    }
}

void Mavlink::packetizeMsg(HostProtocol::Packet &p, const mavlink_message_t *msg)
{
    /*
     * Helper to pack a mavlink packet into a hostprotocol packet.
     *
     * More copying than would be ideal... maybe we implement our
     * own version of mavlink_msg_to_send_buffer() if this is a problem.
     */

    uint8_t mavlinkTxBuf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(mavlinkTxBuf, msg);

    p.delimitSlip();
    p.appendSlip(HostProtocol::Mavlink);
    p.appendSlip(mavlinkTxBuf, len);
    p.delimitSlip();
}
