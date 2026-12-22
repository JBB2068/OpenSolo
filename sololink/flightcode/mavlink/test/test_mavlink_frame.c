/*
 * Host test for mavlink_frame.h against the generated MAVLink2 C library.
 * Build and run (Linux/WSL):  make -C sololink/flightcode/mavlink/test
 */
#include <stdio.h>
#include <string.h>
#include "../c_library/ardupilotmega/mavlink.h"
#include "../mavlink_frame.h"

static int failures;
#define CHECK(c)                                                                                   \
    do {                                                                                           \
        if (!(c)) {                                                                                \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                                    \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

static unsigned pack_heartbeat(uint8_t *buf, int v1)
{
    mavlink_message_t msg;
    mavlink_status_t *st = mavlink_get_channel_status(MAVLINK_COMM_1);
    if (v1)
        st->flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    else
        st->flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    mavlink_msg_heartbeat_pack_chan(1, 1, MAVLINK_COMM_1, &msg, MAV_TYPE_QUADROTOR,
                                    MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, MAV_STATE_ACTIVE);
    return mavlink_msg_to_send_buffer(buf, &msg);
}

/* Feed a buffer through mavlink_parse_char and count complete messages. */
static int parse_count(const uint8_t *buf, unsigned len, uint32_t *last_id)
{
    mavlink_message_t msg;
    mavlink_status_t status;
    int n = 0;
    memset(&status, 0, sizeof(status));
    for (unsigned i = 0; i < len; i++) {
        if (mavlink_frame_char_buffer(&msg, &status, buf[i], &msg, &status) == MAVLINK_FRAMING_OK) {
            n++;
            *last_id = msg.msgid;
        }
    }
    return n;
}

int main(void)
{
    uint8_t buf[3 * MAV_FRAME_MAX_LEN];
    unsigned len;

    /* v1 heartbeat */
    len = pack_heartbeat(buf, 1);
    CHECK(buf[0] == MAV_STX_V1);
    CHECK(mav_frame_len(buf, len) == len);
    CHECK(len == 9 + 8);
    CHECK(mav_frame_msgid(buf) == MAVLINK_MSG_ID_HEARTBEAT);
    CHECK(mav_frame_sysid(buf) == 1 && mav_frame_compid(buf) == 1);

    /* v2 heartbeat (payload trimming may shorten it) */
    len = pack_heartbeat(buf, 0);
    CHECK(buf[0] == MAV_STX_V2);
    CHECK(mav_frame_len(buf, len) == len);
    CHECK(mav_frame_msgid(buf) == MAVLINK_MSG_ID_HEARTBEAT);
    CHECK(mav_frame_sysid(buf) == 1 && mav_frame_compid(buf) == 1);

    /* v2-only message with a msgid above 255 (PROTOCOL_VERSION, 300) */
    {
        mavlink_message_t msg;
        mavlink_get_channel_status(MAVLINK_COMM_1)->flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
        mavlink_msg_protocol_version_pack_chan(7, 9, MAVLINK_COMM_1, &msg, 200, 100, 200, NULL,
                                               NULL);
        len = mavlink_msg_to_send_buffer(buf, &msg);
        CHECK(mav_frame_len(buf, len) == len);
        CHECK(mav_frame_msgid(buf) == MAVLINK_MSG_ID_PROTOCOL_VERSION);
        CHECK(MAVLINK_MSG_ID_PROTOCOL_VERSION > 255);
        CHECK(mav_frame_sysid(buf) == 7 && mav_frame_compid(buf) == 9);
        CHECK(mav_frame_seq(buf) == msg.seq);
    }

    /* signed v2 frame: set the signed flag and append a 13-byte signature by hand */
    len = pack_heartbeat(buf, 0);
    {
        unsigned plain = len;
        buf[2] |= MAV_IFLAG_SIGNED;
        memset(buf + plain, 0xAA, MAV_SIGNATURE_LEN);
        CHECK(mav_frame_len(buf, plain + MAV_SIGNATURE_LEN) == plain + MAV_SIGNATURE_LEN);
    }

    /* walking a mixed buffer: v1, v2, v1, as telem packets carry them back to back */
    {
        unsigned off = 0, count = 0, total;
        uint32_t id = 0;
        off += pack_heartbeat(buf + off, 1);
        off += pack_heartbeat(buf + off, 0);
        off += pack_heartbeat(buf + off, 1);
        total = off;
        off = 0;
        while (off < total) {
            unsigned fl = mav_frame_len(buf + off, total - off);
            CHECK(fl != 0);
            if (fl == 0)
                break;
            count++;
            off += fl;
        }
        CHECK(count == 3 && off == total);
        CHECK(parse_count(buf, total, &id) == 3 && id == MAVLINK_MSG_ID_HEARTBEAT);
    }

    /* not a frame */
    buf[0] = 0x55;
    CHECK(mav_frame_len(buf, 20) == 0);
    CHECK(!mav_is_stx(0x55) && mav_is_stx(0xFE) && mav_is_stx(0xFD));

    /* compat policy: start v1, switch on first v2 frame */
    {
        uint8_t v2frame[MAV_FRAME_MAX_LEN];
        mavlink_message_t msg;
        mav_compat_init(MAVLINK_COMM_0);
        CHECK(!mav_compat_sending_v2(MAVLINK_COMM_0));
        mavlink_msg_heartbeat_pack(1, 1, &msg, 0, 0, 0, 0, 0);
        mavlink_msg_to_send_buffer(buf, &msg);
        CHECK(buf[0] == MAV_STX_V1);
        pack_heartbeat(v2frame, 1);
        mav_compat_note_rx(v2frame, MAVLINK_COMM_0); /* a v1 frame does not switch */
        CHECK(!mav_compat_sending_v2(MAVLINK_COMM_0));
        pack_heartbeat(v2frame, 0);
        mav_compat_note_rx(v2frame, MAVLINK_COMM_0);
        CHECK(mav_compat_sending_v2(MAVLINK_COMM_0));
        mavlink_msg_heartbeat_pack(1, 1, &msg, 0, 0, 0, 0, 0);
        mavlink_msg_to_send_buffer(buf, &msg);
        CHECK(buf[0] == MAV_STX_V2);
    }

    printf(failures ? "%d failure(s)\n" : "all mavlink_frame tests passed\n", failures);
    return failures ? 1 : 0;
}
