/*
 * mavlink_frame.h - raw MAVLink frame helpers for sololink, MAVLink1 and MAVLink2.
 *
 * Several sololink programs walk raw byte buffers of MAVLink frames instead of
 * using mavlink_parse_char() (telem_forward, stm32 Telem, mavpkt, tlog). They used
 * to hard-code the MAVLink1 layout (0xFE start byte, length buf[1] + 8, msgid in
 * buf[5]). Use these helpers instead so both frame versions work.
 *
 *   v1: STX(0xFE) len seq sysid compid msgid               payload crc(2)
 *   v2: STX(0xFD) len incompat compat seq sysid compid msgid(3) payload crc(2) [signature(13)]
 *
 * Compatibility policy (same as ArduPilot): a program sends MAVLink1 until it
 * has heard a MAVLink2 frame from its peer, then it sends MAVLink2. Call
 * mav_compat_init() for every channel you pack messages on, and
 * mav_compat_note_rx() for each frame received from the peer.
 */
#ifndef SOLOLINK_MAVLINK_FRAME_H
#define SOLOLINK_MAVLINK_FRAME_H

#include <stdint.h>

#define MAV_STX_V1 0xFE
#define MAV_STX_V2 0xFD
#define MAV_V1_HEADER_LEN 6
#define MAV_V2_HEADER_LEN 10
#define MAV_CRC_LEN 2
#define MAV_SIGNATURE_LEN 13
#define MAV_IFLAG_SIGNED 0x01
/* Largest frame of either version: v2 header + 255 payload + crc + signature */
#define MAV_FRAME_MAX_LEN (MAV_V2_HEADER_LEN + 255 + MAV_CRC_LEN + MAV_SIGNATURE_LEN)

static inline int mav_is_stx(uint8_t b)
{
    return b == MAV_STX_V1 || b == MAV_STX_V2;
}

/* Bytes of header needed before mav_frame_len() can answer. */
static inline unsigned mav_header_len(const uint8_t *p)
{
    return p[0] == MAV_STX_V2 ? MAV_V2_HEADER_LEN : MAV_V1_HEADER_LEN;
}

/*
 * Total length of the frame starting at p, or 0 if p does not start a frame
 * or fewer than 3 bytes are available (v2 needs the incompat flags byte).
 */
static inline unsigned mav_frame_len(const uint8_t *p, unsigned avail)
{
    if (avail < 3)
        return 0;
    if (p[0] == MAV_STX_V1)
        return MAV_V1_HEADER_LEN + p[1] + MAV_CRC_LEN;
    if (p[0] == MAV_STX_V2)
        return MAV_V2_HEADER_LEN + p[1] + MAV_CRC_LEN +
               ((p[2] & MAV_IFLAG_SIGNED) ? MAV_SIGNATURE_LEN : 0);
    return 0;
}

/* Header fields; p must hold at least mav_header_len(p) bytes. */
static inline uint32_t mav_frame_msgid(const uint8_t *p)
{
    if (p[0] == MAV_STX_V2)
        return (uint32_t)p[7] | ((uint32_t)p[8] << 8) | ((uint32_t)p[9] << 16);
    return p[5];
}

static inline uint8_t mav_frame_seq(const uint8_t *p)
{
    return p[0] == MAV_STX_V2 ? p[4] : p[2];
}

static inline uint8_t mav_frame_sysid(const uint8_t *p)
{
    return p[0] == MAV_STX_V2 ? p[5] : p[3];
}

static inline uint8_t mav_frame_compid(const uint8_t *p)
{
    return p[0] == MAV_STX_V2 ? p[6] : p[4];
}

#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
/* Start a channel in MAVLink1 output mode. */
static inline void mav_compat_init(uint8_t chan)
{
    mavlink_get_channel_status((mavlink_channel_t)chan)->flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
}

/* A frame arrived from the peer: switch that channel to MAVLink2 output if it was v2. */
static inline void mav_compat_note_rx(const uint8_t *p, uint8_t tx_chan)
{
    if (p[0] == MAV_STX_V2)
        mavlink_get_channel_status((mavlink_channel_t)tx_chan)->flags &=
            ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
}

static inline int mav_compat_sending_v2(uint8_t chan)
{
    return !(mavlink_get_channel_status((mavlink_channel_t)chan)->flags &
             MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
}
#endif

#endif /* SOLOLINK_MAVLINK_FRAME_H */
