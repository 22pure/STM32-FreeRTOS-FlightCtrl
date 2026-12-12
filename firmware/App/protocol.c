/**
 * @file    protocol.c
 * @brief   基于 rb_peek / rb_read 的抗断包、抗粘包、抗错位噪声协议解析状态机
 */

#include "protocol.h"
#include "uart_engine.h"
#include "flight_ctrl.h"
#include "attitude.h"
#include "blackbox.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static volatile protocol_stats_t s_proto_stats = {0};

/* CRC16-CCITT (poly=0x1021) 256-entry lookup table stored in Flash (const) */
static const uint16_t s_crc16_table[256] = {
    0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
    0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU,
    0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
    0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU,
    0x2462U, 0x3443U, 0x0420U, 0x1401U, 0x64E6U, 0x74C7U, 0x44A4U, 0x5485U,
    0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
    0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U,
    0xB75BU, 0xA77AU, 0x9719U, 0x8738U, 0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU,
    0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
    0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU,
    0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U, 0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U,
    0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
    0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U,
    0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU, 0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U,
    0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
    0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U,
    0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU, 0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU,
    0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
    0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU,
    0x02B1U, 0x1290U, 0x22F3U, 0x32D2U, 0x4235U, 0x5214U, 0x6277U, 0x7256U,
    0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
    0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U,
    0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U, 0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU,
    0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
    0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU,
    0x5844U, 0x4865U, 0x7806U, 0x6827U, 0x18C0U, 0x08E1U, 0x3882U, 0x28A3U,
    0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
    0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U,
    0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU, 0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U,
    0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
    0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U,
    0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U, 0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U
};

uint16_t protocol_crc16_ccitt(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0U; i < len; i++) {
        uint8_t idx = (uint8_t)((crc >> 8U) ^ data[i]);
        crc = (uint16_t)((crc << 8U) ^ s_crc16_table[idx]);
    }
    return crc;
}

uint8_t protocol_send_frame(uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
    uint8_t tx_buf[PROTO_MAX_FRAME_LEN];
    if (payload == NULL || payload_len == 0U || payload_len > PROTO_MAX_PAYLOAD_LEN) {
        return 0U;
    }

    tx_buf[0] = PROTO_SOF1;
    tx_buf[1] = PROTO_SOF2;
    tx_buf[2] = payload_len;
    tx_buf[3] = cmd;
    memcpy(&tx_buf[4], payload, payload_len);

    uint16_t crc = protocol_crc16_ccitt(&tx_buf[2], (uint32_t)payload_len + 2U);
    tx_buf[4U + payload_len] = (uint8_t)(crc & 0xFFU);
    tx_buf[5U + payload_len] = (uint8_t)((crc >> 8U) & 0xFFU);

    return uart_engine_send_dma(tx_buf, (uint32_t)payload_len + PROTO_OVERHEAD_LEN,
                                pdMS_TO_TICKS(50)) ? 1U : 0U;
}

/* 合法帧业务分发口 */
static void handle_valid_frame(const uint8_t *frame, uint32_t frame_len)
{
    uint8_t payload_len = frame[2];
    uint8_t cmd         = frame[3];
    const uint8_t *payload = &frame[4];

    switch (cmd) {
        case PROTO_CMD_ECHO:
            /* 收到二进制压测帧时自动静默 ASCII 波形流，防止干扰回环校验 */
            if (flight_ctrl_get_mode() == CTRL_MODE_REAL_IMU) {
                flight_ctrl_set_mode(CTRL_MODE_SILENT);
            }
            (void)uart_engine_send_dma(frame, frame_len, pdMS_TO_TICKS(100));
            break;

        case PROTO_CMD_SET_MODE:
            if (payload_len == 1U && payload[0] <= (uint8_t)CTRL_MODE_SILENT) {
                flight_ctrl_set_mode((ctrl_mode_t)payload[0]);
                uint8_t ack = (uint8_t)flight_ctrl_get_mode();
                (void)protocol_send_frame(PROTO_CMD_SET_MODE, &ack, 1U);
            }
            break;

        case PROTO_CMD_SET_PID:
            if (payload_len == sizeof(ctrl_pid_params_t)) {
                ctrl_pid_params_t p;
                memcpy(&p, payload, sizeof(p));
                uint8_t ack = flight_ctrl_set_pid(&p) ? 0x00U : 0x01U;
                (void)protocol_send_frame(PROTO_CMD_SET_PID, &ack, 1U);
            }
            break;

        case PROTO_CMD_GET_PID: {
            ctrl_pid_params_t p;
            flight_ctrl_get_pid(&p);
            (void)protocol_send_frame(PROTO_CMD_GET_PID, (const uint8_t *)&p, (uint8_t)sizeof(p));
            break;
        }

        case PROTO_CMD_DUMP_LOG:
            if (flight_ctrl_get_mode() == CTRL_MODE_REAL_IMU) {
                flight_ctrl_set_mode(CTRL_MODE_SILENT);
            }
            blackbox_handle_cmd(payload, payload_len);
            break;

        case PROTO_CMD_HIL_STEP:
            if (payload_len == sizeof(hil_step_req_t)) {
                hil_step_req_t req;
                hil_step_rsp_t rsp;
                memcpy(&req, payload, sizeof(req));
                flight_ctrl_hil_step(&req, &rsp);
                uint16_t bb_flags = BB_FLAG_HIL_MODE;
                if (flight_ctrl_get_state() == FC_STATE_FAILSAFE) {
                    bb_flags |= BB_FLAG_FAILSAFE;
                }
                blackbox_push(req.target_deg, req.meas_angle, req.meas_rate,
                              rsp.u_cmd, (uint16_t)rsp.mcu_calc_us, bb_flags);
                (void)protocol_send_frame(PROTO_CMD_HIL_STEP, (const uint8_t *)&rsp, (uint8_t)sizeof(rsp));
            }
            break;

        case PROTO_CMD_ARM_CTL:
            if (payload_len >= 1U) {
                fc_arm_rsp_t rsp;
                bool ok = true;
                switch ((fc_arm_op_t)payload[0]) {
                    case FC_ARM_OP_GET_STATE:
                        ok = true;
                        break;
                    case FC_ARM_OP_ARM:
                        ok = flight_ctrl_arm();
                        break;
                    case FC_ARM_OP_DISARM:
                        ok = flight_ctrl_disarm();
                        break;
                    case FC_ARM_OP_CLEAR_FAULT:
                        ok = flight_ctrl_clear_fault();
                        break;
                    default:
                        ok = false;
                        break;
                }
                rsp.ok         = ok ? 1U : 0U;
                rsp.state      = (uint8_t)flight_ctrl_get_state();
                rsp.fault_code = (uint8_t)flight_ctrl_get_fault();
                rsp.mode       = (uint8_t)flight_ctrl_get_mode();
                (void)protocol_send_frame(PROTO_CMD_ARM_CTL, (const uint8_t *)&rsp, (uint8_t)sizeof(rsp));
            }
            break;

        case PROTO_CMD_FILTER_BENCH:
            if (payload_len == sizeof(filter_bench_req_t)) {
                filter_bench_req_t req;
                filter_bench_rsp_t rsp;
                memcpy(&req, payload, sizeof(req));
                attitude_filter_bench_step(&req, &rsp);
                (void)protocol_send_frame(PROTO_CMD_FILTER_BENCH, (const uint8_t *)&rsp, (uint8_t)sizeof(rsp));
            }
            break;

        default:
            /* 未知命令暂不回复 */
            break;
    }
}

void protocol_process_rx(void)
{
    uint8_t frame[PROTO_MAX_FRAME_LEN];

    while (uart_engine_rx_available() >= PROTO_MIN_FRAME_LEN) {
        /* 1. 用 rb_peek 偷看前 3 字节 [SOF1, SOF2, LEN]，绝不提前消费 */
        uint8_t hdr[3];
        if (uart_engine_rx_peek(hdr, sizeof(hdr)) < sizeof(hdr)) {
            break;
        }

        /* 2. 抗错位噪声：帧头不匹配则丢弃 1 字节，向右滑动重同步 */
        if (hdr[0] != PROTO_SOF1 || hdr[1] != PROTO_SOF2) {
            uint8_t dummy;
            (void)uart_engine_rx_read(&dummy, 1U);
            s_proto_stats.resync_bytes++;
            continue;
        }

        /* 3. 校验 LEN 合法性 (1..128)：越界说明撞上假帧头，仅丢弃 1 字节继续找 */
        uint8_t payload_len = hdr[2];
        if (payload_len == 0U || payload_len > PROTO_MAX_PAYLOAD_LEN) {
            uint8_t dummy;
            (void)uart_engine_rx_read(&dummy, 1U);
            s_proto_stats.resync_bytes++;
            continue;
        }

        /* 4. 抗断包：整帧还没收全，保留数据在 RingBuffer 中直接退出，等下次 DMA+IDLE 补齐 */
        uint32_t frame_len = (uint32_t)payload_len + PROTO_OVERHEAD_LEN;
        if (uart_engine_rx_available() < frame_len) {
            break;
        }

        /* 5. 先 peek 出整帧做 CRC16 校验（防止假帧头导致误吞后面真正的有效帧） */
        if (uart_engine_rx_peek(frame, frame_len) < frame_len) {
            break;
        }

        uint16_t rx_crc   = (uint16_t)frame[frame_len - 2U] |
                            (uint16_t)((uint16_t)frame[frame_len - 1U] << 8U);
        uint16_t calc_crc = protocol_crc16_ccitt(&frame[2], (uint32_t)payload_len + 2U);

        if (rx_crc != calc_crc) {
            uint8_t dummy;
            (void)uart_engine_rx_read(&dummy, 1U);
            s_proto_stats.crc_errors++;
            continue;
        }

        /* CRC valid: consume frame and dispatch */
        (void)uart_engine_rx_read(frame, frame_len);
        s_proto_stats.valid_frames++;
        handle_valid_frame(frame, frame_len);
    }
}

void protocol_get_stats(protocol_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *out_stats = s_proto_stats;
    taskEXIT_CRITICAL();
}
