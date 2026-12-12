/**
 * @file    protocol.h
 * @brief   定界二进制协议帧解析引擎 (0xAA 0x55 | LEN | CMD | PAYLOAD | CRC16-CCITT)
 *
 * 帧结构 (Little-Endian，完全对齐 scripts/uart_stress_test.py)：
 *   +--------+--------+---------+---------+---------------+---------+---------+
 *   | SOF1   | SOF2   | LEN     | CMD     | PAYLOAD       | CRC16_L | CRC16_H |
 *   | 0xAA   | 0x55   | 1 Byte  | 1 Byte  | 1..128 Bytes  | 1 Byte  | 1 Byte  |
 *   +--------+--------+---------+---------+---------------+---------+---------+
 *   - CRC16-CCITT (poly=0x1021, init=0xFFFF) 覆盖 [LEN, CMD, PAYLOAD...]
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_SOF1             0xAAU
#define PROTO_SOF2             0x55U
#define PROTO_MAX_PAYLOAD_LEN  128U
#define PROTO_OVERHEAD_LEN     6U /* SOF1(1) + SOF2(1) + LEN(1) + CMD(1) + CRC16(2) */
#define PROTO_MIN_FRAME_LEN    (PROTO_OVERHEAD_LEN + 1U)
#define PROTO_MAX_FRAME_LEN    (PROTO_OVERHEAD_LEN + PROTO_MAX_PAYLOAD_LEN)

/* 命令字定义（支持压测回环、在线调参、HIL 硬件在环与后续黑匣子导出） */
#define PROTO_CMD_ECHO         0x01U /* 压测回环：校验通过后原样回传整帧 */
#define PROTO_CMD_SET_PID      0x02U /* 在线修改串级 PID 参数 (20B ctrl_pid_params_t -> 1B ACK) */
#define PROTO_CMD_GET_PID      0x03U /* 查询当前串级 PID 参数 (1B dummy -> 20B ctrl_pid_params_t) */
#define PROTO_CMD_DUMP_LOG     0x04U /* 后续扩展：导出 W25Q64 黑匣子日志 */
#define PROTO_CMD_SET_MODE     0x05U /* 切换运行模式 (1B: 0=REAL_IMU, 1=HIL_SIM, 2=SILENT -> 1B ACK) */
#define PROTO_CMD_HIL_STEP     0x06U /* HIL 确定性步进 (24B hil_step_req_t -> 24B hil_step_rsp_t) */
#define PROTO_CMD_ARM_CTL      0x07U /* 飞控安全状态机控制 (1B op: GET/ARM/DISARM/CLEAR -> 4B fc_arm_rsp_t) */
#define PROTO_CMD_FILTER_BENCH 0x08U /* 互补滤波 vs 二状态 Kalman 同台 DWT 实测 (16B -> 24B) */

typedef struct {
    uint32_t valid_frames;  /* 校验通过的合法帧总数 */
    uint32_t crc_errors;    /* CRC 校验失败次数 */
    uint32_t resync_bytes;  /* 帧头失步滑动丢弃的噪声字节数 */
} protocol_stats_t;

/**
 * @brief  计算 CRC16-CCITT (poly=0x1021, init=0xFFFF)
 */
uint16_t protocol_crc16_ccitt(const uint8_t *data, uint32_t len);

/**
 * @brief  从 uart_engine 接收 RingBuffer 中尽可能解出所有完整协议帧并分发处理
 * @note   内部通过 rb_peek + rb_read 实现抗断包、抗粘包与抗错位噪声自动重同步
 */
void protocol_process_rx(void);

/**
 * @brief  打包并经由非阻塞 TX DMA 发送一帧 CRC16-CCITT 二进制协议帧
 */
uint8_t protocol_send_frame(uint8_t cmd, const uint8_t *payload, uint8_t payload_len);

/**
 * @brief  获取协议解析统计信息
 */
void protocol_get_stats(protocol_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_H */
