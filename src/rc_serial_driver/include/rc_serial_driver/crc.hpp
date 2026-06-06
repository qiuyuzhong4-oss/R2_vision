#pragma once

#include <cstddef>
#include <cstdint>

#define CRC16_INIT 0xFFFF

namespace crc16 {

/**
 * @brief 计算 CRC16-CCITT 校验值
 * @param buf 数据缓冲区
 * @param len 数据长度
 * @param crc 初始值
 * @return CRC16 校验值
 */
uint16_t CRC16_Calc(const uint8_t *buf, size_t len, uint16_t crc);

/**
 * @brief 验证 CRC16 校验值（数据末尾包含2字节CRC）
 * @param buf 数据缓冲区（包含CRC）
 * @param len 总长度（包含CRC）
 * @return 校验是否通过
 */
bool CRC16_Verify(const uint8_t *buf, size_t len);

} // namespace crc16
