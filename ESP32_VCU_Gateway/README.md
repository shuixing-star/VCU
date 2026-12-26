# ESP32 VCU Gateway

ESP32 companion firmware for the vehicle control unit.

## Responsibilities

- Host commands and terminal access
- CSV logging
- UBlox GPS on UART0 (`GPIO21` TX, `GPIO20` RX)
- MX RS485 protocol over the CAN485 bridge
- CAN command and telemetry gateway to the STM32F407 controller

The STM32F407 owns CRSF input interpretation, safety state, tracked-vehicle
mixing, target slew, speed synchronization, and traction motor commands.
The ESP32 gateway blocks direct transmission of the MX command pair and
the GreenControl extended request ID (0x0CFF0103).

## GreenControl 台架诊断

ESP32 接在 STM32 的 CAN1 上，速率 500 kbit/s。编译时保留仓库中的
`STM32F407` 和 `common` 目录。网关与 STM32 共用反馈解码，电机控制由 STM32 执行。

在 VESC Tool 终端输入 `vcu_gc_status`。此命令只读取缓存，不会发出控制请求。
单机诊断按下表核对。双机时此命令只显示 CAN1，CAN2 的右侧摘要见 `vcu_drive_status`。

| 输出 | 判断方法 |
| --- | --- |
| `request` | 看挡位、目标 rpm、手刹、脚刹和主动放电。转速模式另列限扭、限功率 |
| `last active request` | 上次非 OFF 请求和距今时间。回到 OFF 后仍保留，便于排查启动中断。此项仅说明总线上出现过该请求 |
| `MCU` | `ENABLE` 期间等 `ENABLED (1)`，`SPEED_ZERO` 期间等 `SPEED (2)` 或 `SPEED_LIMITED (4)`。随后检查实际转速 |
| `LIFE` | 信息 1 的 Byte 7。`WAIT` 等待首次正常递增，`OK` 已递增，`GAP` 重复或跳号，`TIMEOUT` 超过 50 ms 未正常递增。`repeats` 和 `jumps` 为网关本次上电的累计观测值 |
| `motor` / `bus` | 实际转速、扭矩、电机和控制器温度、母线电压电流、故障数与故障码 |
| `never` / `STALE` / `invalid DLC` | 未收到、数据过期、长度错误。请求和信息 1/2 按 50 ms，信息 3 按 300 ms 判断过期 |

如需比对字节，输入 `vcu_can_raw`，对照 [STM32 启动报文](../STM32F407/docs/greencontrol.md)。
网关按本机接收时间判断，丢帧情况可能与 STM32 不同。主机回归命令为
`python tests/test_greencontrol_gateway.py`。

## Current target

- MCU: ESP32-C3
- Hardware definition: `hw_xp_t`
- STM32 gateway CAN IDs: standard `0x680` through `0x686`
- CAN485 bridge default IDs: standard `0x101` request and `0x102` response

## Build

```powershell
idf.py -B build_k2 build
```

After the directory rename, ESP-IDF generates
`build_k2/ESP32_VCU_Gateway.bin`.
