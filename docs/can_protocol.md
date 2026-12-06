# CAN 软件协议练习（方案 B：1 字节位掩码 + 2 帧短报文）

日期：2026-12-04 更新。状态：**编解码核心已验收通过（`can_protocol_demo` 21/21 PASS，PC/ARM 编译 0 警告）**。

本练习聚焦 **经典 CAN 2.0A 帧设计、定点数缩放、位掩码打包/解包与严格输入校验**。与硬件控制器/收发器解耦，先在主机端以 C11 `-Wall -Wextra -Wpedantic` 完成纯软件协议层验收（对应 [project_scope.md](project_scope.md) 中的 `V1-N01`）。

---

## 一、CAN 标准 ID 分配表（优先级从高到低）

`std_id = 基址 + node_id`，允许节点号 `node_id ∈ [1, 15]`（覆盖 11 位标准帧 `0x000..0x7FF`）。数值越小，总线仲裁优先级越高。

| 方向 | 报文 | 基址 | 实际 ID 示例 (`node=1`) | DLC | 载荷布局（小端字节序） |
| --- | --- | --- | --- | ---: | --- |
| PC → MCU | `STOP` | `0x100` | `0x101` | 1 | `[0]=seq` |
| PC → MCU | `SET_POSITION` | `0x110` | `0x111` | 5 | `[0]=seq`, `[1..4]=target_mrad (int32_t LE)` |
| PC → MCU | `START` | `0x120` | `0x121` | 1 | `[0]=seq` |
| PC → MCU | `CLEAR_FAULT` | `0x130` | `0x131` | 1 | `[0]=seq` |
| PC → MCU | `HEARTBEAT` | `0x140` | `0x141` | 1 | `[0]=seq` |
| PC → MCU | `GET_STATUS` | `0x150` | `0x151` | 1 | `[0]=seq` |
| MCU → PC | `ACK`（已提供） | `0x180` | `0x181` | 3 | `[0]=seq`, `[1]=cmd`, `[2]=ack_status` |
| MCU → PC | `STATUS_1` | `0x190` | `0x191` | 8 | `[0]=seq`, `[1]=status_bits`, `[2..5]=pos_mrad (int32 LE)`, `[6..7]=speed_mrad_s (int16 LE)` |
| MCU → PC | `STATUS_2` | `0x1A0` | `0x1A1` | 8 | `[0..3]=target_mrad (int32 LE)`, `[4..5]=v_req_mv (int16 LE)`, `[6..7]=v_app_mv (int16 LE)` |

---

## 二、`status_bits` 1 字节位掩码布局

```text
bit 7..6 : 保留位（必须为 0，CAN_STATUS_RESERVED_MASK = 0xC0）
bit 5    : feedback_valid（1=有效，0=无效，CAN_STATUS_FEEDBACK_VALID_BIT = 0x20）
bit 4..2 : MotionFault（3 bit，取值 0..3，CAN_STATUS_FAULT_MASK = 0x07, SHIFT = 2）
bit 1..0 : MotionState（2 bit，取值 0..2，CAN_STATUS_STATE_MASK = 0x03, SHIFT = 0）
```

状态与故障必须满足与 `uart_command` 相同的配对约定：
- `state == MOTION_FAULT` 时，`fault` 必须非 `MOTION_FAULT_NONE`；
- `state != MOTION_FAULT` 时，`fault` 必须为 `MOTION_FAULT_NONE`。

---

## 三、由你实现的 4 个核心函数

请打开 [src/can_protocol.c](../src/can_protocol.c)，依次替换以下 4 个函数体内的 `TODO` 占位代码（不要修改头文件签名和已提供的辅助函数）：

### 1. `can_protocol_pack_status_bits`
- **用途**：将 `MotionState`、`MotionFault`、`feedback_valid` 打包进 1 字节位掩码。
- **输入**：`state`、`fault`、`feedback_valid`、输出指针 `out_bits`。
- **处理过程**：
  1. 校验 `out_bits != NULL`，以及 `state`/`fault` 枚举与配对合法性（可复用 `can_state_fault_consistent`）。
  2. 通过移位与按位或组合成 1 字节（保留位 bit 7..6 置 0）。
  3. 写入 `*out_bits` 并返回 `true`。
- **失败契约**：任一检查失败返回 `false`，不得修改 `*out_bits`。

### 2. `can_protocol_unpack_status_bits`
- **用途**：从 1 字节位掩码还原状态、故障与反馈有效标志（`can_protocol_decode_status` 会调用它）。
- **输入**：`bits`、三个输出指针 `out_state` / `out_fault` / `out_feedback_valid`。
- **处理过程**：
  1. 校验三个输出指针都非 `NULL`。
  2. 检查 `(bits & CAN_STATUS_RESERVED_MASK) == 0u`（保留位必须为 0）。
  3. 右移并掩码提取 `state_raw`、`fault_raw` 和 `fb_valid`。
  4. 校验提取出的 `state`/`fault` 合法及配对一致；全部通过后才写入三个输出指针。

### 3. `can_protocol_decode_command`
- **用途**：把收到的 `CanFrame` 解码为业务无关的 `CanCommand`。
- **输入**：目标节点 `node_id`、收到帧 `frame`、位置上限 `max_abs_position_mrad`、输出 `out_cmd`。
- **处理过程**：
  1. 校验 `can_protocol_node_id_valid(node_id)`、`frame != NULL`、`out_cmd != NULL`、`max_abs_position_mrad > 0`、`!frame->is_extended`、`!frame->is_rtr`、`frame->std_id <= CAN_PROTOCOL_STD_ID_MAX`。
  2. 确认 `frame->std_id >= node_id` 后算出 `base_id = frame->std_id - node_id`，匹配 6 个命令基址并核对精确 `dlc`（`SET_POSITION` 为 `5`，其余 `1`）。
  3. 构造局部 `CanCommand next = {0}`：`sequence = frame->data[0]`；若为 `SET_POSITION`，用 `can_protocol_read_i32_le(&frame->data[1])` 读出有符号 `mrad`，检验 `-max_abs_position_mrad <= mrad <= max_abs_position_mrad`（避免对 `INT32_MIN` 取绝对值溢出），换算 `target_position_rad = (float)mrad / CAN_SCALE_PER_UNIT`。
  4. 全部成功后 `*out_cmd = next; return true;`。

### 4. `can_protocol_encode_status`
- **用途**：把 `MotionStatus` 编码为 `STATUS_1` + `STATUS_2` 两帧 8 字节 CAN 报文。
- **输入**：`node_id`、`seq`、`status`、`out_status1`、`out_status2`。
- **处理过程**：
  1. 检查 `node_id` 合法、三个结构体指针非空、且 `out_status1 != out_status2`。
  2. 检查非 `MOTION_RUNNING` 时 `voltage_requested_v == 0.0f` 且 `voltage_applied_v == 0.0f`。
  3. 调用你写的 `can_protocol_pack_status_bits(...)` 生成 `status_bits`。
  4. 调用 `can_protocol_float_to_i32_milli` / `can_protocol_float_to_i16_milli` 转换五个物理量（任一 `NAN`/`Inf` 或越界都返回 `false`）。
  5. 先在局部 `CanFrame f1 = {0}, f2 = {0}` 用 `can_protocol_write_i32_le` / `can_protocol_write_i16_le` 按协议表填好字节；全部完成后再同时写入 `*out_status1 = f1; *out_status2 = f2;`。

---

## 四、运行与验收方式

在 CLion（加载根目录 `CMakeLists.txt`）选择 **`can_protocol_demo`** 运行，或在项目根目录终端执行：

```powershell
& "D:\develop\CLion 2026.2.3.1\bin\cmake\win\x64\bin\cmake.exe" --build D:\develop\FreeRTOS\PID_Motor_ContolSystem\build --target can_protocol_demo
D:\develop\FreeRTOS\PID_Motor_ContolSystem\build\can_protocol_demo.exe
```

- **未实现前**：辅助函数自检通过，打印 `[PENDING]` 并以 **退出码 2** 退出。
- **实现完成后**：所有检查全部 `[PASS]` 并以 **退出码 0** 退出；完成后告诉我，我直接读取代码审查并同步阶段文档。
