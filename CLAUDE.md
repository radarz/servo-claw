# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

这是一个 STM32F4xx 嵌入式 C 语言项目，用于伺服电机控制系统（机械爪/关节电机驱动控制）。

- **目标平台**: STM32F4xx 系列 ARM Cortex-M4 微控制器
- **开发环境**: IAR Embedded Workbench 7.2/7.4
- **固件库**: STM32F4xx 标准外设库 + CMSIS

## 构建命令

所有构建脚本位于 `Project/` 目录下：

```bash
# 构建关节电机版本 (JCI) - 本地开发
Project/make_joint.bat

# 构建机械爪版本 (CLAW2) - 本地开发
Project/make_claw.bat

# 完整打包（CI/CD 使用）- 构建 A/B/C 三个配置并生成 tar.gz
Project/make_joint_package.bat <branch>
# 例如: Project/make_joint_package.bat dev

# 使用 IAR 命令行构建单个配置
"C:\Program Files (x86)\IAR Systems\Embedded Workbench 7.2\common\bin\IarBuild.exe" Project/EWARM/Project.ewp -build buildA
"C:\Program Files (x86)\IAR Systems\Embedded Workbench 7.2\common\bin\IarBuild.exe" Project/EWARM/Project.ewp -build buildB
"C:\Program Files (x86)\IAR Systems\Embedded Workbench 7.2\common\bin\IarBuild.exe" Project/EWARM/Project.ewp -build buildC
```

构建输出位于 `Project/ota/` 目录，生成 `.bin` 文件和 `.tar.gz` 包。

## 项目结构

```
Project/
├── src/                    # 主程序源文件
│   ├── MC_FOC_Drive.c      # FOC 电机控制核心
│   ├── MC_PID_regulators.c # PID 调节器
│   └── ...
├── inc/                    # 头文件
├── servo/                  # 伺服控制层
│   ├── servo_main.c/h      # 伺服主程序（位置/速度/电流三环控制）
│   ├── posloop.h           # 位置环
│   ├── spdloop.h           # 速度环
│   ├── curloop.h           # 电流环
│   └── cubic_spline_float.c/h # 样条插值
├── modbus/                 # Modbus RTU 协议栈
├── bootloader/             # 引导加载程序 + CAN 通信
├── build_config/           # 构建配置
│   ├── A/A_config.h        # 配置A: 启用 FCT 测试、内存写入等调试用功能
│   ├── B/B_config.h        # 配置B: 生产版本（BOOTX=1，仅编码器写入）
│   ├── C/C_config.h        # 配置C: 生产版本（BOOTX=2，仅编码器写入）
│   └── joint_claw.h        # 电机类型定义（由构建脚本修改）
└── EWARM/                  # IAR 工程文件
```

## 电机类型配置

电机类型通过 `Project/build_config/joint_claw.h` 中的 `MOTOR_TYPE` 宏定义：

- `JCI` / `JCO` - 关节电机（7/14 极）
- `FX68` - FX68 电机（11 极）
- `X3` - X3 电机（6 极）
- `CLAW1` / `CLAW2` - 机械爪电机（7 极）

构建脚本会自动修改此文件来切换电机类型。

## 架构说明

### 控制架构（FOC 磁场定向控制）

```
应用层 (main.c)
├── Modbus 通信接口（寄存器 40001-40100）
├── CAN 总线通信
└── 主状态机

伺服控制层 (servo/)
├── 位置环 (posloop) → 速度环 (spdloop) → 电流环 (curloop)
├── 32 级刚性等级表
└── 样条插值轨迹规划

电机控制库 (src/MC_*.c)
├── FOC 驱动 (MC_FOC_Drive.c)
├── Clarke/Park 变换
├── PID 调节器
├── 状态观测器（无传感器控制）
└── SVPWM 生成

硬件抽象层 (Libraries/)
└── STM32F4xx 标准外设驱动 + CMSIS-DSP
```

### 通信协议

**Modbus RTU**（主接口）：
- 40001: 电机位置（写，0-100）
- 40002: 电机扭矩（写，0-100）
- 40003: 电压数据（读，电压值*100）
- 40004: 激光测距（读，单位 mm）
- 40005: DO 控制（写，0 关闭/1 打开）
- 40006: 位置反馈（读）
- 40007: 扭矩反馈（读）
- 40008: 学习电机（写 0x55AA 触发学习）
- 40100: FCT 测试（写 0x00AA 开始测试）

**CAN 总线**：实时控制通信，用于多电机同步

### 关键参数

在 `servo/servo_main.h` 中定义：
- PWM 频率: 8kHz
- 电流环频率: 16kHz
- 编码器分辨率: 16 位（65536 脉冲/圈）
- 刚性等级: 32 级可调

## 版本管理

版本号定义在 `Project/bootloader/version.h`，格式：`"主.次.修.日期"`

当前版本: `2.0.2.20113001`

## CI/CD

GitLab CI 配置（`.gitlab-ci.yml`）：
- `dev` 分支: 构建 dev 版本
- `test` 分支: 构建 test 版本
- `master` 分支: 构建 master 版本

所有构建在 Windows  runner（标签 `win10`）上执行。

## 编码注意事项

- 代码注释主要使用中文（GBK 编码）
- 电机参数（电感、电阻、反电动势等）根据电机类型在 `servo_main.h` 中定义
- 调试功能（FCT_TEST、MEMORY_WRITE 等）仅在 A 配置中启用
