# SysConfig GUI 配置指南

> **适用:** TI MSPM0 SysConfig GUI (v1.21+)
> **工程:** ModuleTest / `empty.syscfg`
> **日期:** 2026-07-24

---

## 目录

1. [如何恢复原始配置](#一如何恢复原始配置)
2. [GUI 配置步骤 (分步图解)](#二gui-配置步骤)
3. [当前配置 vs 目标配置对照](#三当前配置-vs-目标配置对照)
4. [常见问题](#四常见问题)

---

## 一、如何恢复原始配置

如果改了 `.syscfg` 之后有问题，有两种方式恢复：

### 方式A: 用备份文件恢复 (推荐)

```bash
# 在工程目录下执行:
cp backup/empty_original.syscfg empty.syscfg
```

然后在 SysConfig GUI 中重新打开工程，配置就回到原始状态。

### 方式B: 在 GUI 中手动撤销

按照本指南的反向操作，在 GUI 中把每个选项改回原来的值。

### 当前配置的备份

原始 `empty.syscfg` 已备份在:
```
ModuleTest/backup/empty_original.syscfg
```

---

## 二、GUI 配置步骤

### 步骤 1: 打开工程

1. 启动 **TI SysConfig** 工具 (版本 ≥ 1.21.1)
2. 点击 **File → Open**
3. 选择 `ModuleTest/empty.syscfg`
4. 等待工程加载完成

### 步骤 2: 修改系统时钟 → 80MHz

这是最关键的一步。当前是 32MHz (无 PLL)，需要改成 80MHz (SYSOSC + PLL)。

1. 在左侧 **System Configuration** 面板中，点击 **SYSCTL**
2. 在右侧属性面板中，找到 **Clock Tree** 设置区域
3. **勾选** `Enable Clock Tree` (如果未勾选)
4. 确保 `Force Default Clock Configuration` **已勾选** (保留默认)

5. 在 Clock Tree 中修改以下节点:

   | Clock Tree 节点 | 修改项 | 改为 |
   |-----------------|--------|------|
   | **PLL_QDIV** (PLL 倍频) | Multiply Value | **5** |
   | **PLL_PDIV** (PLL 后分频) | Divide Value | **2** |
   | **UDIV** (用户分频器) | Divide Value | **2** |
   | **HSCLKMUX** (高速时钟选择) | Input Select | **SYSPLL2X** |
   | **MFCLKGATE** | Enable | **✓ 勾选** |
   | **MFPCLKGATE** | Enable | **✓ 勾选** |

   > 📐 **时钟计算验证:**
   > SYSOSC = 32MHz → PLL (×5) = 160MHz → PLL_PDIV (÷2) = **80MHz** → MCLK = **80MHz 给 CPU 和 BUSCLK**
   > 160MHz → UDIV (÷2) = **40MHz** → 给 UART/I2C 等外设时钟

6. 验证: 右侧 **Summary** 应显示 `CPUCLK = 80 MHz`

### 步骤 3: 添加 I2C0 外设 (MPU6050)

1. 点击右上角的 **`+` (Add)** 按钮
2. 在搜索框中输入 `I2C`
3. 选择 **I2C** (不是 I2C Target)
4. 在 I2C 实例的属性面板中配置:

   | 属性 | 值 | 说明 |
   |------|-----|------|
   | **Name** | `I2C_0` | 实例名称 |
   | **Peripheral** | `I2C0` | 使用 I2C0 硬件 |
   | **Controller Mode** | `Controller` 或勾选 `Controller Enable` | 主模式 |
   | **Bus Speed** | `Fast (400kHz)` | Standard=100k, Fast=400k |
   | **SDA Pin** | `PA0` | 数据线 |
   | **SCL Pin** | `PA1` | 时钟线 |

   > ⚠️ SDA 和 SCL 引脚必须接到正确的物理引脚。PA0=芯片引脚14, PA1=芯片引脚15。

### 步骤 4: 添加 MPU6050 中断引脚 (PA7)

1. 点击 **`+` (Add)**
2. 搜索 `GPIO`
3. 添加一个新的 GPIO Pin Group
4. 在属性面板中配置:

   | 属性 | 值 | 说明 |
   |------|-----|------|
   | **Name** | `MPU6050` | 引脚组名称 |
   | **Port** | `PORTA` | GPIOA |
   | **Pin 0 Name** | `INT_PIN` | 引脚名称 |
   | **Pin 0 Direction** | `Input` | 输入方向 |
   | **Pin 0 Pin** | `PA7` (Pin 7) | PA7 = 芯片引脚49 |
   | **Pin 0 Interrupt** | `✓ 勾选` | 使能中断 |
   | **Pin 0 Polarity** | `Falling` | 下降沿触发 (MPU6050 INT 默认低有效) |
   | **Pin 0 Resistor** | `Pull Up` | 内部上拉 (开漏输出需要) |

> ⚠️ **中断共享注意:** PA7 的中断将和 PA26/PA27/PA28/PA31 共享 GROUP1 中断向量，进入同一个 `GROUP1_IRQHandler`。需在 ISR 中通过 IIDX 区分来源。

### 步骤 5: 关闭 UART 内部回环 (可选)

如果你的 UART0 需要真正对外通信 (而不是回环测试):

1. 在左侧面板中点击 **UART_0**
2. 找到 **Enable Internal Loopback**
3. **取消勾选** (设为 `false`)

> 如果不需要串口调试，此步骤可跳过。

### 步骤 6: 更新 SysTick 配置 (可选)

升级到 80MHz 后，SysTick 的 period 会自动调整。如果你想手动确认:

1. 在左侧面板中点击 **SYSTICK**
2. 确认 **Period** 设为 `80` (这样 1μs 分辨率: 80MHz / 1MHz = 80)
3. 确认 **Period Enable** 和 **Systick Enable** 已勾选

### 步骤 7: 保存并生成代码

1. 点击工具栏 **Save** 按钮
2. SysConfig 会自动重新生成 `ti_msp_dl_config.c` 和 `ti_msp_dl_config.h`
3. 检查生成的文件:
   - `ti_msp_dl_config.h` 中 `CPUCLK_FREQ` 应为 `80000000`
   - 应包含 `I2C_0_INST` / `GPIO_I2C_0_SDA` 等宏定义
   - 应包含 `MPU6050_INT_PIN_*` 等宏定义
   - 应有 `SYSCFG_DL_I2C_0_init()` 函数声明

### 步骤 8: 编译验证

在 Keil MDK 中重新编译:
1. 打开 `keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx`
2. **Project → Rebuild all target files**
3. 确认 **0 Error(s), 0 Warning(s)**

---

## 三、当前配置 vs 目标配置对照

| 配置项 | 当前 (ModuleTest) | 目标 (升级后) | runstraight_real 参考值 |
|--------|------------------|---------------|----------------------|
| **CPUCLK_FREQ** | 32,000,000 | **80,000,000** | 80,000,000 |
| **PLL** | 未启用 | **启用 (×5, ÷2)** | ×5, ÷2 |
| **HSCLKMUX** | SYSOSC | **SYSPLL2X** | SYSPLL2X |
| **I2C0** | 不存在 | **新增, 400kHz Fast** | 已配置 |
| **I2C0 SDA** | — | **PA0** | PA0 |
| **I2C0 SCL** | — | **PA1** | PA1 |
| **PA7 中断** | 不存在 | **下降沿, Pull-Up** | 已配置 |
| **UART0 Loopback** | true | **false (正常模式)** | false |
| **SYSTICK Period** | 32 | **80** | 16,777,216 (最大) |
| **PWM 频率** | 4kHz | **10kHz** | 4kHz (runstraight 保持32M) |

> 注: runstraight_real 用的是 80MHz 时钟但 PWM 预分频不同，我们选择 BUSCLK/8=10MHz→10kHz，更平滑。

---

## 四、常见问题

### Q1: SysConfig 打开后显示 "Failed to resolve..."

**解决:** 确保安装了正确的 MSPM0 SDK 版本 (≥ 2.02.00.05)。在 SysConfig 中检查 **Preferences → SDK Path**。

### Q2: 修改 Clock Tree 后其他外设时钟乱掉

**解决:** 保持 `forceDefaultClkConfig = true`。SysConfig 会自动重新计算所有外设的分频参数。

### Q3: 改了 .syscfg 后编译报错

**解决:** 先确认是配置错误还是代码错误:
1. 读取 `ti_msp_dl_config.h` 检查宏定义是否正确
2. 如果用备份恢复后编译通过，说明 .syscfg 改动有误
3. 逐步重新配置，每一步都编译验证

### Q4: MPU6050 INT 中断和编码器中断冲突

**解决:** 它们共享 GROUP1 (GPIOA) 中断是正常的。在 ISR 中需要这样处理:

```c
void GROUP1_IRQHandler(void) {
    switch (DL_Interrupt_getPendingGroupIIDX()) {
        case DL_GPIO_IIDX_DIO7:   // PA7 = MPU6050 INT
            // 处理 MPU6050 DMP 数据
            break;
        case DL_GPIO_IIDX_DIO27:  // PA27 = 编码器B A相
            // 处理编码器脉冲
            break;
        case DL_GPIO_IIDX_DIO31:  // PA31 = 编码器A A相
            // 处理编码器脉冲
            break;
    }
}
```

### Q5: 80MHz 下延时函数需要改吗?

**需要。** `delay.c` 中的 SysTick 周期从 32 变成 80，但 `delay_us()` 已经使用 `CPUCLK_FREQ/1000000` 自动计算，所以**代码不需要改**。但确认 `CPUCLK_FREQ` 宏是 `80000000`。

### Q6: 如何确认 MPU6050 接线是否正确?

在 M0 待机模式下，LCD 应显示 Yaw/Pitch/Roll 数据。如果全为 0 或不变:
- 检查 I2C 地址: MPU6050 AD0 接 GND → 地址 `0x68`
- 检查上拉电阻: SDA/SCL 需要 4.7kΩ 上拉 (MPU6050 模块通常自带)
- 检查 INT 信号: 用示波器看 PA7，DMP 初始化后应有 200Hz 方波

### Q7: 修改 .syscfg 文本 vs GUI 操作

**不推荐直接改 .syscfg 文本。** 虽然 .syscfg 是 JavaScript，但内部引用了 SysConfig 的产品数据库，手动改容易出错。始终通过 GUI 修改：

1. GUI 打开 → 修改 → 保存 → **自动生成** `ti_msp_dl_config.*`
2. GUI 也会更新 .syscfg 文件 (自动)

---

## 附件: 恢复后的验证清单

用备份恢复后，逐一确认以下项:

- [ ] `CPUCLK_FREQ` = 32000000 (恢复 32MHz)
- [ ] 不存在 `I2C_0_INST` 宏
- [ ] 不存在 `MPU6050_*` 宏
- [ ] `UART_0` 的 `enableInternalLoopback` = true
- [ ] `SYSTICK period` = 32
- [ ] 编译通过: 0 Error(s), 0 Warning(s)
- [ ] 上电后LCD能显示、电机会自检
