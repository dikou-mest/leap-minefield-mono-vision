# CAN 错误修复 - 快速参考

## 核心修改

### 1?? hal_can.c 中的新函数

```c
// 获取CAN当前状态
uint32_t hal_can_get_status(void)
{
    return CAN_PORT->M_TTCAN.unPSR.u32Register;
}

// CAN错误恢复（关键函数）
int32_t hal_can_recovery(void)
{
    // ? 检查 Bus Off → 重新初始化
    // ? 检查 Error Passive → 监控错误计数，严重时重初始化
    // ? 检查 Warning → 仅监控
    // 返回: 0=正常, 1=Error Passive, 2=Warning, <0=失败
}
```

### 2?? main_cm7_0.c 中的主循环修改

```c
// 定义在 main() 函数开始
uint32_t status_check_counter = 0;

// 在 while(true) 循环中
while (true)
{
    // 定期检查CAN状态（每10次循环）
    status_check_counter++;
    if (status_check_counter >= 10)
    {
        status_check_counter = 0;
        hal_can_recovery();  // ← 定期检查和恢复
    }
    
    // 尝试发送
    int8 ret = hal_can_send(&can_tx_frame);
    if (ret < 0)
    {
        printf("send error\r\n");
        // 输出诊断信息
        uint32 psr_val = hal_can_get_status();  // ← 获取状态
        // ...
        hal_can_recovery();  // ← 立即恢复
    }
    
    system_delay_ms(500);
}
```

---

## ? CAN 状态判断表

| 代码 | 含义 | 处理 |
|------|------|------|
| `PSR & (1<<7)` | Bus Off | 硬重启 |
| `PSR & (1<<6)` | Error Passive | 监控→重启 |
| `PSR & (1<<5)` | Warning | 监控 |
| `PSR & 0x07` | LEC 错误代码 | 参考下表 |

**LEC 错误代码：**
- 0 = 无错误
- 1 = 位填充错误
- 2 = 格式错误
- 3 = 位错误
- 4 = CRC 错误
- 5 = 应答错误
- 6 = 优先级窗口错误
- 7 = 无法区分的帧
- 8 = CAN FD 数据阶段错误

---

## ? 测试步骤

1. **编译**：确保 SDK 宏已定义
2. **烧录**：下载到 MCU
3. **验证**：查看串口输出
   ```
   Send number: 1-8     ← OK
   Send number: 9       ← 应该继续发送或快速恢复！
   ```

---

## ? 常见问题诊断

| 症状 | 可能原因 | 解决方案 |
|------|--------|--------|
| 仍是 8 条后失败 | SDK 头文件不完整 | 检查 `PCLK_CANFD0_CLOCK_CAN2` 定义 |
| 回环模式不需要 | 需连接外部设备 | 注释 `hal_can.c` 中的 LBCK 和 TX 配置 |
| 波特率可能不匹配 | 时钟配置有误 | 验证 Check_CLK_HF2() 返回 8MHz |

---

## ? 如需进一步帮助

请提供以下信息：
1. 修复后新的串口输出
2. `Check_CLK_HF2()` 显示的时钟值
3. 使用的 SDK 版本
4. 编译器版本（如 IAR）
