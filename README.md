# ESP32-S3 TinyML Gesture Wearable

这是一个基于 ESP32-S3 的手势识别佩戴设备。项目使用 MPU6050/MPU6500 采集手部 IMU 数据，在 ESP32-S3 端侧运行 TinyML 模型，并通过 BLE HID 控制手机音乐播放、切歌和音量。

项目重点不是单独的模型训练，而是把 IMU 采样、滑动窗口、模型推理、BLE 控制和低功耗管理放到一个 ESP-IDF 工程里调通。

## 功能

- I2C 读取 MPU6050/MPU6500 加速度和角速度数据
- 100 Hz IMU 采样
- 滑动窗口缓存，用于手势推理
- Edge Impulse / TFLite Micro 模型部署
- ESP-NN 推理优化
- FreeRTOS 任务拆分
- BLE HID Consumer Control，控制手机媒体按键
- 置信度阈值、连续确认和冷却时间，减少误触发
- idle 复位和 Deep Sleep 低功耗管理

## 硬件连接

| 模块 | 模块引脚 | ESP32-S3 引脚 | 说明 |
|---|---|---|---|
| MPU6050/MPU6500 | SDA | GPIO8 | I2C0 SDA |
| MPU6050/MPU6500 | SCL | GPIO9 | I2C0 SCL |
| MPU6050/MPU6500 | INT | GPIO4 | 可选中断输入 |
| MPU6050/MPU6500 | VCC/GND | 3.3V/GND | 供电 |

## 软件结构

```text
main/
  app_main.c
components/
  board_support/       板级初始化
  sensors/             IMU 驱动和采样服务
  gesture_inference/   滑动窗口和手势推理
  edge_impulse/        模型和推理依赖
  ble_ctrl/            BLE HID 控制
  power_mgr/           低功耗管理
```

## 编译和烧录

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash monitor
```

当前工程按 ESP-IDF v5.4.4 整理。

## 运行逻辑

设备启动后初始化 IMU、BLE 和模型推理模块。IMU 数据按固定频率采样，写入滑动窗口；窗口满足长度后执行一次手势分类。推理结果通过置信度阈值和连续确认后，才转换为 BLE HID 控制命令。

为了减少误触发，系统加入了 idle 状态、1 秒冷却时间和连续确认逻辑。没有有效手势时不会持续发送按键。

## 项目结果

端侧可以完成多类手势识别，并通过 BLE HID 控制手机音乐播放、暂停、切歌和音量。后续测试记录和排障过程见 `Docs/` 目录。

## 文档

- [测试记录](Docs/test_report.md)
- [问题排查记录](Docs/troubleshooting.md)
- [面试讲解提纲](Docs/interview_notes.md)
- [上传前检查](Docs/repo_publish_checklist.md)


