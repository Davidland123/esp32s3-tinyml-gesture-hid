# 简历项目描述

## 推荐标题

基于 ESP32-S3 的 TinyML 手势识别佩戴设备

## 推荐技术栈

ESP32-S3、ESP-IDF、FreeRTOS、MPU6050/MPU6500、Edge Impulse、TFLite Micro、ESP-NN、BLE HID、Deep Sleep

## 推荐写法

1. 基于 ESP32-S3 和六轴 IMU 搭建佩戴式手势识别设备，完成多类动态手势和 idle 状态识别，并通过 BLE HID 实现手机音乐播放、切歌和音量控制。

2. 使用 Edge Impulse 完成 IMU 数据采集、模型训练、int8 量化和 TFLite Micro 部署，并启用 ESP-NN 对端侧推理进行优化。

3. 使用 FreeRTOS 拆分传感器采样、滑动窗口缓存、模型推理和 BLE 通信任务，通过队列传递数据，降低任务阻塞和数据溢出问题。

4. 增加置信度阈值、连续确认、1s 冷却和 idle 复位逻辑，减少误触发；加入 Deep Sleep 低功耗管理，并完成基本稳定性测试。

## 面试时可以强调

这个项目重点不是 BLE 或模型单点功能，而是把 IMU 采样、滑动窗口、推理结果过滤和 HID 控制组合成一个能实际交互的端侧设备。

