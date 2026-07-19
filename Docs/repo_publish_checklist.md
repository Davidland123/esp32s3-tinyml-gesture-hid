# 上传前检查

## 可以上传

- `main/`
- `components/`
- `CMakeLists.txt`
- `sdkconfig.defaults`
- `collect_imu_serial.py`
- `README.md`
- `Docs/`

## 谨慎上传

- `sdkconfig` 可以上传，但如果里面有本机路径或私人配置，建议先检查。
- Edge Impulse 导出的模型可以上传，但如果包含平台账号信息或自动生成的大文件，需要先确认。

## 不建议上传

- `build/`
- `.vscode/`
- `_backups/`
- 大体积原始数据
- 临时串口日志

## GitHub 仓库说明建议

仓库名可以用：

```text
esp32s3-tinyml-gesture-hid
```

仓库描述可以用：

```text
ESP32-S3 wearable gesture recognition demo with IMU sampling, TinyML inference, BLE HID control and Deep Sleep.
```


