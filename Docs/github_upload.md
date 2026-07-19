# GitHub 上传步骤

建议仓库名：

```text
esp32s3-tinyml-gesture-hid
```

## 本地初始化

在项目目录执行：

```bash
git init
git add README.md Docs main components CMakeLists.txt sdkconfig.defaults collect_imu_serial.py .gitignore
git commit -m "Initial ESP32-S3 TinyML gesture HID project"
```

## 关联 GitHub

先在 GitHub 创建空仓库，然后执行：

```bash
git branch -M main
git remote add origin https://github.com/<your-name>/esp32s3-tinyml-gesture-hid.git
git push -u origin main
```

## 上传前注意

不要上传 `build/`、`data_raw/`、`_backups/` 和临时日志。原始手势数据可以只保留少量样例，完整数据集建议单独存放。

