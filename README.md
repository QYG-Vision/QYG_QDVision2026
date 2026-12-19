# Jetson 公开备份 · 2026-12-19

原始压缩包共 118,882,298 字节，分为三个未加密分片，包含 243 个文件。无需解密口令。

备份包含相机和手眼标定结果、原始图片与位姿、历史标定、模型和验证记录、OpenVINO 安装包、视觉参数、udev 规则及启动配置。它不包含整块磁盘或完整系统镜像。

## 下载与还原

在 Linux 上只下载当前备份版本，进入分支目录。也可以直接从 GitHub 下载本分支 ZIP 并解压。

```bash
git clone --depth 1 --single-branch --branch backup/jetson-20261219 https://github.com/QYG-Vision/QYG_QDVision2026.git jetson-backup
cd jetson-backup
```

在该目录运行以下命令。只有全部校验通过后才会解压到新目录。

```bash
name=jetson-important-backup-20261219.tar.gz
sha256sum -c SHA256SUMS &&
cat "$name".part-00 "$name".part-01 "$name".part-02 > "$name" &&
echo "912b7acb244b61006507db9d1b610e4cef7b9df6a41c82d54bbbe953c9423858  $name" | sha256sum -c - &&
mkdir restored &&
tar -xzf "$name" -C restored
```

先检查 `restored/` 中的文件，再按需恢复。请勿直接覆盖系统根目录或其他设备的启动配置。

## 对应源码版本

- 主仓库 `QYG_QDVision2026` 的提交为 `f1b5de7ab6103f82831ed8ad264c59fb23860ca7`。
- 标定子模块 `QYG-open-cv-calibration` 的提交为 `57fde48be7a91cf027d1bc74434735a2c6b1672a`。
