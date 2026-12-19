# Jetson 备份 · 2026-12-19

本分支保存一份 GnuPG 加密的完整备份，共三个分片。解密口令另行保管。恢复时只需下载本分支，不需要项目的 Git 历史。

在已安装 GnuPG 的 Linux 电脑上进入本分支目录，按顺序执行以下命令。若校验失败，请停止并重新下载。解密时在提示框内输入口令。

```bash
sha256sum -c SHA256SUMS
cat jetson-important-backup-20261219.tar.gz.gpg.part-* > backup.gpg
gpg --output jetson-important-backup-20261219.tar.gz --decrypt backup.gpg
echo '912b7acb244b61006507db9d1b610e4cef7b9df6a41c82d54bbbe953c9423858  jetson-important-backup-20261219.tar.gz' | sha256sum -c -
mkdir restored
tar -xzf jetson-important-backup-20261219.tar.gz -C restored
```

先在新目录中检查文件，再按需恢复。请勿将压缩包直接解压至系统根目录。
