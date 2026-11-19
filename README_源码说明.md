# 源码快照（xiaozhi）

这是原工程 `main/` 和构建配置的快照，用于在新项目中直接接着改。

## 快速编译

```bash
export IDF_PATH="$HOME/esp/esp-idf"
. "$IDF_PATH/export.sh"
cd .
idf.py -B build_new reconfigure
idf.py -B build_new build
```

已实测通过（2026-11-17）：`xiaozhi.bin` 2,975,504B，app 分区余量约 102KB。

assets 不再现场生成，`scripts/build_default_assets.py` 会把 `prebuilt/generated_assets.bin`（与 V1.61 清空版镜像 `0x600000` 段逐字节一致）拷进构建目录。要改字体/网页/音效，得先恢复真正的素材生成链，替换掉这个拷贝脚本。

## 注意

- `managed_components/` 没有包含；首次构建需要联网拉取，或从原工程复制（约 613MB）。
- `dependencies.lock.reference` 是原工程 lock 的参考副本，不要直接改名使用（它记录原工程本地路径）。离线复用 `managed_components/` 时才改名。
- `build*` 目录没有包含；新项目用自己的 `build_new`。
- `main/ota.cc`、`main/audio/audio_service.h` 是 2026-11-17 补回的缺失文件，缺失时 `reconfigure` / 编译都会失败，别误删。
- 详细说明见上一级 `08_源码快照/源码说明.md`。
