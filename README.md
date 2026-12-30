# ZWRT / FerroOS Builder — 中兴光猫云编译仓库

基于 GitHub Actions 的 **中兴 ZX279132 / ZX279133 光猫固件在线编译**仓库：云编译
[ZWRT](https://github.com/liangxyz/ZWRT)（OpenWrt 25.12 / Linux 7.3）与
[FerroOS](https://github.com/Heroicus/FerroOS)（Rust 控制面 + ferro-web 前端）固件。

- 纯上游编译：每次从上游仓库 `git clone` 最新源码，流水线不打本地补丁（G301 的 FerroOS 移植文件除外，见下文）。
- 无需本地环境：fork 或直接用本仓库 → Actions → Run workflow。
- 只存构建流水线、机型配置与移植文件；固件产物在 Actions Artifacts（保留 7~14 天，请及时下载）。

---

## 支持机型

| 设备 | SoC / 平台 | 内存 · 闪存 | 固件 | 流水线 | 状态 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **ZTE ZXHN G301**（电信，vid=163） | ZX279132 四核 A53 | 1 GiB DDR · 256 MiB SPI-NAND | **ZWRT** | `build-g301.yml` | ✅ |
| ZTE ZXHN G301 | 同上 | 同上 | **ZWRT 刷机专用版**（去只读/暴露整片 mtd0） | `build-g301-flasher.yml` | ✅ |
| ZTE ZXHN G301 | 同上 | 同上 | **FerroOS**（6.1.5 移植：ferro-web + ferro-apid） | `build-ferroos-g301.yml` | ✅ |
| **ZTE ZXHN G7615 一代**（vid=57/91/141） | ZX279132 四核 A53 | 512 MiB DDR · 256 MiB SPI-NAND | **ZWRT** | `build-g7615.yml` | ✅ |
| ZTE ZXHN G7615 一代 | 同上 | 同上 | **FerroOS**（上游原生支持） | `build-ferroos-g7615.yml` | ✅ |

> 说明
> - **G7615**：Syzygy M6.19-OPEN 双槽不死 U-Boot，布局 `prod-single-104`（kernel 12 MiB @0xd00000、rootfs 104 MiB @0x1a00000、rootfs_data 125 MiB @0x8200000）。
> - **G301**：Syzygy M6.19-OPEN + **自定义 G301 分区表**（kernel 12 MiB @0x1700000、rootfs 104 MiB @0x2400000、rootfs_data 115 MiB @0x8c00000）。
> - **G301 的 FerroOS 为移植版**：上游 FerroOS 只支持 G100 系列与 G7615，本仓库补了 G301 板级支持（`ferroos-g301/`）。
> - G100 系列（G100S / G100P-17N3 / G100P-17N6）由 FerroOS 官方发布，不在本仓库。
> - 不要跨机型混刷（G301 与 G7615 分区偏移不同；G7615A 与 G7615 硬件不同）。

---

## 流水线一览

| Workflow | 产物（Artifact） | 用途 |
| :--- | :--- | :--- |
| `build-g301.yml` | `zwrt-g301-firmware` | ZWRT G301 正式版（initramfs + sysupgrade） |
| `build-g301-flasher.yml` | `zwrt-g301-flasher` | 刷机专用 initramfs：dts 去 `partitions-only`、去 u-boot `read-only`、内核 `CONFIG_MTD_PARTITIONED_MASTER=y` → `/proc/mtd` 出 mtd0 整片 256MB，供 Syzygy 安装器 `check/--flash` 用 |
| `build-g7615.yml` | `zwrt-g7615-firmware` | ZWRT G7615 一代 |
| `build-ferroos-g301.yml` | `ferroos-g301` | FerroOS G301（6.1.5 移植版；UI 同官方 FerroOS：ferro-web + ferro-apid） |
| `build-ferroos-g7615.yml` | `ferroos-g7615` | FerroOS G7615 一代（上游原生） |

**触发方式**：Actions → 选 workflow → Run workflow（分支 `main`）→ Run。完成后在该次运行页面底部 **Artifacts** 下载。

---

## 目录结构

```
.
├── .github/workflows/
│   ├── build-g301.yml             # ZWRT G301 正式版
│   ├── build-g301-flasher.yml      # ZWRT G301 刷机专用版
│   ├── build-g7615.yml             # ZWRT G7615
│   ├── build-ferroos-g301.yml      # FerroOS G301（移植）
│   └── build-ferroos-g7615.yml     # FerroOS G7615
├── config/
│   ├── g301.config                 # ZWRT G301 defconfig 种子（LuCI + zh-cn）
│   └── g7615.config                # ZWRT G7615 defconfig 种子
├── ferroos-g301/                   # FerroOS G301 移植文件（覆盖到 FerroOS 源码树）
│   ├── configs/ferroos-g301.defconfig
│   ├── target/linux/zte/files/arch/arm64/boot/dts/zte/zx279132-zte-g301.dts
│   ├── target/linux/zte/image/pon-onus.mk
│   └── package/zte/zte-rs/crates/…（boards.rs / snapshot.rs / board.rs / env.rs）
└── README.md
```

---

## FerroOS G301 移植说明

上游 FerroOS（6.1.5 main）没有 G301 板级定义。`build-ferroos-g301.yml` 在 clone 上游后把 `ferroos-g301/` 文件覆盖进去，再编译 `CONFIG_TARGET_zte_zx279133_DEVICE_zte_g301=y`。

| 文件 | 改动 |
| :--- | :--- |
| `configs/ferroos-g301.defconfig` | 新增 G301 defconfig（由 `ferroos-g7615-132.defconfig` 派生） |
| `…/dts/zte/zx279132-zte-g301.dts` | 新增 G301 设备树（来自 ZWRT G301：1 GiB DDR / vid 163 / RTL8226 2.5G / MT7916 / GN28L95 BOSA / G301 分区布局） |
| `target/linux/zte/image/pon-onus.mk` | 新增 `Device/zte_g301`（复用 `zte-zx279132-onu-syzygy` 模板） |
| `zte-hal/src/boards.rs` | 新增 `G301_PORTS`、`BOARD_G301`（vid 163、ram 1024、kernel@0x1700000、ubi@0x2400000），加入 `ALL_BOARDS` |
| `ferro-apid/src/snapshot.rs` | 新增 `g301_132()` BoardCapabilities 及 `zte,g301` compatible 匹配 |
| `zte-ota/src/board.rs` | 板名归一化加 `zte,g301` / `zte,zxhn-g301` |
| `ferro-migrate/src/env.rs` | `ZX279132_BOARDS` 列表加 `zte,g301` / `zte,zxhn-g301` |

---

## 刷机要点（摘要）

**G7615 一代（Syzygy `prod-single-104`）**
1. 装 Syzygy M6.19-OPEN 双槽不死 U-Boot（安装器 `g7615-install-uboot-20261222`：check → `--ip 192.168.113.1 --flash --reboot`）。
2. 重启进 192.168.113.1 Web 恢复中心，上传对应 sysupgrade 镜像刷入。

**G301（Syzygy 自定义 G301 分区表）**
1. 先用 **刷机专用版** initramfs（`build-g301-flasher.yml` 产物）让安装器 check 通过。
2. `installer --ip 192.168.113.1 --flash --reboot` → 重启进恢复中心。
3. 恢复中心先设 G301 分区表（`kernel:0x01700000:0xc00000,rootfs:0x02400000:0x6800000,rootfs_data:0x08c00000:0x7300000`），再上传 sysupgrade 刷写。

**FerroOS 与 ZWRT 的关系**：同源（OpenWrt 25.12 + ZX279132/133 平台）。
FerroOS = ZWRT 系 + Rust 控制面（`ferro-apid`）+ 零 LuCI 的 `ferro-web` 前端（Glacier Blue 界面）。

---

## 许可与声明

- 上游 ZWRT / ImmortalWrt：GPL-2.0；FerroOS：GPL-2.0-only（对外分发修改版须同样开源）。
- 本仓库只含构建工作流、机型配置与 G301 移植补丁；不含上游完整源码，也不分发固件成品（Artifacts 临时产物除外）。
- 仅供自有或获授权设备使用；请勿商业预刷 / 打包售卖 / 收费代刷。
- 不要将 PAT（GitHub 个人访问令牌）提交进本仓库。