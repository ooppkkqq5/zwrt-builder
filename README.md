# ZWRT Builder — 中兴光云编译固件仓库

基于 [ZWRT](https://github.com/liangxyz/ZWRT)（ImmortalWrt 25.12 / Linux 7.3，中兴 ZX279133/132/131 平台）的 **GitHub Actions 在线编译**仓库。

纯上游编译：直接克隆 ZWRT `next` 分支，不注入本地补丁，改动只发生在 `config/` 机型配置里。

## 支持机型

| 机型 | 芯片 | 配置文件 | 状态 |
| :--- | :--- | :--- | :--- |
| ZTE ZXHN G301（电信 FTTH，vid=163） | ZX279132 四核 A53 | `config/g301.config` | ✅ 可编译 |

## 目录结构

```
├── .github/
│   └── workflows/
│       └── build-g301.yml    # G301 云编译流水线
├── config/
│   └── g301.config           # G301 机型配置（defconfig 种子）
└── README.md
```

## 如何触发编译

1. 进入仓库 **Actions** 标签页
2. 左侧选择 `Build ZWRT for ZTE G301`
3. 点击 **Run workflow** → 选择 `main` 分支 → Run
4. 等待流程完成为绿色 ✅（约 1.5~3 小时）
5. 进入该次运行页面，底部 **Artifacts** 区域下载 `zwrt-g301-firmware` 压缩包

也可以直接 push 修改 `.github/workflows/` 或 `config/` 下的文件自动触发。

## 产出固件

| 文件 | 用途 |
| :--- | :--- |
| `zwrt-zte-zx279133-zte_g301-initramfs.itb` | **内存试跑版**（U-Boot TFTP 加载，不写闪存，验证硬件用） |
| `zwrt-zte-zx279133-zte_g301-squashfs-sysupgrade.bin` | **正式持久化版**（sysupgrade 刷入） |

> 注意：G301 的 profile 当前 `IMAGES := sysupgrade.bin`（见 ZWRT 上游 `zte_g301.mk`），initramfs 需按下文手动生成或确认上游已更新。

## 刷机简要流程（G301）

1. TTL 接线（3.3V，GND/TX/RX 三线，115200 8N1，严禁接 VCC）
2. 上电打断 U-Boot（bootdelay 内狂按空格/回车）
3. 网线插 **LAN2~LAN4 千兆口**（U-Boot 不认 2.5G RTL8226），电脑设静态 IP `192.168.1.143`，起 TFTP 服务器
4. U-Boot 中：
   ```
   setenv ipaddr 192.168.1.1
   setenv serverip 192.168.1.143
   setenv initrd_high 0x8f800000
   tftp 0x88000000 <initramfs文件名>
   bootm 0x88000000#conf@132SG
   ```
5. 内存版验证无误后，在系统中刷 sysupgrade.bin 持久化

详细流程参考 ZWRT 官方文档 `docs/flashing/` 目录。

## 安全提醒

- 云编译产物在 Artifacts 仅保存 **14 天**，及时下载
- 不要把 PAT 令牌提交进本仓库
