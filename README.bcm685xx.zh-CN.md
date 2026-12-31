<!-- SPDX-License-Identifier: GPL-2.0-or-later -->
> 🌐 语言切换：**简体中文** | [English](README.bcm685xx.md)

# bcm685xx-uboot — Broadcom BCM685xx 定制 U-Boot 2026.07

面向 **Broadcom BCM685xx** 光网关平台的二级定制 U-Boot 2026.07 源码树，采用**单系统统一大分区布局**、内置中文/英文 **Web Recovery 救砖恢复页面（`http://192.168.1.1`）**，并支持**通过全闪存原厂备份随时一键回原厂**（无需在宝贵的 NAND 闪存上永久浪费双系统空间）。

---

## 支持的开发板与机型

| 机型 | SoC | Defconfig 配置 | 设备树 (DTS) | 加载地址 / 运行模式 | 以太网底层驱动 |
|---|---|---|---|---|---|
| **天翼 TEWA-1108V** | `BCM68560_B1` | `tewa_1108v_defconfig` | `tewa-1108v.dts` | ARM64 PIE 位置无关（`TEXT_BASE=0x06000000`，同时兼容旧 `0x01000000`） | `bcm685xx_eth_hw.c`（UNIMAC + 运行时自动识别 2.5G `YT8821C`/`RTL8221B` + 3×1G EGPHY） |
| **烽火 HG5382A3** (`968560REF`) | `BCM68560_B1` | `fiberhome_hg5382a3_defconfig` | `hg5382a3.dts` | ARM64 PIE 位置无关（`TEXT_BASE=0x06000000`） | `bcm685xx_eth_hw.c`（UNIMAC + 2.5G `RTL8221B` 含 GPIO 13 复位与 PHY LED0 + 3×1G EGPHY） |
| **索尼 NSD-G3000T** (`968580XREF`) | `BCM68580_B0` | `sony_g3000t_defconfig`（`0x01000000` `cferam`）、`sony_g3000t_vmlinux_defconfig`（`0x00080000` CFE `vmlinux.lz`） | `sony-g3000t.dts` | 固定地址（`0x01000000` / `0x00080000`） | **100% 纯源码零闭源** `bcm6858_eth_hw.c`（LPORT/XLMAC/QEGPHY `eth0..eth2` + 热检测 10G `BCM84891L` `eth3` + 净室 GEN4 Runner Core 0 微码） |

---

## 统一分区、UBI 卷与启动规范

三款机型共享同一套机型无关的 UBI 卷命名与内存规划（并在运行时自动兼容旧版 `tewa_*` / `hg5382a3_*` / `g3000t_*` 卷名与命令，实现无痛升级）：

- **UBI MTD 分区名**：`image`
- **标准 UBI 卷布局**：
  - `uboot`（BCM68560 为 vol 20，静态卷）：二级定制 PIE U-Boot 镜像
  - `uboot_mode`（vol 21 / G3000T 为 vol 3，动态卷，1 LEB）：4 字节小端启动标志位
    - `0x00000000`（`custom`）：正常启动进入定制 U-Boot
    - `0x54525931`（`TRY1`）：单次试启动保护（进入 `bootm` 前自动回置 `STOK`，防新固件启动失败变砖）
    - `0x53544f4b`（`STOK`）：直接移交原厂系统启动（恢复原厂备份后使用）
  - `uboot_env` / `uboot_env_r`（vol 22/23 或 vol 1/2，16 KiB 双备份冗余动态卷）：持久化 U-Boot 环境变量
  - `owrt`（vol 24 / vol 0，动态卷）：OpenWrt / ImmortalWrt FIT 系统镜像（`.itb`）
  - `rootfs_data`（vol 25 / vol 5，动态卷）：占据剩余全部可用空间的 UBIFS 持久化覆盖层（自动为 Fastmap 保留 2 个 PEB；通过 Web Recovery 刷入新 `.itb` 时若不存在会自动创建）
  - `factory`（vol 26 / vol 4，64 KiB 静态卷）：统一格式的板级硬件身份与光校准 NVMEM 数据（由 `bcm685xx-factory` 生成）
- **统一内存加载地址**：`loadaddr=0x08000000`（避开内核 `0x02000000`、PMC `0x04000000` 与 PIE U-Boot `0x06000000`）
- **统一 U-Boot 命令与环境变量**：`bcm_boot`、`bcm_recovery`、`boot_default`（`openwrt` / `recovery`）、`boot_once`、`bcm_debug`、`bcm_egress_port`

### 烽火 HG5382A3 动态 164 MiB → 253 MiB 安全扩容机制

烽火 HG5382A3 原厂闪存被切分为 `image`（164 MiB）+ `ipg`（87 MiB）+ `factory`（2 MiB）。为避免在未备份原厂数据时就破坏原厂 `factory` 分区，定制 U-Boot 默认在 **原厂安全 164 MiB 模式**下启动；当你通过 Web Recovery 上传校验通过的 64 KiB `factory.bin` 后，在「UBI 管理」中点击 **「安全重建 UBI 并扩容至 253 MiB」**，U-Boot 将自动：
1. 清理原厂废弃卷并擦除 `ipg` 与原始 `factory` MTD；
2. 将 `loader` 分区 PEB 5 → PEB 2 原子切换为 3 分区 253 MiB `mtdparts`（同时自动将新布局通过设备树传递给 Linux 内核）；
3. 重新挂载完整 **253 MiB（约 235 MiB 可用）** 的 `ubi0`，彻底释放全部闪存空间。

---

## Web Recovery 救砖与「一键回原厂」

上电进入 U-Boot Web Recovery（电脑网线直连任意 LAN 口，设静态 IP `192.168.1.2/24`，浏览器访问 `http://192.168.1.1`），无需永久保留原厂系统卷即可享受 ~220+ MiB 完整空间，需要回原厂时随时进入 **「备份与回原厂」** 标签页恢复：

- **统一分片全闪存原厂恢复（三款机型通用）**：
  - 将此前备份的 256 MiB 整片 NAND 原厂备份（`mtd0-brcmnand-full.bin` 或 `nand0-main.bin`）按 4 MiB 分片流式写入；
  - 写入前执行严格的 2 MiB 头部身份预检（防误刷跨机型备份）；
  - **逐页跳过全 `0xFF` 空白页**（彻底杜绝 `brcmnand` 下 UBIFS/JFFS2 出现 `-74 ECC error`）；
  - 每块擦写均执行完整 PEB 回读校验；
  - **永久硬保护** SPL/`cferom` 引导区及尾部坏块表（BBT），并在最后一步原子提交 PEB 5 → PEB 2 `loader` 环境变量。
- **按卷原厂恢复（BCM68560）**：支持按原厂 `vol_id` 单独恢复各个原厂 UBI 卷并切换 `STOK` 移交启动。

---

## 编译指南

通过统一构建脚本，基于共享引擎为各款机型编译专属二进制文件（输出到 `output/<board>/u-boot.bin`）：

```sh
export CROSS_COMPILE=/你的工具链路径/aarch64-openwrt-linux-

# 编译单个机型：
./scripts/build-bcm685xx.sh tewa-1108v
./scripts/build-bcm685xx.sh fiberhome-hg5382a3
./scripts/build-bcm685xx.sh sony-g3000t
./scripts/build-bcm685xx.sh sony-g3000t-vmlinux

# 或一次性编译全部机型：
./scripts/build-bcm685xx.sh all
```

编译产物与校验和位于：`output/<board>/{u-boot.bin,u-boot.dtb,SHA256SUMS}`。

---

## 开源协议

遵循 **GNU General Public License v2.0 or later**（`GPL-2.0-or-later`）。详见 [LICENSE](LICENSE) 与 [COPYING](COPYING)。
