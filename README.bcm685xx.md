<!-- SPDX-License-Identifier: GPL-2.0+ -->
# bcm685xx-uboot — U-Boot 2026.07 for Broadcom BCM685xx

Custom second-stage U-Boot 2026.07 tree for **Broadcom BCM685xx** (`BCM68560_B1` /
`BCM6856` family) optical gateways with FLD-safe dual-boot, 4-port Ethernet
(2.5G `YT8821C` + 3×1G EGPHY), and embedded lwIP Web Recovery (`192.168.1.1`).

## Key Additions

- `drivers/net/bcm685xx_eth.c`, `bcm685xx_eth_hw.{c,h}`, `bcm685xx_xrdp_log.h`:
  Polled `DM_ETH` driver (`CONFIG_BCM685XX_ETH`) over XRDP/SBPM/BBH host channel
  supporting all 4 LAN ports including 2.5G `YT8821C` (MDIO 7 + `SGMIIPLUS2`
  MDIO 6 + `UNIMAC5`) and 3×1G internal EGPHY (`UNIMAC0..2`), with hot-plug
  port switching and clean SBPM handoff (`GL_BAC=0x60`).
- `board/broadcom/bcmbca/bcm685xx_boot.c`, `bcm685xx_httpd.c`, `bcm685xx_recovery.h`, `bcm685xx_factory.h`:
  - Active-low Reset button latching from early `board_init()` + `bootdelay`
    short-circuit into non-aborting Web Recovery (`192.168.1.1`) with built-in
    DHCP server and 6-LED marquee feedback.
  - Safe dual-boot between ImmortalWrt FIT (`owrt`) and stock firmware (`bootfs1/2`),
    with core-volume write protection (`loader` / `metadata1/2` / `bootfs1/2` / `factory`).
  - 64 KiB fixed-layout `factory` NVMEM validator & MAC provisioning.
- `dts/upstream/src/arm64/broadcom/bcmbca/bcm685xx-eth.dtsi`:
  Shared BCM685xx XRDP Ethernet DT node (`compatible = "brcm,bcm685xx-eth"`).
- Board profiles: `configs/tewa_1108v_defconfig`, `dts/upstream/src/arm64/broadcom/bcmbca/tewa-1108v.dts`.

## Build

```sh
CROSS_COMPILE=/path/to/aarch64-openwrt-linux-
make O=build ARCH=arm CROSS_COMPILE="$CROSS_COMPILE" tewa_1108v_defconfig
make O=build ARCH=arm CROSS_COMPILE="$CROSS_COMPILE" -j$(nproc)
```

Output binary: `build/u-boot.bin`.

## License

Licensed under the **GNU General Public License v2.0** (`GPL-2.0-only` / `GPL-2.0-or-later`). See [LICENSE](LICENSE) and [COPYING](COPYING).
