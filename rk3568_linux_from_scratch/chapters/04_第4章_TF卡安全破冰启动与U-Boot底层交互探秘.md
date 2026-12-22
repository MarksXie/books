# 第 4 章：TF 卡安全破冰启动与 U-Boot 底层交互探秘

上一章我们用纯上游源码亲手锻造出了 `idbloader.img` 和 `u-boot.itb`。本章我们将准备一张普通的 MicroSD（TF）卡（容量 `4GB ~ 64GB` 均可），用纯手工命令雕刻 GPT 分区表并写入主线 Bootloader，在 KickPi K1 Mini 上首次点亮属于您自己的主线 U-Boot，并逐行解剖串口启动日志与底层硬件探测命令。

---

## 4.1 关键硬件真相：为什么插了 TF 卡，RK3568 却可能依然启动原厂 eMMC？

在动手写卡前，必须先为您揭开瑞芯微芯片最容易让初学者困惑的**硬件启动优先级陷阱**！

许多玩过树莓派或全志平台的开发者想当然地认为“只要插上 TF 卡，芯片就会优先从 TF 卡启动”。**但在 RK3568 上，这是错的！**
RK3568B2 芯片内部只读 ROM（BootROM）写死的物理轮询顺序是：

$$\text{1. FSPI (SPI NOR/NAND)} \longrightarrow \text{2. eMMC (SDHCI)} \longrightarrow \text{3. MicroSD 卡 (SDMMC0)} \longrightarrow \text{4. USB OTG Maskrom}$$

**这意味着什么？**
因为您的 KickPi K1 Mini 板载 eMMC 的第 `64` 扇区（`32KB` 处）出厂时已经烧有原厂的 `idbloader`（带有合法的 `RKNS` 魔数头），所以即便您插上了做好的 TF 卡，BootROM 上电扫到第 2 顺位的 eMMC 发现合法签名，就会直接加载**板载 eMMC 里的原厂旧版 U-Boot**，根本走不到第 3 顺位的 TF 卡！

### 如何在不破坏原厂系统的前提下，优雅地让 BootROM 启动 TF 卡主线 U-Boot？

我们提供**两种 100% 安全可逆的方案**（任选其一即可）：

#### 方案 A（临时硬件屏蔽法：零写入，单次生效）
如果板卡丝印上标有针对 eMMC 的 **`MASKROM` 按键（或 `eMMC DIS` 跳针）**（注意区分：在瑞芯微电路设计中，`RECOVERY` 键接在 `SARADC_IN0`，由原厂 U-Boot 软件检测进入刷机；而真正的 `MASKROM` 键会将 eMMC 的时钟线 `EMMC_CLK` 短接到地 `GND`）：
- 按住 `MASKROM` 键不放 $\longrightarrow$ 插上电源 $\longrightarrow$ **0.5 秒后立即松手**！
- 上电瞬间 eMMC 因无时钟无响应，BootROM 立即跳过 eMMC 去扫第 3 顺位的 **TF 卡**！此时您已松手，TF 卡上的主线 U-Boot 顺利接管启动！

#### 方案 B（推荐·一劳永逸无损挂起法：备份前 16MB 后仅抹除 eMMC 的 `RKNS` 4KB 签名头）
如果板子上只有 `RECOVERY`（ADC 键）而没有引出独立的 `MASKROM` 按键，每次拆外壳用镊子短接测试点太麻烦。我们可以在第 1 章登录板载原厂系统时，执行两行极其精妙的命令：

```bash
# 1. 在原厂系统中，将板载 eMMC 前 16MB (包含 GPT 表头与原厂全部引导区) 完整备份出来传回笔记本保存！
[Board-RK3568]# dd if=/dev/mmcblk0 of=/tmp/vendor_emmc_first16M.bin bs=1M count=16 conv=fsync
# (请务必用 scp 将 /tmp/vendor_emmc_first16M.bin 拉回 Ubuntu 笔记本 ~/rk3568-ws/hw-probe/ 妥善保存！)

# 2. 仅将 eMMC 第 64 扇区开始的 8 个扇区 (4KB，即原厂 idbloader 的 RKNS 魔数头) 填零！
[Board-RK3568]# dd if=/dev/zero of=/dev/mmcblk0 bs=512 seek=64 count=8 conv=fsync
```

**为什么这招堪称神来之笔？**
- 扇区 `0 ~ 33` 的原厂 GPT 分区表**分毫无损**！
- 偏移 `16MB` 之后的几个 GB 原厂内核与根文件系统数据**分毫无损**！
- 仅仅因为第 `64` 扇区的 `RKNS` 四字节签名变成了 `0x00000000`，BootROM 上电检查 eMMC 时认为“此处无引导程序”，于是 **毫秒级自动跳转去启动您插在卡槽里的 TF 卡主线 U-Boot**！
- 万一哪天您想恢复板载原厂系统启动，只需在主线 Linux 里把备份的 `vendor_emmc_first16M.bin` 从 `seek=64` 写回，1 秒钟原样复活！

---

## 4.2 步骤一：在 Ubuntu 26.04 笔记本上安全识别 MicroSD 卡

> [!CAUTION]
> **防误刷宿主机硬盘最高警戒**：执行后续任何分区或 `dd` 命令前，请严格核对块设备名！

先不要把读卡器插进笔记本，执行一次 `lsblk`；然后将装有 TF 卡的 USB 读卡器（或笔记本内置 SD 卡槽）插入 Ubuntu 26.04 笔记本，再执行一次：

```bash
[Host-Ubuntu]$ lsblk -o NAME,MAJ:MIN,RM,SIZE,RO,TYPE,TRAN,MODEL,MOUNTPOINT
```

**如何 100% 确认哪个是您的 TF 卡**：
1. 看 `RM`（Removable 可移动标志）列为 `1`，或 `TRAN` 列为 `usb` / `mmc`；
2. 看 `SIZE` 列与您手头 TF 卡容量一致（例如 16GB 卡显示 `14.9G`，32GB 卡显示 `29.7G`）；
3. 假设识别出的整盘设备名为 `/dev/sdb`（如果是内置卡槽可能是 `/dev/mmcblk0`，注意区分其分区名格式为 `/dev/sdb1` vs `/dev/mmcblk0p1`）。我们在当前终端用一个变量锁定它，并先卸载 Ubuntu 桌面可能自动挂载的旧分区：

```bash
# 请务必将 /dev/sdX 替换为您通过 lsblk 亲眼确认的真实 TF 卡整盘路径（不带分区数字！）
[Host-Ubuntu]$ export SDCARD="/dev/sdX"
[Host-Ubuntu]$ sudo umount ${SDCARD}* 2>/dev/null || true
```

---

## 4.3 步骤二：纯手工雕刻 GPT 分区表并烧写主线 Bootloader

### 1. 为什么要先做 GPT 分区再 `dd` 烧写 Bootloader？
如果反过来——先往扇区 `64` 写了 Bootloader，再用某些老旧分区工具去“初始化整盘”，个别工具可能会清空前 `1MB` 数据从而误伤扇区 `64` 的 `idbloader.img`。因此，标准工序永远是：**先清空旧表并建立避开前 `16MB` 的 GPT 分区表 $\longrightarrow$ 再向 `64` 和 `16384` 裸扇区精确注入 Bootloader $\longrightarrow$ 最后格式化文件系统分区**。

### 2. 使用 `sgdisk` 创建符合 Rockchip 规范的 GPT 分区表（逐参数精讲）

在这张破冰调试 TF 卡上，我们先划分一个 `256MB` 的第 1 分区（`boot`，用于存放第 5 章的 `boot.scr` 网络调试脚本或本地测试内核），剩余空间留作第 2 分区（`rootfs` 备用）：

```bash
# 1. 彻底擦除卡上原有的残留 MBR / GPT 头与尾部备份头 (-Z = zap-all)
[Host-Ubuntu]$ sudo sgdisk -Z ${SDCARD}

# 2. 创建第 1 分区 (boot): 起始扇区 32768 (16MB 处)，结束扇区 557055 (共 524288 扇区 = 256MB)
[Host-Ubuntu]$ sudo sgdisk -n 1:32768:557055 -c 1:boot -t 1:8300 -A 1:set:2 ${SDCARD}

# 3. 创建第 2 分区 (rootfs): 起始扇区 557056 (272MB 处)，结束扇区 0 (自动延伸至卡末尾预留备份GPT前)
[Host-Ubuntu]$ sudo sgdisk -n 2:557056:0 -c 2:rootfs -t 2:8305 ${SDCARD}

# 4. 通知 Linux 内核重新读取分区表，并打印核验结果
[Host-Ubuntu]$ sudo partprobe ${SDCARD}
[Host-Ubuntu]$ sudo sgdisk -p ${SDCARD}
```

**每一个参数的底层含义拆解**：
- `-n 1:32768:557055`：`-n <分区号>:<起始扇区>:<结束扇区>`。为什么从 `32768` 开始？因为 `32768 × 512 Bytes = 16,777,216 Bytes = 16 MB`，把前 `16MB` 完完整整留给扇区 `64` 的 `idbloader.img` 和扇区 `16384` 的 `u-boot.itb`！为什么结束于 `557055`？因为 `32768 + (256 × 1024 × 2) - 1 = 557055`！
- `-c 1:boot`：将 GPT 分区名称（PARTLABEL）设为 `boot`。
- `-t 1:8300` / `-t 2:8305`：设置 GPT 类型 GUID，`8300` 代表标准 Linux 文件系统，`8305` 代表 Linux ARM64 Root（`aarch64` Discoverable Partitions 规范）。
- **`-A 1:set:2`（极易漏掉的细节！）**：置位 GPT 属性标志的第 `2` 位——**`Legacy BIOS Bootable`**！主线 Denx U-Boot 的标准启动扫描器（`bootstd`）在遍历磁盘分区寻找 `boot.scr` 或 `extlinux/extlinux.conf` 时，会优先扫描带有该可启动标志位的分区！

### 3. 使用 `dd` 将 `idbloader.img` 与 `u-boot.itb` 精确写入裸扇区

```bash
[Host-Ubuntu]$ cd ~/rk3568-ws/out

# 写入一级+二级引导 idbloader.img 至第 64 扇区 (偏移 32KB)
[Host-Ubuntu]$ sudo dd if=idbloader.img of=${SDCARD} bs=512 seek=64 conv=fsync status=progress

# 写入三级引导容器 u-boot.itb (含 TF-A BL31 + U-Boot) 至第 16384 扇区 (偏移 8MB)
[Host-Ubuntu]$ sudo dd if=u-boot.itb of=${SDCARD} bs=512 seek=16384 conv=fsync status=progress
```

**参数级精讲**：
- `bs=512`：指定块大小（Block Size）严格等于 1 个标准磁盘扇区（`512` 字节）。
- `seek=64` 与 `seek=16384`：**注意区分 `seek` 与 `skip`！** `seek` 表示在**输出目标（`of=`，即 TF 卡）**上向后跳过指定数量的块再开始写（绝不触碰扇区 `0~33` 刚建好的 GPT 分区表！）；而 `skip` 是跳过输入文件开头，千万别写错成 `skip`！
- `conv=fsync`：强制操作系统内核把页缓存（Page Cache）里的数据真正刷入 TF 卡闪存颗粒后再返回提示符，防止您立刻拔读卡器导致写入残缺！

### 4. 格式化第 1 分区为 `ext4` 备用
```bash
# 注意：如果您的 SDCARD 是 /dev/sdb，第1分区是 /dev/sdb1；若是 /dev/mmcblk0，则是 /dev/mmcblk0p1
[Host-Ubuntu]$ sudo mkfs.ext4 -F -L "boot" ${SDCARD}1
[Host-Ubuntu]$ sync
```

现在，安全拔下读卡器，取出 TF 卡，将其插入断电状态下的 KickPi K1 Mini 卡槽中！

---

## 4.4 步骤三：插卡上电！逐行解剖串口四级启动日志

在 Ubuntu 26.04 笔记本上打开串口监听：
```bash
[Host-Ubuntu]$ picocom -b 1500000 -d 8 -p n -f n /dev/ttyUSB0
```

给 KickPi K1 Mini 插上电源，同时**连续轻敲笔记本键盘上的回车键（或空格键）**以打断 U-Boot 的 2 秒自动倒计时，停留在 `=>` 命令行提示符下！

现在，让我们像外科医生一样，把屏幕上刷出的短短几十行日志按阶段逐段拆解——您看到的每一行都是第 3 章三大组件接力运行的确凿证据：

```text
# ==================== 【第 1 棒：rkbin 闭源 DDR TPL 阶段】 ====================
DDR Version V1.21 20240304
In
ddrconfig:7
LPDDR4, 324MHz
BW=32 Col=10 Bk=8 CS0 Row=16 CS=1 Die BW=16 Size=2048MB
tdqss: cs0 dqs0: 48ps, dqs1: 72ps, dqs2: 48ps, dqs3: 72ps, 
change to: 1560MHz(final freq)
out
```
- **解读**：BootROM 在 TF 卡第 `64` 扇区找到了 `idbloader.img`，将前半截 DDR TPL 加载进 SRAM 运行。它检测出板载 32 位宽 LPDDR4 颗粒，完成了眼图延时训练（`tdqss`），将内存频率稳定推上最高速 **`1560MHz`**，测出真实物理容量（如 `2048MB` 或 `4096MB`），打印 `out` 返回 BootROM！

```text
# ==================== 【第 2 棒：主线 Denx U-Boot SPL 阶段】 ====================
U-Boot SPL 2025.01 (Dec 01 2026 - 14:45:12 +0800)
Trying to boot from MMC2
```
- **解读**：紧接着，由我们亲手编译的主线 **U-Boot SPL** 启动！它检测到当前是从外置 TF 卡（在 SPL 中编号为 `MMC2`）启动，随即去读取 TF 卡第 `16384` 扇区的 `u-boot.itb`，将其中的 `BL31` 搬运至 `0x00040000`，将 `U-Boot Proper` 搬运至 `0x00a00000`！

```text
# ==================== 【第 3 棒：主线 Trusted Firmware-A BL31 阶段】 ====================
NOTICE:  BL31: v2.12.0(release):v2.12-dirty
NOTICE:  BL31: Built : 14:40:05, Dec  1 2026
```
- **解读**：看到这两行 `NOTICE: BL31:` 了吗？这证明不再是瑞芯微多年前的老旧二进制，而是您刚刚从 ARM 官方仓库编译的开源主线 `TF-A` 已成功接管 `EL3` 安全监控层，初始化完 GICv3 中断与 PSCI 多核唤醒接口后，降权跳转进入 `EL2`！

```text
# ==================== 【第 4 棒：主线 Denx U-Boot Proper 阶段】 ====================
U-Boot 2025.01 (Dec 01 2026 - 14:45:12 +0800)

Model: Rockchip RK3568 EVB1 DDR4 V10 Board
DRAM:  2 GiB (effective 2 GiB)
Core:  312 devices, 27 uclasses, devicetree: separate
MMC:   mmc@fe2b0000: 1, mmc@fe310000: 0
Loading Environment from nowhere... OK
In:    serial@fe660000
Out:   serial@fe660000
Err:   serial@fe660000
Net:   eth0: ethernet@fe2a0000
Hit any key to stop autoboot:  0 
=> 
```
- **解读**：
  - `DRAM: 2 GiB`（或 `4 GiB`）：U-Boot 成功从 TPL 继承了完整可用内存；
  - `MMC: mmc@fe2b0000: 1, mmc@fe310000: 0`：`fe310000`（`sdhci` 板载 eMMC）被识别为 `mmc 0`，`fe2b0000`（`sdmmc0` TF 卡）被识别为 `mmc 1`；
  - **`Net: eth0: ethernet@fe2a0000`**：我们在第 3 章追加的 `gmac0` 设备树与 Realtek PHY 驱动成功挂载！这为第 5 章千兆网口秒级拉取内核铺平了道路！

---

## 4.5 步骤四：U-Boot 底层交互探秘实战（必学五大神技）

既然停在了 `[U-Boot]=>` 提示符下，千万别急着走，敲下以下 5 条命令亲手触摸底层硬件：

### 1. 查看芯片物理内存地图：`bdinfo`
```text
[U-Boot]=> bdinfo
```
观察输出中的 `DRAM bank = 0x00000000` -> `start = 0x00200000`！看到为什么起始可用地址是 `0x00200000`（`2MB` 处）而不是 `0x00000000` 了吗？因为前 `2MB`（`0x00000000 ~ 0x001fffff`）已经被 U-Boot 自动保护起来留给刚才驻留在后台的 `TF-A BL31` 了！这也再次印证了我们在 `CONVENTIONS.md` 中将内核放在 `0x02080000` 的科学性。

### 2. 探测板载 eMMC 与 TF 卡硬件信息：`mmc` 与 `part`
```text
[U-Boot]=> mmc list
[U-Boot]=> mmc dev 0
[U-Boot]=> mmc info
[U-Boot]=> mmc dev 1
[U-Boot]=> part list mmc 1
```
- `mmc dev 0` + `mmc info`：切到板载 eMMC，查看其颗粒总线位宽（`Bus Width: 8-bit`）、工作模式（`HS200`）与真实物理容量；
- `part list mmc 1`：列出我们刚才用 `sgdisk` 在 TF 卡上雕刻的 `boot`（起始 `0x8000` 即 `32768`）与 `rootfs` 两个 GPT 分区及 `Boot` 标志！

### 3. 查看驱动模型挂载树：`dm tree`
```text
[U-Boot]=> dm tree
```
这会打印出一棵漂亮的硬件树，清晰展示 `clock`、`pinctrl`、`gpio`、`mmc`、`ethernet` 各个控制器是否已绑定驱动（`[ + ]` 号代表已激活 probed）。如果未来某个外设在 U-Boot 下不工作，敲一下 `dm tree` 就能一眼定位是少了驱动还是设备树没开！

### 4. 直接读取 RK3568 芯片硬件寄存器：`md.l`
想亲手验证芯片型号寄存器吗？RK3568 的 PMUGRF（电源管理通用寄存器文件）基地址位于 `0xfdc20000`，偏移 `0x100` 处存放着芯片版本 ID（`SOC_CON0` / Chip ID）：
```text
[U-Boot]=> md.l 0xfdc20100 4
```
`md.l`（Memory Display Long，按 32 位字读取）让您无需写一行 C 代码，直接在串口里读写 SoC 内部任何外设寄存器！

---

## 4.6 常见踩坑与排错指南

| 故障现象 | 根本原因剖析 | 精准解决步骤 |
| :--- | :--- | :--- |
| 打印完 `Trying to boot from MMC2` 后卡死不动或报 `SPL: failed to boot from all boot devices` | 只刷了 `idbloader.img` 忘了刷 `u-boot.itb`，或者 `u-boot.itb` 的 `seek=` 扇区号算错没写在 `16384` | 重新核对执行 `sudo dd if=u-boot.itb of=${SDCARD} bs=512 seek=16384 conv=fsync` |
| U-Boot 启动显示 `Net: No ethernet found.` | 1. 第 3 章未开启 `CONFIG_DWC_ETH_QOS=y` / `CONFIG_DWC_ETH_QOS_ROCKCHIP=y`；<br>2. 您的 K1 Mini 硬件版本使用的是 `gmac1` (`ethernet@fe010000`) 而非 `gmac0` | 回头核查第 1 章导出的 `vendor_running.dts` 中究竟是 `fe2a0000` 还是 `fe010000` 为 `"okay"`，修正 `-u-boot.dtsi` 中对应的节点及复位 GPIO 后重新 `make` U-Boot |

破冰大功告成！您已经在完全不碰板载原厂系统的前提下，用纯主线 Bootloader 彻底掌控了这块 KickPi K1 Mini。下一章，我们将插上一根网线，搭建起**改完内核/设备树 5 秒上板验证**的 TFTP + NFS 极速热调试流水线！
