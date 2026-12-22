# 第 12 章：量产级 GPT 镜像手工封装与 eMMC Maskrom 烧录固化

走过前 11 章的硬核征途，我们已经在 KickPi K1 Mini 上调通了从主线 Bootloader、主线 Linux 6.12 LTS 内核、手写完整设备树到 Ubuntu ARM64 系统的每一颗螺丝钉。但目前系统还依赖网线挂载宿主机 NFS，或插着破冰调试 TF 卡。

在本书的收官之章，我们将完成最后两件极具工程成就感的大事：
1. **纯手工铸造单文件可启动 GPT 磁盘镜像（`kickpi-k1-mini-ubuntu-mainline.img`）**：不仅字节级透明地把 `idbloader.img`、`u-boot.itb`、`Image`、`.dtb` 与完整 Ubuntu 根文件系统组装进同一个镜像文件，还为它注入**首次开机自动无损撑满任意容量 eMMC 的量产级自扩容服务**；
2. **彻底揭秘瑞芯微 USB Maskrom 刷机底层协议**，在您的 Ubuntu 26.04 笔记本上使用开源 `rkdeveloptool`，将这枚镜像正式固化进开发板板载 **eMMC** 闪存中，实现拔掉一切调试线与 TF 卡后的完美独立冷启动！

---

## 12.1 步骤一：打包前对 Ubuntu 根文件系统的三项量产化收尾

在宿主机上将 `~/rk3568-ws/rootfs-ubuntu` 封装进磁盘镜像前，必须完成以下三项关键收尾配置：

### 1. 移除第 9 章 NFS 调试期专用的网卡屏蔽配置
第 9 章为了防止 NFS 断连，我们让 `NetworkManager` 忽略了 `eth0`。现在系统即将住进板载 eMMC，删除该临时文件即可让千兆网口开机即享全自动插线 DHCP 上网：
```bash
[Host-Ubuntu]$ export RK_WS="${HOME}/rk3568-ws"
[Host-Ubuntu]$ sudo rm -f "${RK_WS}/rootfs-ubuntu/etc/NetworkManager/conf.d/99-unmanaged-nfs.conf"
# 同时删除阶段二跨架构构建时可能借放在里面的宿主机静态模拟器二进制（Ubuntu 26.04 下无此文件时 rm -f 会静默跳过）
[Host-Ubuntu]$ sudo rm -f "${RK_WS}/rootfs-ubuntu/usr/bin/qemu-aarch64-static"
```

### 2. 编写基于固定 `PARTUUID` 的防漂移 `/etc/fstab`
为什么生产级系统的 `/etc/fstab` 和 `extlinux.conf` 绝不写 `root=/dev/mmcblk0p2`，而要写 **`PARTUUID=...`**？
因为当用户日后偶尔往卡槽插了一张带分区的 TF 卡再开机时，万一设备树别名改动或 USB 读卡器介入，块设备编号一旦变动就会挂错盘；而 GPT 分区表中写入的 128 位全局唯一标识符 **`PARTUUID=614e0000-0000-4b53-8000-1d28000054a9`**（ARM64 根分区标准 UUID 示例）是刻在分区表里的身份证，无论插多少块盘都 100% 唯一命中！

```bash
[Host-Ubuntu]$ sudo tee "${RK_WS}/rootfs-ubuntu/etc/fstab" > /dev/null << 'EOF'
# <file system>                                 <mount point> <type> <options>            <dump> <pass>
PARTUUID=614e0000-0000-4b53-8000-1d28000054a9   /             ext4   defaults,noatime     0      1
LABEL=boot                                      /boot         ext4   defaults,noatime     0      2
EOF
[Host-Ubuntu]$ sudo mkdir -p "${RK_WS}/rootfs-ubuntu/boot"
```
- **`noatime` 闪存延寿优化**：默认 Linux 每次**仅仅读取**一个文件都会往 eMMC 写一次元数据更新“最后访问时间（atime）”，产生大量无意义的闪存擦写损耗。加上 `noatime` 可显著提升 eMMC 寿命与随机读取性能！

### 3. 编写量产级“首次启动全自动扩容 eMMC”服务（`firstboot-expand`）
假设我们在宿主机上制作了一个 **`4GB`** 大小的 `.img` 镜像文件。当用 `rkdeveloptool` 把这 `4GB` 镜像原样烧进一块 **`16GB` 或 `32GB` 的板载 eMMC** 后，默认根分区依然只有不到 `3.7GB`，后面二十多 GB 的闪存空间全处于未分配闲置状态，而且 GPT 的备份分区表头还卡在 `4GB` 处而不是 `32GB` 磁盘的最末尾！

我们在 `rootfs-ubuntu` 中植入一个精巧的 `systemd` 单次自毁型扩容脚本——**板子从 eMMC 第一次冷启动时，2 秒钟内自动修好尾部 GPT 表、把第 2 分区拉满整块 eMMC 并在线热扩容 `ext4` 文件系统，随后立刻关闭自己，以后开机再也不重复执行！**

```bash
[Host-Ubuntu]$ sudo tee "${RK_WS}/rootfs-ubuntu/usr/local/sbin/firstboot-rootfs-expand.sh" > /dev/null << 'EOF'
#!/bin/bash
set -e

# 动态找出当前挂载为根目录 '/' 的真实块设备名（如 /dev/mmcblk0p2）与所属整盘（如 /dev/mmcblk0）
ROOT_PART=$(findmnt -n -o SOURCE /)
DISK_DEV="/dev/$(lsblk -no PKNAME "${ROOT_PART}")"
PART_NUM=$(echo "${ROOT_PART}" | grep -o '[0-9]*$')

echo "[FirstBoot] Moving backup GPT header to the true end of ${DISK_DEV} ..."
sgdisk -e "${DISK_DEV}"

echo "[FirstBoot] Expanding partition ${PART_NUM} on ${DISK_DEV} to 100% capacity ..."
growpart "${DISK_DEV}" "${PART_NUM}" || true

echo "[FirstBoot] Resizing ext4 filesystem online on ${ROOT_PART} ..."
resize2fs "${ROOT_PART}"

# 任务圆满完成，永久禁用自身 systemd 服务！
systemctl disable firstboot-rootfs-expand.service
echo "[FirstBoot] Rootfs expansion completed successfully!"
EOF

[Host-Ubuntu]$ sudo chmod +x "${RK_WS}/rootfs-ubuntu/usr/local/sbin/firstboot-rootfs-expand.sh"

# 创建对应的 systemd 服务单元并启用开机自启软链接
[Host-Ubuntu]$ sudo tee "${RK_WS}/rootfs-ubuntu/etc/systemd/system/firstboot-rootfs-expand.service" > /dev/null << 'EOF'
[Unit]
Description=Expand Rootfs Partition to Fill Entire eMMC/SD on First Boot
DefaultDependencies=no
After=systemd-remount-fs.service
Before=multi-user.target

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/firstboot-rootfs-expand.sh
StandardOutput=journal+console

[Install]
WantedBy=multi-user.target
EOF

[Host-Ubuntu]$ sudo ln -sf /etc/systemd/system/firstboot-rootfs-expand.service \
    "${RK_WS}/rootfs-ubuntu/etc/systemd/system/multi-user.target.wants/firstboot-rootfs-expand.service"
```

---

## 12.2 步骤二：纯手工铸造完整可启动 GPT 磁盘镜像

下面我们将每一步拆开详解（自动化合集版已为您备好在 [`companion_src/scripts/pack_gpt_sdcard_emmc.sh`](../companion_src/scripts/pack_gpt_sdcard_emmc.sh)，既可分步亲手体验，也可一键运行脚本复现！）。

### 1. 用 `truncate` 秒建 `4GB` 稀疏空白文件（Sparse File）
为什么不用 `dd if=/dev/zero of=xxx.img bs=1M count=4096`？因为 `dd` 会实打实往您笔记本 SSD 里写满 `4GB` 的零，既慢又费盘；而 **`truncate -s 4096M`** 利用 Linux `ext4` 文件系统的**稀疏空洞特性**，0.01 秒即可建好逻辑大小 `4096MB`、但实际尚未写入处不占物理空间的镜像载体！

```bash
[Host-Ubuntu]$ export OUT_IMG="${RK_WS}/out/kickpi-k1-mini-ubuntu-mainline.img"
[Host-Ubuntu]$ rm -f "${OUT_IMG}"
[Host-Ubuntu]$ truncate -s 4096M "${OUT_IMG}"
```

### 2. 在镜像文件上雕刻 GPT 分区表与固定 `PARTUUID`
```bash
[Host-Ubuntu]$ sgdisk -Z "${OUT_IMG}"
# 第 1 分区 boot: 16MB ~ 272MB (256MB)，置位 Legacy BIOS Bootable 属性位 2 供主线 U-Boot 自动检索
[Host-Ubuntu]$ sgdisk -n 1:32768:557055 -c 1:boot -t 1:8300 -A 1:set:2 "${OUT_IMG}"
# 第 2 分区 rootfs: 272MB ~ 镜像末尾，强制锁定 PARTUUID 与 fstab / extlinux.conf 完全匹配！
[Host-Ubuntu]$ sgdisk -n 2:557056:0 -c 2:rootfs -t 2:8305 \
    -u 2:614e0000-0000-4b53-8000-1d28000054a9 "${OUT_IMG}"
```

### 3. 向镜像前 `16MB` 裸扇区注入主线 Bootloader（千万别漏 `conv=notrunc`！）

```bash
[Host-Ubuntu]$ dd if="${RK_WS}/out/idbloader.img" of="${OUT_IMG}" bs=512 seek=64    conv=notrunc,fsync
[Host-Ubuntu]$ dd if="${RK_WS}/out/u-boot.itb"    of="${OUT_IMG}" bs=512 seek=16384 conv=notrunc,fsync
```
> **生死参数警告：`conv=notrunc`（Do Not Truncate Output File）**！
> 第 4 章往真实物理硬件 `/dev/sdb` 写数据时，物理 TF 卡不会变小；但现在 `of=` 是一个**普通磁盘文件 `xxx.img`**！如果您漏写了 **`conv=notrunc`**，`dd` 写完 `u-boot.itb` 后会把后面的 `3.99GB` 文件直接咔嚓截断删掉，整个 `4GB` 镜像瞬间缩水报废成 `9MB`！切记操作镜像文件必加 `conv=notrunc`！

### 4. 使用 `losetup -Pf` 映射回环分区并灌入 `boot` 与完整 `Ubuntu` 系统

普通镜像文件不能直接按分区挂载，Linux 内核提供了 **Loop 回环设备驱动**：`losetup -Pf --show` 会将 `xxx.img` 虚拟成一块真实的磁盘（例如 `/dev/loop12`），并自动扫描里面的 GPT 表生成子分区块设备 **`/dev/loop12p1`** 与 **`/dev/loop12p2`**！

```bash
[Host-Ubuntu]$ LOOP_DEV=$(sudo losetup -Pf --show "${OUT_IMG}")
[Host-Ubuntu]$ echo "Mapped loop device: ${LOOP_DEV}"

# 格式化两个分区为 ext4 并打上卷标
[Host-Ubuntu]$ sudo mkfs.ext4 -F -L "boot"   "${LOOP_DEV}p1"
[Host-Ubuntu]$ sudo mkfs.ext4 -F -L "rootfs" "${LOOP_DEV}p2"

# 1. 挂载并填充 boot 分区 (内核 Image + 板级 DTB + 标准 extlinux.conf 引导菜单)
[Host-Ubuntu]$ sudo mkdir -p /mnt/rk_boot /mnt/rk_root
[Host-Ubuntu]$ sudo mount "${LOOP_DEV}p1" /mnt/rk_boot
[Host-Ubuntu]$ sudo mkdir -p /mnt/rk_boot/extlinux
[Host-Ubuntu]$ sudo cp "${RK_WS}/linux/arch/arm64/boot/Image" /mnt/rk_boot/Image
[Host-Ubuntu]$ sudo cp "${RK_WS}/linux/arch/arm64/boot/dts/rockchip/rk3568-kickpi-k1-mini.dtb" /mnt/rk_boot/

[Host-Ubuntu]$ sudo tee /mnt/rk_boot/extlinux/extlinux.conf > /dev/null << 'EOF'
default KickPi-K1-Mini-Ubuntu-Mainline
timeout 20
menu title KickPi K1 Mini (RK3568B2) Mainline Boot Menu

label KickPi-K1-Mini-Ubuntu-Mainline
    menu label Ubuntu LTS ARM64 (Mainline Linux 6.12 LTS)
    linux /Image
    fdt /rk3568-kickpi-k1-mini.dtb
    append earlycon=uart8250,mmio32,0xfe660000 console=ttyS2,1500000n8 console=tty1 root=PARTUUID=614e0000-0000-4b53-8000-1d28000054a9 rootfstype=ext4 rootwait rw
EOF

[Host-Ubuntu]$ sync && sudo umount /mnt/rk_boot

# 2. 挂载并使用 rsync -aHAX 完整灌入 Ubuntu ARM64 根文件系统
[Host-Ubuntu]$ sudo mount "${LOOP_DEV}p2" /mnt/rk_root
[Host-Ubuntu]$ sudo rsync -aHAX --info=progress2 "${RK_WS}/rootfs-ubuntu/" /mnt/rk_root/
[Host-Ubuntu]$ sync && sudo umount /mnt/rk_root

# 3. 解除回环设备映射
[Host-Ubuntu]$ sudo losetup -d "${LOOP_DEV}"
```

**为什么这里必须用 `sudo rsync -aHAX`？**
- `-a`：归档模式，保留软链接、设备号、属主 UID/GID、权限位（如 `sudo` 的 `4755` SUID 位）与时间戳；
- `-H`：保留硬链接；
- `-A` 与 `-X`：**保留 POSIX ACL 与 Linux 扩展文件属性（Extended Attributes / Capabilities）**！例如在现代 Ubuntu 中，普通用户之所以不加 `sudo` 就能运行 `ping` 发 ICMP 原始套接字，全靠 `/bin/ping` 文件上附带的 `cap_net_raw+ep` 扩展属性！用普通 `cp -r` 会丢失该属性导致普通用户 `ping` 报错 `Operation not permitted`，而 `rsync -aHAX` 能 100% 完美无损克隆！

现在看一眼 `${RK_WS}/out/kickpi-k1-mini-ubuntu-mainline.img`——**这一枚单文件镜像，同时兼容直接 `dd` 写进 TF 卡启动，以及用 `rkdeveloptool` 烧进板载 eMMC 启动！**

---

## 12.3 步骤三：USB Maskrom 底层刷机协议揭秘与板载 eMMC 烧录固化

### 1. 准备硬件：进入干净的 USB Maskrom 模式
1. 先给 KickPi K1 Mini **断电**，并**拔出卡槽里的破冰 TF 卡**！
2. 准备一根双公头 USB 线（或 Type-C 数据线，取决于您 K1 Mini 修订版的 **USB OTG 烧录口**物理形态——注意一定要插标有 **`OTG`** 字样的那个口，插普通 HOST 口无法刷机！），一头插开发板 OTG 口，另一头插您的 Ubuntu 26.04 笔记本。
3. **触发进入 Maskrom**：
   - 如果您在第 4 章采用了**“方案 B（抹除 eMMC 第 64 扇区 `RKNS` 头）”**，此时拔掉 TF 卡后，您甚至连任何按键都不用按，**直接给开发板上电，芯片在 eMMC 和 TF 卡都找不到引导头，0.1 秒自动进入 USB Maskrom 模式！**
   - 如果板载 eMMC 里还有原厂引导头，则**按住板上的 `MASKROM`（或 `RECOVERY`）键不放 $\rightarrow$ 插上电源 $\rightarrow$ 2 秒后松手**。

在 Ubuntu 26.04 笔记本终端检验设备是否已被我们在第 2 章编译的 `rkdeveloptool` 免 `sudo` 识别：
```bash
[Host-Ubuntu]$ rkdeveloptool ld
```
**预期输出**：
```text
DevNo=1	Vid=0x2207,Pid=0x350a,LocationID=xxx	Maskrom
```
*(若显示 `Loader` 亦可烧录，或在串口原厂 U-Boot 下输入 `rockusb 0 mmc 0` 主动进入烧录态，但 `Maskrom` 模式最为底层纯净！)*

### 2. 底层揭秘：为什么不能直接写镜像，而必须先敲 `rkdeveloptool db`？
很多新手一上来直接敲 `rkdeveloptool wl 0 xxx.img`，结果报错 `Write LBA failed!`。
**底层硬件原因**：当 RK3568 刚停在内部 `Maskrom` 时，它只运行在芯片内部几十 KB 的只读 ROM 里，**外部 LPDDR4 内存还没初始化，eMMC 闪存控制器也还没初始化，USB 甚至只跑在最基础的控制传输模式**！
因此，第一步必须执行 **`db`（Download Boot）** 命令，把第 3 章提取合成的 **`MiniLoaderAll.bin`** 通过 USB 塞进芯片 SRAM 运行起来——由它初始化好 `1560MHz` 内存和 `200MHz` eMMC 控制器，并变身为高速 USB Bulk 烧录接收端！

### 3. 执行三连击烧录命令，固化进板载 eMMC！

```bash
[Host-Ubuntu]$ cd ~/rk3568-ws/out

# 第 1 步 (db = Download Boot): 下载 MiniLoader 进芯片初始化 DDR 与高速 eMMC 通道
[Host-Ubuntu]$ rkdeveloptool db MiniLoaderAll.bin

# 等待 1 秒握手完成后，可选择查看检测到的板载 eMMC 闪存颗粒容量信息 (rfi = Read Flash Info)
[Host-Ubuntu]$ sleep 1 && rkdeveloptool rfi

# 第 2 步 (wl = Write LBA): 从 eMMC 绝对起始扇区 0 开始，整盘写入我们铸造的完整 GPT 镜像！
[Host-Ubuntu]$ rkdeveloptool wl 0 kickpi-k1-mini-ubuntu-mainline.img

# 第 3 步 (rd = Reset Device): 发送硬件软复位指令，让开发板立即从板载 eMMC 独立重启！
[Host-Ubuntu]$ rkdeveloptool rd
```

**烧录速率体验**：在高速 USB 通道与板载 eMMC 配合下，`4GB` 镜像不到 1 ~ 2 分钟即可 `100%` 刷写完毕！

---

## 12.4 终极时刻：板载 eMMC 独立冷启动与十项全能验收清单

拔掉 USB OTG 刷机线，确认 TF 卡槽空空如也，看着串口与 HDMI 显示器——
- **0.2 秒**：`DDR Version V1.21 ... 1560MHz` 闪现；
- **0.6 秒**：主线 `U-Boot SPL` -> 主线 `TF-A BL31` -> 主线 `U-Boot 2025.01` 自动从 `mmc 0`（板载 eMMC）读取 `/extlinux/extlinux.conf`；
- **2.0 秒**：主线 `Linux 6.12 LTS` 加载您亲手编写的 `rk3568-kickpi-k1-mini.dtb`，唤醒四核 CPU、VOP2 HDMI 与全套外设；
- **4.5 秒**：`[FirstBoot] Expanding partition 2 on /dev/mmcblk0 to 100% capacity ...` 自动将根分区瞬间撑满您整块 `16GB / 32GB` 板载 eMMC！
- **6.0 秒**：HDMI 屏幕与串口同时弹出干净利落的 `kickpi-k1-mini login:`！

登录您亲手从零创造的这套完整 Linux 操作系统，对照下表逐一打勾，享受满分的工程师荣耀吧：

| 序号 | 验收子系统 | 终端验收命令 | 满分通过标准 |
| :---: | :--- | :--- | :--- |
| **01** | **内核与设备树身份** | `uname -a && tr -d '\0' < /proc/device-tree/model; echo` | 输出 `Linux 6.12.x aarch64` 与 `KickPi K1 Mini (RK3568B2 Mainline)` |
| **02** | **四核调频与 PSCI** | `lscpu` | 显示 `4` 颗 `Cortex-A55` 在线，最高主频 `1992.0000 MHz` |
| **03** | **eMMC 自动满盘扩容** | `df -h /` | 根分区 `/dev/mmcblk0p2` 总容量已撑满整块板载 eMMC（如 `15G` / `29G`） |
| **04** | **芯片硅温与心跳灯** | `cat /sys/class/thermal/thermal_zone0/temp` | 正常读出实时温度（如 `41000`），板载绿色状态灯规律双闪心跳 |
| **05** | **千兆以太网满速** | `ethtool eth0 \| grep Speed` | 显示 `Speed: 1000Mb/s`，插网线自动获取 IP 上网 |
| **06** | **USB 3.0 超高速枚举** | 插入 USB3 U 盘执行 `lsusb -t` | 对应端口后缀显示 **`5000M`**（5Gbps SuperSpeed） |
| **07** | **GPIO 现代字符设备** | `gpiodetect` | 完整列出 `gpiochip0` 至 `gpiochip4` 五组 Rockchip GPIO 银行 |
| **08** | **VOP2 HDMI 高清输出** | `modetest -M rockchip -c \| head -n 15` | 显示器画面清晰，EDID 分辨率列表正常连接识别 |
| **09** | **Mali-G52 开源 3D GPU** | `kmscube` | 画面满帧 `60fps`，渲染器显示 **`Mali-G52 (Panfrost)`** |
| **10** | **RK809 音频与双频无线** | `aplay -l && nmcli device status` | 识别 `Analog RK809` 与 `HDMI` 双声卡，`wlan0` 成功连入路由器 |

---

## 结语：从“调包侠”到“系统造物主”

至此，您不再需要畏惧任何一款新面世的 ARM SoC 开发板，也不再受困于芯片原厂几百 GB 黑盒 SDK 脚本的束缚。因为从芯片上电第 0 秒的 BootROM 扇区寻址、EL3 安全监控固件、U-Boot 驱动模型、设备树物理引脚与电源轨映射、Linux 内核裁剪，一直到 `PID 1` 根文件系统的每一根血管，都已经清晰地刻在了您的工程直觉之中。

祝您在嵌入式 Linux 与内核探索的广阔天地里，乘风破浪，游刃有余！
