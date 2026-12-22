# 第 5 章：TFTP 与 NFS 千兆网口极速热调试环境搭建

在接下来的第 6 至第 11 章中，我们要从零手写设备树（`.dts`）、裁剪 Linux 6.12 内核、纯手搓 BusyBox 根文件系统，并逐一调通千兆网口、USB、HDMI、GPU 与 Wi-Fi。在这个过程中，您可能会修改并重编内核/设备树二三十次。

如果每一次改完一行设备树都要经历：**断电 $\rightarrow$ 抠出 TF 卡 $\rightarrow$ 插读卡器到笔记本 $\rightarrow$ `mount` 拷贝 $\rightarrow$ `umount` $\rightarrow$ 插回开发板 $\rightarrow$ 上电**，不仅一天下来手指头抠疼、TF 卡座簧片磨损松动，还会消磨掉 80% 的探索热情！

本章我们将利用一根普通的超五类/六类网线，把您的 Ubuntu 26.04 笔记本与 KickPi K1 Mini 千兆网口直连，构建工业界最经典的 **U-Boot TFTP 拉取内核/DTB + Linux 内核 NFS 挂载根文件系统** 热调试流水线——**TF 卡从此插在板子上再也不用拔下来，宿主机编译完 5 秒钟，新内核与新根文件系统已在开发板上飞驰！**

---

## 5.1 热调试网络拓扑与双网卡无冲突设计

很多初学者配置开发板直连网络时，最头疼的问题是：“笔记本有线网口连了开发板，结果笔记本自己上不了网了！”
原因在于他们把有线网口配成了和家里 Wi-Fi 路由器相同的网段或错误设置了默认网关（Default Gateway）。

我们采用**“Wi-Fi 走外网 + 有线网口纯内网点对点（无网关）”**的黄金隔离拓扑：

```mermaid
flowchart LR
    Internet(("互联网\nGitHub / Kernel.org")) <-->|"Wi-Fi 无线网卡 (wlan0)\n例如 192.168.1.x (带默认网关)"| Host["Ubuntu 26.04 笔记本\n(TFTP + NFS 服务端)"]
    Host <-->|"千兆网线直连 (eth0/enp*)\n宿主机: 192.168.10.1/24 (不设网关!)\n开发板: 192.168.10.100/24"| Board["KickPi K1 Mini\n(RK3568 千兆网口)"]
```

- **宿主机端（`192.168.10.1/24`）**：**绝对不填 Gateway（网关）**！这样所有访问互联网的数据包依然 100% 走 Wi-Fi，只有发往 `192.168.10.x` 的数据包才精准从有线网口送往开发板，互不干扰！
- **物理层自动翻转（Auto MDI-X）**：现代千兆网卡（包括 RK3568 配套的 `RTL8211F`）全部支持线序自适应，拿任意一根普通直通网线直接对插笔记本和开发板即可，无需所谓“交叉网线”。

---

## 5.2 步骤一：配置 Ubuntu 26.04 笔记本有线网卡静态 IP

### 1. 查找宿主机有线网卡名称
用网线连接您的 Ubuntu 26.04 笔记本（若无内置 RJ45 口，使用 USB 3.0 转千兆有线网卡完全等效）与 KickPi K1 Mini，在笔记本终端查看有线接口名：

```bash
[Host-Ubuntu]$ nmcli device status
```
找到类型为 `ethernet` 的接口名称（通常形如 `enp3s0`、`eth0` 或 USB 网卡 `enx00e04c68xxxx`）。

### 2. 使用 NetworkManager (`nmcli`) 创建专用的 `rk3568-debug` 静态配置
无需手工乱改 `/etc/netplan/` 破坏桌面网络管理，直接使用 Ubuntu 原生 `nmcli` 创建一个高可读性的固定连接（请将下面命令中的 `<您的有线网卡名>` 替换为实际名称）：

```bash
[Host-Ubuntu]$ sudo nmcli connection add \
    type ethernet \
    con-name rk3568-debug \
    ifname <您的有线网卡名> \
    ipv4.method manual \
    ipv4.addresses 192.168.10.1/24 \
    ipv4.never-default yes \
    ipv6.method ignore
```

**每一个参数的底层含义拆解**：
- `con-name rk3568-debug`：给这份配置起个直观名字，后续在桌面右上角网络菜单也能一键切换。
- `ipv4.method manual` + `ipv4.addresses 192.168.10.1/24`：手动固定宿主机有线 IP 为 `192.168.10.1`，子网掩码 `255.255.255.0`。
- **`ipv4.never-default yes`（防断网灵魂参数！）**：明确告诉 Linux 路由表“永远不要把这条有线连接设为默认出口路由”，确保开发板通电插拔网线时，您笔记本的 Wi-Fi 外网连接稳如泰山、绝不闪断！

激活该配置（注意：需要开发板处于通电状态，网口物理链路 Link Up 时才能激活）：
```bash
[Host-Ubuntu]$ sudo nmcli connection up rk3568-debug
[Host-Ubuntu]$ ip -4 addr show <您的有线网卡名>
```
确认输出中包含 `inet 192.168.10.1/24`。

---

## 5.3 步骤二：在 Ubuntu 26.04 上搭建 TFTP 服务端（传输内核与设备树）

### 1. 为什么要做这一步？为什么 U-Boot 用 TFTP 而不是 SCP/HTTP？
U-Boot 作为一个轻量级裸机引导器，内部没有庞大的 TCP 拥塞控制与加密协议栈，而是原生实现了基于 **UDP 端口 `69`** 的极简文件传输协议——**TFTP（Trivial File Transfer Protocol）**。在点对点千兆网线下，通过 TFTP 传输一个 `30MB` 的 Linux 内核 `Image` 仅需 **1.5 ~ 2 秒**！

### 2. 安装并配置 `tftpd-hpa`

```bash
[Host-Ubuntu]$ sudo apt install -y tftpd-hpa
[Host-Ubuntu]$ mkdir -p ~/rk3568-ws/tftpboot
[Host-Ubuntu]$ chmod 755 ~/rk3568-ws/tftpboot
```

注意：**Ubuntu 26.04 主目录默认权限陷阱**！现代 Ubuntu 创建的用户家目录 `/home/$USER` 默认权限是 **`750`（`drwxr-x---`）**！这意味着以 `tftp` 系统低权限用户身份运行的 `tftpd-hpa` 后台守护进程无法穿过 `/home/$USER` 进入 `~/rk3568-ws/tftpboot`，会导致 U-Boot 拉取文件时报错 `TFTP error: 'Permission denied' (2)`！

我们通过以下两步彻底解决权限穿越并配置 TFTP 根目录：
```bash
# 1. 允许其他系统服务穿过家目录（仅给执行位 o+x，不开放读列表位 o+r，既安全又让 tftpd 可达子目录）
[Host-Ubuntu]$ chmod o+x "${HOME}" "${HOME}/rk3568-ws"

# 2. 写入干净明确的 tftpd-hpa 配置文件
[Host-Ubuntu]$ sudo tee /etc/default/tftpd-hpa > /dev/null << EOF
TFTP_USERNAME="tftp"
TFTP_DIRECTORY="${HOME}/rk3568-ws/tftpboot"
TFTP_ADDRESS="0.0.0.0:69"
TFTP_OPTIONS="--secure"
EOF

# 3. 重启服务并查看监听状态
[Host-Ubuntu]$ sudo systemctl restart tftpd-hpa
[Host-Ubuntu]$ sudo systemctl status tftpd-hpa --no-pager
```

**参数级精讲**：
- `TFTP_DIRECTORY="${HOME}/rk3568-ws/tftpboot"`：将 TFTP 根目录直接指向我们的开发工作区！第 6 章编译出内核后，只需一条软链接或 `cp` 放进这里，开发板立即可读，无需每次 `sudo cp` 到 `/srv/tftp`。
- `TFTP_OPTIONS="--secure"`：将客户端请求严格限制在 `TFTP_DIRECTORY` 内部（例如 U-Boot 请求 `tftp 0x02080000 Image`，服务端实际读取 `${HOME}/rk3568-ws/tftpboot/Image`）。

---

## 5.4 步骤三：在 Ubuntu 26.04 上搭建 NFS 服务端（零拷贝挂载根文件系统）

### 1. 为什么要做这一步？
如果说 TFTP 解决了内核（`Image`）和设备树（`.dtb`）的秒级加载，那么 **NFS（Network File System，网络文件系统）** 则解决了根文件系统（`Rootfs`）的实时同步：
Linux 内核启动后，直接通过网线把宿主机硬盘上的 `~/rk3568-ws/rootfs-busybox`（或第 9 章的 `rootfs-ubuntu`）挂载为自己的根目录 `/`！您在笔记本上往该目录里放一个测试程序或改一行配置脚本，**连重启开发板都不需要**，在开发板串口里敲 `ls` 当场就能运行！

### 2. 安装并配置 `nfs-kernel-server`（含 Ubuntu 26.04 禁用 NFSv3 陷阱修复！）

```bash
[Host-Ubuntu]$ sudo apt install -y nfs-kernel-server
```

导出阶段一与阶段二两个根文件系统目录到 `/etc/exports`：
```bash
[Host-Ubuntu]$ sudo tee -a /etc/exports > /dev/null << EOF
${HOME}/rk3568-ws/rootfs-busybox 192.168.10.0/24(rw,sync,no_root_squash,no_subtree_check)
${HOME}/rk3568-ws/rootfs-ubuntu  192.168.10.0/24(rw,sync,no_root_squash,no_subtree_check)
EOF
```

**每一个导出参数的救命级拆解**：
- `192.168.10.0/24`：仅允许直连调试网段挂载，绝不向外部 Wi-Fi 局域网暴露。
- `rw,sync`：允许开发板读写，并同步落盘。
- **`no_root_squash`（绝对核心！漏写必崩！）**：NFS 默认开启 `root_squash`（将客户端的 `root` 用户强行降级映射为无权限的 `nobody`）。但开发板把 NFS 当作根文件系统 `/` 时，内核 `PID 1`（`init` / `systemd`）是以 `UID 0 (root)` 身份读取 `/etc/shadow`、创建设备节点的！如果不加 `no_root_squash`，开发板启动会刷满屏 `Permission denied` 当场崩溃！
- `no_subtree_check`：关闭子树路径校验，提升高频小文件读写稳定性。

> [!WARNING]
> **Ubuntu 新版发行版必踩大坑：内核 `CONFIG_ROOT_NFS` 默认请求 NFSv3 TCP/UDP！**
> 在较新的 Ubuntu 系统中，`nfs-kernel-server` 有时默认仅优先开启 NFSv4 或禁用了 UDP 传输，导致 Linux 内核在引导挂载 `root=/dev/nfs` 时卡在 `VFS: Unable to mount root fs via NFS`！
> 请务必检查 `/etc/nfs.conf`，确保同时启用 NFSv3 与 NFSv4（TCP + UDP）：

```bash
[Host-Ubuntu]$ sudo sed -i 's/^#\? *vers3 *=.*/vers3=y/' /etc/nfs.conf
[Host-Ubuntu]$ sudo sed -i 's/^#\? *udp *=.*/udp=y/' /etc/nfs.conf
[Host-Ubuntu]$ sudo exportfs -arv
[Host-Ubuntu]$ sudo systemctl restart nfs-kernel-server
```
执行 `sudo exportfs -v` 看到上述两个路径已列出，且没有报错，说明 NFS 服务端已完美就绪！

---

## 5.5 步骤四：在 U-Boot 中验证千兆网口连通性并部署自动化引导脚本

### 1. 在开发板 U-Boot 命令行实测 TFTP 下载速度
先在宿主机 `~/rk3568-ws/tftpboot/` 里放一个测试小文件：
```bash
[Host-Ubuntu]$ echo "Hello KickPi K1 Mini Mainline TFTP!" > ~/rk3568-ws/tftpboot/test.txt
```

保持网线连接，给插着第 4 章破冰 TF 卡的 KickPi K1 Mini 上电，敲回车停在 `[U-Boot]=>` 提示符下，执行网络握手测试：

```text
[U-Boot]=> setenv ipaddr 192.168.10.100
[U-Boot]=> setenv serverip 192.168.10.1
[U-Boot]=> ping 192.168.10.1
```

**预期输出解读**：
```text
Speed: 1000, full duplex
Using ethernet@fe2a0000 device
host 192.168.10.1 is alive
```
看到 **`Speed: 1000, full duplex`** 和 **`host 192.168.10.1 is alive`** 的那一刻，说明您亲手配置的主线 U-Boot `GMAC0 + RTL8211F` 千兆全双工物理链路已 100% 握手成功！

再测一下把刚才的 `test.txt` 下载到内存 `0x02080000` 并直接读内存查看内容：
```text
[U-Boot]=> tftp 0x02080000 test.txt
[U-Boot]=> md.b 0x02080000 24
```
在右侧 ASCII 栏看到清清楚楚的 `Hello KickPi K1 Mini Mainline TFTP!`，TFTP 通道彻底打通！

### 2. 编译一键自动热调试脚本 `boot.scr` 写入破冰 TF 卡
难道以后每次重启开发板都要手动在串口敲 `setenv ipaddr ...` 和 `tftp ...` 吗？当然不用！
主线 U-Boot 上电扫描 TF 卡第 1 分区（带 `Boot` 标志的 `boot` 分区）时，如果发现根目录存在 **`boot.scr`**，会自动加载并执行里面的全部命令！

我们将配套仓库已为您写好的 [`companion_src/boot/tftp_nfs_boot.cmd`](../companion_src/boot/tftp_nfs_boot.cmd) 复制过来，把里面的 `YOUR_USER` 自动替换为您当前的 Ubuntu 用户名，并用 `mkimage` 编译成带 64 字节 CRC 校验头的 `boot.scr`：

```bash
[Host-Ubuntu]$ cd ~/rk3568-ws/out
[Host-Ubuntu]$ cat << EOF > tftp_nfs_boot.cmd
echo "=========================================================="
echo " [KickPi K1 Mini] Starting TFTP + NFS Hot-Debug Boot Flow "
echo "=========================================================="

setenv ipaddr 192.168.10.100
setenv serverip 192.168.10.1
setenv netmask 255.255.255.0

setenv kernel_file Image
setenv fdt_file rk3568-kickpi-k1-mini.dtb
setenv nfsroot_path ${HOME}/rk3568-ws/rootfs-busybox

setenv kernel_addr_r 0x02080000
setenv fdt_addr_r    0x0a100000

echo "-> Fetching Kernel (\${kernel_file}) to \${kernel_addr_r} ..."
tftp \${kernel_addr_r} \${kernel_file} || exit 1

echo "-> Fetching DTB (\${fdt_file}) to \${fdt_addr_r} ..."
tftp \${fdt_addr_r} \${fdt_file} || exit 1

setenv bootargs "earlycon=uart8250,mmio32,0xfe660000 console=ttyS2,1500000n8 root=/dev/nfs rw nfsroot=\${serverip}:\${nfsroot_path},nfsvers=3,tcp ip=\${ipaddr}:\${serverip}:\${serverip}:\${netmask}:k1-mini:eth0:off rootwait net.ifnames=0"

echo "-> Booting Mainline Linux Kernel via booti ..."
booti \${kernel_addr_r} - \${fdt_addr_r}
EOF

# 使用 mkimage 将纯文本脚本封装为 U-Boot 可识别的 script 镜像
[Host-Ubuntu]$ mkimage -C none -A arm64 -T script -d tftp_nfs_boot.cmd boot.scr
```

**`mkimage` 参数精讲**：
- `-C none`：脚本仅几百字节，不压缩（Compression = none）。
- `-A arm64`：目标架构 ARM64。
- `-T script`：**关键！** 如果您直接把纯文本文件改名叫 `boot.scr` 拷进去，U-Boot 的 `source` 命令会拒绝执行并报错 `Wrong image format for "source" command`！因为 U-Boot 强制要求脚本头部带有 `mkimage -T script` 生成的魔数（`0x27051956`）、脚本字节长度与 CRC32 校验和！

现在，最后一次把破冰 TF 卡插到笔记本上，将 `boot.scr` 拷入第 1 分区（`boot` 分区）根目录，然后把 TF 卡永久插回开发板！

```bash
[Host-Ubuntu]$ sudo mkdir -p /mnt/tf_boot
[Host-Ubuntu]$ sudo mount ${SDCARD}1 /mnt/tf_boot
[Host-Ubuntu]$ sudo cp ~/rk3568-ws/out/boot.scr /mnt/tf_boot/
[Host-Ubuntu]$ sync && sudo umount /mnt/tf_boot
```

---

## 5.6 常见踩坑与排错指南

| 故障现象 | 根本原因剖析 | 精准解决步骤 |
| :--- | :--- | :--- |
| U-Boot `ping 192.168.10.1` 提示 `host 192.168.10.1 is not alive`（但灯亮且显示 `Speed: 1000`） | 1. Ubuntu 26.04 开启了 `ufw` 防火墙拦截了网口入站包；<br>2. RGMII `tx_delay` / `rx_delay` 与板卡不匹配导致物理层丢包 | 1. 放行调试网卡：`sudo ufw allow in on <有线网卡名>`；<br>2. 核对第 1 章原厂 DTB 提取出的 `tx_delay` 与 `rx_delay` 真实十六进制数值 |
| `ping` 通，但 `tftp` 一直打印 `T T T T T` 超时 | `ufw` 防火墙拦截了 UDP `69` 端口或 TFTP 动态返回数据端口 | 执行 `sudo ufw allow from 192.168.10.0/24` 彻底放行与开发板直连子网的全部调试流量 |
| `tftp` 报错 `TFTP error: 'File not found' (1)` 或 `'Permission denied' (2)` | 文件名大小写拼写不一致（如 `Image` 写成 `image`），或 `/home/$USER` 缺少 `o+x` 穿越权限 | 检查 `ls -la ~/rk3568-ws/tftpboot/`，再次确认执行了 `chmod o+x ~ ~/rk3568-ws` |

至此，一条工业级的极速热调试高速公路已经全线贯通！下一章，我们将正式拉取 **Kernel.org 主线 Linux 6.12 LTS**，从一张白纸开始手写 `rk3568-kickpi-k1-mini.dts`，让主线 Linux 内核在这块板子上轰鸣启动！
