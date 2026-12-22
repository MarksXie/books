# 第 9 章：第二阶段 Rootfs —— 手工构建完整的 Ubuntu ARM64 系统

在第 7 章中，我们用 `5MB` 的 BusyBox 彻底吃透了 Linux 用户空间 `PID 1` 的启动本质。而在真实的边缘计算、智能网关与多媒体终端开发中，我们需要强大的 `systemd` 守护进程管理、完整的 `apt` 软件生态（数万个预编译好的 ARM64 软件包）、`NetworkManager` 网络栈以及 OpenSSH 远程协同能力。

本章我们将拒绝使用任何来路不明的第三方打包 Rootfs 压缩包，直接在您的 **x86_64 Ubuntu 26.04 LTS** 笔记本上，使用官方 **`debootstrap` 两阶段跨架构引导机制 + `qemu-aarch64-static` + `chroot`**，一砖一瓦亲手构建出一套纯净、透明、生产级的 **Ubuntu LTS（ARM64）根文件系统**，并将我们自编译的主线 Linux 6.12 内核模块完美注入其中！

---

## 9.1 底层原理解析：`debootstrap --foreign` 两阶段与 `binfmt_misc` 魔法

当我们在 `x86_64` 宿主机上为 `arm64` 开发板从零构建 Debian/Ubuntu 系统时，面临一个本质矛盾：
构建一个发行版不仅要把 `.deb` 软件包解压开，还必须依次运行每个包内部的 **`preinst` / `postinst` 安装脚本**（例如生成系统账户、更新动态库缓存 `ldconfig`、初始化 `systemd` 服务软链接）——而这些脚本调用的二进制程序全都是 **ARM64 指令集**的！

为了解决这一跨架构鸿沟，`debootstrap` 设计了精妙的**两阶段（Two-Stage）流水线**：

```mermaid
sequenceDiagram
    participant Host as Ubuntu 26.04 宿主机 (x86_64)
    participant Mirror as Ubuntu Ports 官方源 (arm64)
    participant Binfmt as 宿主机内核 binfmt_misc + QEMU
    participant Target as ~/rk3568-ws/rootfs-ubuntu (ARM64 目录)

    Host->>Mirror: 阶段 1 (debootstrap --arch=arm64 --foreign): 下载核心 .deb 包
    Host->>Target: 仅做纯文件解包 (ar + tar)，绝不执行任何 ARM64 程序!
    Host->>Target: 挂载虚拟文件系统 (/proc, /sys, /dev, /dev/pts) 并注入 DNS 配置
    Host->>Binfmt: 执行 sudo chroot Target /debootstrap/debootstrap --second-stage
    Binfmt->>Target: 识别到 ARM64 ELF 魔数 (0xb7)，自动用 qemu-aarch64-static 翻译执行!
    Target->>Target: 阶段 2: 在模拟 ARM64 环境中完成所有包配置，生成纯净基础系统!
```

> **版本选择说明**：Ubuntu 26.04 宿主机上的 `debootstrap` 同时支持构建 **Ubuntu 24.04 LTS (`noble`)** 与 **Ubuntu 26.04 LTS (`resolute`)**。下文以生态极度成熟稳健的 `noble` 为演示代号（若您想直接构建与您笔记本同代的 `resolute`，只需将命令中的 `noble` 替换为 `resolute` 即可，其余每一个步骤 100% 通用！）。

---

## 9.2 步骤一：执行 `debootstrap` 第一阶段与第二阶段解包初始化

### 1. 第一阶段：在 x86_64 端拉取并解包纯净 ARM64 基础树

> **重要细节提醒**：Ubuntu 官方将 `x86_64` 包放在 `archive.ubuntu.com/ubuntu/`，而将 **`arm64` / `riscv64` 等非 x86 架构包独立存放在 `ports.ubuntu.com/ubuntu-ports/`**（国内高速镜像对应路径亦必须以 **`/ubuntu-ports/`** 结尾，切勿写成 `/ubuntu/`，否则会报 `Unable to find expected entry 'main/binary-arm64/Packages'`！）。

```bash
[Host-Ubuntu]$ export RK_WS="${HOME}/rk3568-ws"
[Host-Ubuntu]$ sudo debootstrap \
    --arch=arm64 \
    --foreign \
    --variant=minbase \
    --include=apt-utils,ca-certificates,gnupg,locales,systemd,systemd-sysv,udev,dbus \
    noble \
    "${RK_WS}/rootfs-ubuntu" \
    https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/
```

**每一个参数的底层含义拆解**：
- `--arch=arm64`：指定目标 CPU 架构为 64 位 ARM。
- `--foreign`：开启跨架构异构模式——仅执行第一阶段（下载 `.deb` 与初步解压），把需要运行目标架构指令的第二阶段留进 `/debootstrap/debootstrap` 等待 `chroot`。
- `--variant=minbase`：从最干净精简的核心集起步，不塞入任何桌面臃肿组件或云镜像垃圾，每一份后面装的包都由我们亲自掌控！
- `--include=...`：预拉取 HTTPS 证书（`ca-certificates`，否则后续连镜像站 HTTPS 会报证书不受信任！）、`systemd-sysv`（将 `/sbin/init` 指向 `systemd` 作为 `PID 1`）与硬件设备管理器 `udev`。

### 2. 第二阶段：借力 `qemu-user-binfmt` 完成 ARM64 内部自举

Ubuntu 26.04 的 `qemu-user-binfmt` 已通过 `F` 标志固定了宿主机解释器句柄，无需向目标树拷贝静态模拟器，直接触发 `--second-stage` 即可（若您在 Ubuntu 24.04 上使用旧版 `qemu-user-static`，请先执行 `sudo cp /usr/bin/qemu-aarch64-static "${RK_WS}/rootfs-ubuntu/usr/bin/"`）：

```bash
[Host-Ubuntu]$ sudo chroot "${RK_WS}/rootfs-ubuntu" \
    /debootstrap/debootstrap --second-stage
```

等待约 1 ~ 2 分钟，当终端最后一行打印出令人安心的：
**`I: Base system installed successfully.`**
即代表一套原汁原味的 Ubuntu ARM64 核心骨架已经诞生！

---

## 9.3 步骤二：挂载伪文件系统并 `chroot` 进入 ARM64 世界深度定制

### 1. 为什么要做这 5 个 `mount` 绑定？漏掉会发生什么？
在进入 `chroot` 运行 `apt install` 和配置系统之前，目标目录只是一个静态文件夹，里面的 `/proc`、`/sys`、`/dev` 全是空的！必须把宿主机的内核接口临时“借”给它：

```bash
[Host-Ubuntu]$ export ROOTFS="${HOME}/rk3568-ws/rootfs-ubuntu"

[Host-Ubuntu]$ sudo mount -t proc     /proc    "${ROOTFS}/proc"
[Host-Ubuntu]$ sudo mount -t sysfs    /sys     "${ROOTFS}/sys"
[Host-Ubuntu]$ sudo mount --bind      /dev     "${ROOTFS}/dev"
[Host-Ubuntu]$ sudo mount --bind      /dev/pts "${ROOTFS}/dev/pts"

# 临时注入宿主机 DNS 解析配置，使 chroot 内能够解析域名下载软件包
[Host-Ubuntu]$ sudo rm -f "${ROOTFS}/etc/resolv.conf"
[Host-Ubuntu]$ echo "nameserver 223.5.5.5" | sudo tee "${ROOTFS}/etc/resolv.conf" > /dev/null
```
- **如果不挂 `/dev/pts`**：`apt` 安装包分配伪终端写日志时会狂报 `E: Can not write log (Is /dev/pts mounted?)`；
- **如果不覆盖 `/etc/resolv.conf`**：Ubuntu 默认 `/etc/resolv.conf` 是一个指向 `/run/systemd/resolve/stub-resolv.conf` 的软链接，在 `chroot` 里悬空失效，会导致 `apt update` 报 `Temporary failure resolving 'mirrors...'`！

现在，正式踏入 **ARM64 Ubuntu 内部环境**（注意提示符变为 `[Chroot-ARM64]#`）：
```bash
[Host-Ubuntu]$ sudo LC_ALL=C.UTF-8 chroot "${ROOTFS}" /bin/bash
```
您可以在里面敲一下 `uname -m`，看看神奇的一幕——虽然它跑在您的 x86 笔记本上，但输出的确确实实是 **`aarch64`**！

### 2. 配置完整的 `ubuntu-ports` 软件源与基础系统工具栈

默认 `debootstrap` 只写入了单一的 `main` 仓库，我们将其升级为包含安全更新与社区工具库（`universe`、`multiverse`）的完整官方源：

```bash
[Chroot-ARM64]# cat << 'EOF' > /etc/apt/sources.list
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/ noble main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/ noble-updates main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/ noble-backports main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/ noble-security main restricted universe multiverse
EOF

[Chroot-ARM64]# apt update
```

安装网络管理、SSH 服务、硬件调试利器与分区自动扩容工具：
```bash
[Chroot-ARM64]# DEBIAN_FRONTEND=noninteractive apt install -y \
    sudo vim nano bash-completion htop tmux curl wget rsync \
    net-tools iproute2 iputils-ping network-manager openssh-server \
    gpiod i2c-tools usbutils pciutils ethtool iperf3 alsa-utils \
    kmod wireless-tools wpasupplicant bluetooth bluez \
    cloud-guest-utils gdisk e2fsprogs parted dosfstools
```

**精选软件包职责说明**：
- `network-manager`：提供极其好用的命令行网络神器 **`nmcli`** 与交互界面 **`nmtui`**——既自动管理千兆有线口 DHCP，又能在第 11 章一行命令扫描并连接 Wi-Fi！
- `gpiod` / `i2c-tools` / `ethtool` / `iperf3`：对应第 8 章硬件外设验收的现代标准工具集（提供 `gpiodetect`、`i2cdetect`、`iperf3`）。
- `cloud-guest-utils` 与 `gdisk`：分别提供 **`growpart`** 与 **`sgdisk`** 工具，供我们在第 12 章实现“烧入任意容量 eMMC 后首次启动自动无损撑满全盘空间”！

### 3. 配置时区、UTF-8 语言环境、主机名与管理员用户

```bash
# 1. 设置东八区时区与 UTF-8 Locale（消除终端中文乱码与 Perl Locale 警告）
[Chroot-ARM64]# ln -sf /usr/share/zoneinfo/Asia/Shanghai /etc/localtime
[Chroot-ARM64]# locale-gen en_US.UTF-8 zh_CN.UTF-8
[Chroot-ARM64]# update-locale LANG=en_US.UTF-8

# 2. 设置开发板主机名与本地回环解析（若漏配 /etc/hosts，每次敲 sudo 都会卡顿 5 秒报错 unable to resolve host!）
[Chroot-ARM64]# echo "kickpi-k1-mini" > /etc/hostname
[Chroot-ARM64]# cat << 'EOF' > /etc/hosts
127.0.0.1   localhost
127.0.1.1   kickpi-k1-mini
::1         localhost ip6-localhost ip6-loopback
EOF

# 3. 创建日常开发管理员账户 kickpi (密码设为 kickpi，上板后可随时修改) 并赋予 sudo 权限，同时设置 root 密码
[Chroot-ARM64]# useradd -m -s /bin/bash -G sudo,adm,dialout,video,render,audio,plugdev kickpi
[Chroot-ARM64]# echo "kickpi:kickpi" | chpasswd
[Chroot-ARM64]# echo "root:root"     | chpasswd
```
> **注意细节**：仔细看上面 `-G` 用户组中的 **`video,render,audio`**！把普通用户加入 `video` 和 `render` 组，是第 10 章无需 `root` 权限直接调用 Mali-G52 GPU 渲染节点 `/dev/dri/renderD128` 的关键前提！

### 4. 锁定 `ttyS2` 1.5Mbps 串口登录服务与 NetworkManager 接管

确保系统无论从磁盘启动还是异常救援，`UART2`（`/dev/ttyS2`）始终在 `1500000` 波特率下弹出清晰的 `Ubuntu 24.04 LTS kickpi-k1-mini ttyS2` 登录提示符：

```bash
# 启用串口终端服务
[Chroot-ARM64]# systemctl enable serial-getty@ttyS2.service
[Chroot-ARM64]# systemctl enable NetworkManager.service
[Chroot-ARM64]# systemctl enable ssh.service

# 配置 Netplan 让 NetworkManager 全面接管所有有线/无线网卡（支持热插拔自动获取 DHCP）
[Chroot-ARM64]# mkdir -p /etc/netplan
[Chroot-ARM64]# cat << 'EOF' > /etc/netplan/01-network-manager-all.yaml
network:
  version: 2
  renderer: NetworkManager
EOF
[Chroot-ARM64]# chmod 600 /etc/netplan/01-network-manager-all.yaml

# 清理 apt 下载的缓存 .deb 包，为根文件系统瘦身 200MB+
[Chroot-ARM64]# apt clean
[Chroot-ARM64]# exit
```

### 5. 安全卸载全部虚拟挂载点（切勿直接 `rm -rf`！）
退回 `[Host-Ubuntu]$` 宿主机终端后，**务必立刻按逆序卸载刚才绑定的虚拟目录**（千万养成好习惯：如果未卸载 `/dev` 就误删 `rootfs-ubuntu`，会连带删掉宿主机自己的 `/dev` 节点！）：

```bash
[Host-Ubuntu]$ sudo umount "${ROOTFS}/dev/pts"
[Host-Ubuntu]$ sudo umount "${ROOTFS}/dev"
[Host-Ubuntu]$ sudo umount "${ROOTFS}/sys"
[Host-Ubuntu]$ sudo umount "${ROOTFS}/proc"
```

---

## 9.4 步骤三：将主线 Linux 6.12 内核模块（`.ko`）与开源固件注入 Ubuntu

到目前为止，`rootfs-ubuntu/lib/modules/` 目录还是空的！我们在第 6 章配置为 `=m` 的显示驱动、GPU 驱动、声卡驱动和无线协议栈都在宿主机 `${RK_WS}/linux` 目录里躺着。现在执行内核标准模块安装命令将其精准注入：

```bash
[Host-Ubuntu]$ source ~/rk3568-ws/env.sh
[Host-Ubuntu]$ cd ${RK_WS}/linux

[Host-Ubuntu]$ sudo make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
    INSTALL_MOD_PATH="${RK_WS}/rootfs-ubuntu" \
    INSTALL_MOD_STRIP=1 \
    modules_install
```

**参数级精讲**：
- `INSTALL_MOD_PATH="${RK_WS}/rootfs-ubuntu"`：**千万不能漏写！** 一旦漏写，模块会尝试往宿主机笔记本自己的 `/lib/modules/` 里装！指定后，它会自动创建 `rootfs-ubuntu/lib/modules/6.12.x/`，拷入全部 `.ko` 文件，并自动运行 `depmod` 生成模块依赖关系表 `modules.dep`（这样开发板上 `udev` 发现新硬件时才能自动按依赖顺序 `modprobe` 加载对应驱动）！
- **`INSTALL_MOD_STRIP=1`（瘦身神技！）**：未剥离调试符号的 ARM64 内核模块总大小往往高达 `400MB ~ 600MB`；加上 `INSTALL_MOD_STRIP=1` 自动剥离无用的 DWARF 调试段后，整个 `/lib/modules/6.12.x/` 瞬间缩小到仅仅 **`35MB`** 左右，且运行性能完全一致！

---

## 9.5 步骤四：通过 TFTP + NFS 立即试飞完整 Ubuntu ARM64 系统！

修改第 5 章的 `tftp_nfs_boot.cmd`，将 `nfsroot_path` 从 `rootfs-busybox` 改为 **`rootfs-ubuntu`**（注意：NFS 挂载时网络已由内核在启动早期激活，防止 `NetworkManager` 二次重置 `eth0` 导致 NFS 断连，我们为 `eth0` 增加排除管理或测试完毕后在第 12 章直接刷入磁盘）：

```bash
# 在 rootfs-ubuntu 中添加一条配置，让 NetworkManager 在 NFS 调试期不要重置已被内核占用的 eth0
[Host-Ubuntu]$ sudo mkdir -p "${RK_WS}/rootfs-ubuntu/etc/NetworkManager/conf.d"
[Host-Ubuntu]$ sudo tee "${RK_WS}/rootfs-ubuntu/etc/NetworkManager/conf.d/99-unmanaged-nfs.conf" > /dev/null << 'EOF'
[keyfile]
unmanaged-devices=interface-name:eth0;interface-name:end0
EOF
```
*(提示：第 12 章打包进板载 eMMC 镜像前，删掉这个 `99-unmanaged-nfs.conf` 文件即可恢复 `eth0` 自动 DHCP！)*

更新 `boot.scr`（将 `nfsroot_path` 指向 `${HOME}/rk3568-ws/rootfs-ubuntu`）或直接在 U-Boot 手动测试一次：
```text
[U-Boot]=> setenv ipaddr 192.168.10.100; setenv serverip 192.168.10.1
[U-Boot]=> tftp 0x02080000 Image; tftp 0x0a100000 rk3568-kickpi-k1-mini.dtb
[U-Boot]=> setenv bootargs "earlycon=uart8250,mmio32,0xfe660000 console=ttyS2,1500000n8 root=/dev/nfs rw nfsroot=192.168.10.1:/home/<您的用户名>/rk3568-ws/rootfs-ubuntu,nfsvers=3,tcp ip=192.168.10.100:192.168.10.1::255.255.255.0:kickpi-k1-mini:eth0:off rootwait net.ifnames=0"
[U-Boot]=> booti 0x02080000 - 0x0a100000
```

看着串口上一排排翠绿色的 **`[  OK  ] Started ...`** 飞驰而过，最终停在：
```text
Ubuntu 24.04.x LTS kickpi-k1-mini ttyS2

kickpi-k1-mini login: kickpi
Password: 
Welcome to Ubuntu 24.04.x LTS (GNU/Linux 6.12.x aarch64)
kickpi@kickpi-k1-mini:~$ 
```
同时在您的 Ubuntu 26.04 笔记本上直接敲 `ssh kickpi@192.168.10.100`——瞬间免串口丝滑登录！

---

## 9.6 常见踩坑与排错指南

| 故障现象 | 根本原因剖析 | 精准解决步骤 |
| :--- | :--- | :--- |
| NFS 启动 Ubuntu 到一半突然卡死并刷屏 `nfs: server 192.168.10.1 not responding, still trying` | `NetworkManager` 或 `systemd-networkd` 启动后对 `eth0` 执行了重新初始化（Down 再 Up 并发起 DHCP），瞬间掐断了正在提供根目录 `/` 的 NFS TCP 连接！ | 严格按 9.5 节创建 `99-unmanaged-nfs.conf` 让 `NetworkManager` 在 NFS 挂载期间忽略 `eth0` |
| 登录输入正确密码 `kickpi` 却闪退回 `login:`，或 `sudo` 报错 `sudo: /usr/bin/sudo must be owned by uid 0 and have the setuid bit set` | 解压或拷贝 `rootfs-ubuntu` 时未加 `sudo`（或用了普通 `cp -r` 而非 `rsync -aHAX`），丢失了 `/usr/bin/sudo` 的 `4755` SUID 权限位！ | 始终在 `sudo` 权限下操作 `rootfs-ubuntu`，打包拷贝一律使用 `sudo rsync -aHAX` |

现在您已经拥有了完整的 Ubuntu ARM64 操作系统与 `apt` 武器库！下一章，我们将插上 HDMI 显示器与音箱/耳机，唤醒主线 **`VOP2` 高清显示引擎、Mali-G52 `Panfrost` 开源 3D GPU 与 RK809 声卡**！
