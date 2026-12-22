# 第 7 章：第一阶段 Rootfs —— 纯手搓 BusyBox 揭秘 PID 1 与用户态切换

上一章末尾，我们的主线 Linux 6.12 LTS 内核已经欢快地跑完了全部硬件初始化，最终停在了寻找根文件系统的门口。
本章我们将彻底抛弃一切现成发行版镜像，用最原始的“手工匠人”方式——**交叉编译 BusyBox、用 `readelf` 亲手剖析并提取 C 动态链接库、一行行手写 `/etc/inittab` 与 `/etc/init.d/rcS`**，为您完整揭秘 Linux 操作系统最神秘的惊险一跃：**从内核态 `kernel_init()` 切入用户空间 `PID 1` 进程的全过程！**

---

## 7.1 源码级揭秘：Linux 内核启动的最后一秒究竟在找什么？

打开第 6 章拉取的 Linux 6.12 内核源码文件 **`init/main.c`**，翻到最末尾的 `kernel_init()` 函数，您会看到一段简短却决定了所有 Linux 发行版命运的代码逻辑：

```c
/* Linux 内核 init/main.c 核心逻辑提炼 */
if (ramdisk_execute_command) {
    ret = run_init_process(ramdisk_execute_command); /* 若使用 initramfs，优先找根目录 /init */
    ...
}
if (execute_command) {
    ret = run_init_process(execute_command);         /* 若 bootargs 指定了 init=/xxx，执行它 */
    ...
}
/* 否则，按写死的四大历史路径依次尝试启动用户空间第一个进程 (PID = 1)！ */
if (!try_to_run_init_process("/sbin/init") ||
    !try_to_run_init_process("/etc/init") ||
    !try_to_run_init_process("/bin/init") ||
    !try_to_run_init_process("/bin/sh"))
    return 0;

panic("No working init found. Try passing init= option to kernel.");
```

**这段代码告诉了我们三个颠扑不破的底层真理**：
1. 所谓的“根文件系统（Rootfs）”根本没有什么神秘格式，只要它里面有一个 ARM64 可执行文件叫 **`/sbin/init`**（若是 `cpio` 内存盘则是 `/init`），以及该可执行文件依赖的动态库（`.so`），Linux 系统就能活过来！
2. 这个被内核直接唤醒的程序，进程号永远是 **`PID 1`**。它是用户空间所有子孙进程的老祖宗，且**绝对不能退出**（一旦 `PID 1` `return 0` 退出，内核会立即触发 `Attempted to kill init!` Panic 死机）。
3. **BusyBox 是什么？** 它是嵌入式界的“瑞士军刀”——把 `init`、`sh`、`ls`、`mount`、`ps`、`ip`、`vi` 等三百多个常用 UNIX 工具全部合并编译进了**同一个不足 `2MB` 的可执行文件 `/bin/busybox`** 中！然后创建几百个指向它的软链接（例如 `/sbin/init -> ../bin/busybox`、`/bin/ls -> busybox`）。当它被以 `/sbin/init` 的名字调用（`argv[0] == "init"`）时，它就化身为永不退出的 `PID 1` 管家；被以 `ls` 调用时，它就执行列目录功能！

---

## 7.2 步骤一：获取并交叉编译 BusyBox（动态链接版）

### 1. 为什么我们选择“动态链接”而不是勾上 `CONFIG_STATIC` 偷懒？
很多入门教程教大家在 BusyBox 里勾上 `Build static binary (no shared libs)` 静态编译成一个大文件完事。但那样做有两个严重缺陷：
1. 您永远学不会 Linux 用户空间动态链接器（`ld-linux-aarch64.so.1`）与 `glibc` 共享库是如何协同工作的；
2. 静态编译的根文件系统里没有任何 `.so` 库，后续您自己写一个普通的 `hello.c`（默认动态链接）拷到板子上根本跑不起来！

因此，我们采用正统的**动态链接编译**，并亲手把所需的 C 标准库精准移植过去！

### 2. 下载源码并解决 Ubuntu 26.04 新版内核头文件 `tc` 冲突（真实排错细节）

```bash
[Host-Ubuntu]$ source ~/rk3568-ws/env.sh
[Host-Ubuntu]$ cd ${RK_WS}
[Host-Ubuntu]$ git clone --depth=1 --branch 1_36_stable https://git.busybox.net/busybox
[Host-Ubuntu]$ cd ${RK_WS}/busybox

# 生成包含全部三百余个标准工具的默认配置
[Host-Ubuntu]$ make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- defconfig
```

> [!TIP]
> **Ubuntu 26.04 新版 `linux-libc-dev` 头文件必遇报错预防**：
> Ubuntu 26.04 工具链自带 6.12+ 内核用户态头文件，移除了早已废弃的 CBQ 队列宏（`TCA_CBQ_MAX`），直接编译 BusyBox 1.36/1.37 的古老 `tc`（流量整形工具）会报错 `networking/tc.c: error: 'TCA_CBQ_MAX' undeclared`；同时新版内核头文件下 `sha1`/`sha256` 硬件加速汇编在部分架构下需要微调。我们用两行配置关闭不用的 `CONFIG_TC` 与硬件 SHA 汇编加速，即可 100% 干净通过编译！

```bash
[Host-Ubuntu]$ sed -i 's/^CONFIG_TC=y/# CONFIG_TC is not set/' .config
[Host-Ubuntu]$ sed -i 's/^CONFIG_SHA1_HWACCEL=y/# CONFIG_SHA1_HWACCEL is not set/' .config
[Host-Ubuntu]$ sed -i 's/^CONFIG_SHA256_HWACCEL=y/# CONFIG_SHA256_HWACCEL is not set/' .config
[Host-Ubuntu]$ make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- olddefconfig
```

### 3. 编译并安装软链接树至 `rootfs-busybox` 目录

```bash
[Host-Ubuntu]$ make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- -j${JOBS}
[Host-Ubuntu]$ make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
    CONFIG_PREFIX="${RK_WS}/rootfs-busybox" install
```

查看生成的结果：
```bash
[Host-Ubuntu]$ ls -la ${RK_WS}/rootfs-busybox
```
您会看到里面已经自动建好了 `bin/`、`sbin/`、`usr/` 目录以及指向 `/bin/busybox` 的 **`linuxrc`** 和 **`/sbin/init`** 软链接！

---

## 7.3 步骤二：使用 `readelf` 侦查并手工移植 `glibc` 动态链接库

### 1. 经典悬案揭秘：为什么文件明明在，内核却报 `No such file or directory`？
如果此时您直接启动开发板，内核执行 `/sbin/init` 时会吐出一句让无数老手都曾抓狂的诡异报错：
`Failed to execute /sbin/init (error -2: No such file or directory)`！
明明 `ls` 看得到 `/sbin/init` 和 `/bin/busybox` 都在，为什么报“找不到文件”？！

让我们用交叉工具链的 `readelf` 剖开 `busybox` 的 ELF 肚子看真相：
```bash
[Host-Ubuntu]$ aarch64-linux-gnu-readelf -l ${RK_WS}/rootfs-busybox/bin/busybox | grep interpreter
[Host-Ubuntu]$ aarch64-linux-gnu-readelf -d ${RK_WS}/rootfs-busybox/bin/busybox | grep NEEDED
```

**真相水落石出！看这两条命令的输出**：
```text
      [Requesting program interpreter: /lib/ld-linux-aarch64.so.1]
 0x0000000000000001 (NEEDED)             Shared library: [libm.so.6]
 0x0000000000000001 (NEEDED)             Shared library: [libresolv.so.2]
 0x0000000000000001 (NEEDED)             Shared library: [libc.so.6]
```
原来，对于任何动态链接的可执行文件，Linux 内核并不会直接跳进它的 `main` 函数，而是先去加载它头部写死的**程序解释器（动态链接器）`/lib/ld-linux-aarch64.so.1`**！刚才内核报 `No such file or directory`，找不到的根本不是 `busybox`，而是根文件系统里还没有 `/lib/ld-linux-aarch64.so.1`！

### 2. 从交叉工具链 `sysroot` 精准提取动态库并保持软链接结构
在 Ubuntu 26.04 的 `gcc-aarch64-linux-gnu` 包中，ARM64 目标运行库整整齐齐存放在 `/usr/aarch64-linux-gnu/lib/` 目录下。我们创建 `/lib` 目录并拷贝所需的库（加上域名解析库 `libnss_*` 以便后续 `ping` 域名可用）：

```bash
[Host-Ubuntu]$ cd ${RK_WS}/rootfs-busybox
[Host-Ubuntu]$ mkdir -p lib etc/init.d dev proc sys tmp run root var/log

# 使用 cp -a 保留符号链接属性（例如 libc.so.6 -> libc.so.6 实体或版本文件）
[Host-Ubuntu]$ cp -a /usr/aarch64-linux-gnu/lib/ld-linux-aarch64.so.* lib/
[Host-Ubuntu]$ cp -a /usr/aarch64-linux-gnu/lib/libc.so.*             lib/
[Host-Ubuntu]$ cp -a /usr/aarch64-linux-gnu/lib/libm.so.*             lib/
[Host-Ubuntu]$ cp -a /usr/aarch64-linux-gnu/lib/libresolv.so.*        lib/
[Host-Ubuntu]$ cp -a /usr/aarch64-linux-gnu/lib/libnss_files.so.*     lib/
[Host-Ubuntu]$ cp -a /usr/aarch64-linux-gnu/lib/libnss_dns.so.*       lib/

# 使用交叉 strip 剥离动态库中的调试符号（不剥离重定位符号 --strip-unneeded），体积立减 70%！
[Host-Ubuntu]$ aarch64-linux-gnu-strip --strip-unneeded lib/*.so* 2>/dev/null || true
[Host-Ubuntu]$ du -sh ${RK_WS}/rootfs-busybox
```
看一眼体积：**整个包含 300 个命令和完整 `glibc` 运行库的 ARM64 Linux 根文件系统，总大小仅仅 `5 MB` 左右！**

---

## 7.4 步骤三：纯手写 `/etc` 灵魂初始化脚本与用户体系

当 `/sbin/init`（BusyBox init）作为 `PID 1` 启动后，它干的第一件事就是去读 **`/etc/inittab`**。我们将配套源码 [`companion_src/busybox_skel/`](../companion_src/busybox_skel/) 中的三大核心配置写入 `rootfs-busybox`，并逐行讲清原理：

### 1. 编写 `/etc/inittab`（`PID 1` 的行动纲领）
```bash
[Host-Ubuntu]$ cat << 'EOF' > ${RK_WS}/rootfs-busybox/etc/inittab
::sysinit:/etc/init.d/rcS
ttyS2::respawn:-/bin/sh
::ctrlaltdel:/sbin/reboot
::shutdown:/bin/umount -a -r
::shutdown:/bin/sync
EOF
```
**逐字段深度解读（`<id>:<runlevels>:<action>:<process>`）**：
- `::sysinit:/etc/init.d/rcS`：系统刚启动时**最先且只执行一次**初始化脚本 `/etc/init.d/rcS`。
- **`ttyS2::respawn:-/bin/sh`（最关键的一行！）**：
  - `ttyS2`：指定将该进程的标准输入/输出/错误绑定到 `/dev/ttyS2`（即 KickPi K1 Mini 的 `UART2` 调试串口！如果漏写或错写成 `ttyS0`，串口将没有任何交互提示符！）；
  - `respawn`：“不死鸟守护模式”——当您在串口里输入 `exit` 退出当前 Shell 时，`PID 1` 会立即重新拉起一个新的 `/bin/sh`；
  - `-/bin/sh`：注意 `/bin/sh` 前面那个小小的减号 **`-`**！它告诉 Shell 以 **Login Shell（登录态 Shell）** 模式启动，从而自动读取 `/etc/profile` 加载环境变量和彩色提示符！

### 2. 编写 `/etc/init.d/rcS`（挂载四大虚拟文件系统）与 `/etc/fstab`、`/etc/profile`

```bash
[Host-Ubuntu]$ cat << 'EOF' > ${RK_WS}/rootfs-busybox/etc/init.d/rcS
#!/bin/sh
echo "--------------------------------------------------------"
echo " [PID 1 -> rcS] Mounting Linux Virtual Filesystems ...  "
echo "--------------------------------------------------------"

mount -t proc     none   /proc
mount -t sysfs    none   /sys
mount -t devtmpfs none   /dev 2>/dev/null || true
mkdir -p /dev/pts /dev/shm
mount -t devpts   devpts /dev/pts
mount -t tmpfs    tmpfs  /tmp
mount -t tmpfs    tmpfs  /run

hostname kickpi-k1-mini
ip link set lo up

echo "========================================================"
echo " Welcome to KickPi K1 Mini (RK3568B2) Handcrafted Linux!"
echo " Kernel : $(uname -sr) | Arch : $(uname -m)             "
echo "========================================================"
EOF

# 极其重要！如果忘了给 rcS 加可执行权限 (+x)，开机将报 can't run '/etc/init.d/rcS': Permission denied!
[Host-Ubuntu]$ chmod +x ${RK_WS}/rootfs-busybox/etc/init.d/rcS
```

再补齐基础 `/etc/passwd`、`/etc/group` 与美观的命令提示符 `/etc/profile`（这样敲 `ls -l` 或 `whoami` 时能把 `UID 0` 正确显示为 `root` 而不是冰冷的数字 `0`）：

```bash
[Host-Ubuntu]$ cat << 'EOF' > ${RK_WS}/rootfs-busybox/etc/passwd
root:x:0:0:root:/root:/bin/sh
EOF

[Host-Ubuntu]$ cat << 'EOF' > ${RK_WS}/rootfs-busybox/etc/group
root:x:0:
EOF

[Host-Ubuntu]$ cat << 'EOF' > ${RK_WS}/rootfs-busybox/etc/profile
export PATH=/sbin:/usr/sbin:/bin:/usr/bin
export PS1='[\u@\h \W]# '
EOF
```

---

## 7.5 步骤四：双模式点火启动！进入人生第一个亲手打造的 Linux 系统

我们提供**两种启动方式**，强烈建议您先用**模式 A（纯内存 `uInitrd`）**——它不依赖内核阶段的网卡驱动（因为我们把内核层的千兆网卡设备树放在下一章第 8 章精讲），只要 U-Boot 能跑 TFTP，**100% 一次点亮**！等第 8 章配好内核千兆网卡设备树后，第 5 章的 `boot.scr` **模式 B（NFS 实时挂载）**就会无缝生效！

### 模式 A：打包为 `uInitrd` 内存根文件系统（`initramfs`），立即上板狂飙！

对于 `initramfs` 内存盘，内核默认寻找根目录下的 **`/init`**（而不是 `/sbin/init`），我们建一条软链接并用 `cpio` + `gzip` + `mkimage` 封装成 U-Boot 认识的 `uInitrd`：

```bash
[Host-Ubuntu]$ cd ${RK_WS}/rootfs-busybox
[Host-Ubuntu]$ ln -sf bin/busybox init

# 1. 使用 cpio newc 格式打包并通过 fakeroot / --owner root:root 将文件属主统一标为 UID 0 (root)
[Host-Ubuntu]$ find . -print0 | cpio --null -ov --format=newc --owner root:root 2>/dev/null \
    | gzip -9 > ${RK_WS}/out/initramfs.cpio.gz

# 2. 加上 64 字节 U-Boot Legacy Ramdisk 头部生成 uInitrd，拷入 tftpboot 目录
[Host-Ubuntu]$ mkimage -A arm64 -O linux -T ramdisk -C gzip \
    -n "KickPi BusyBox Initramfs" \
    -d ${RK_WS}/out/initramfs.cpio.gz \
    ${RK_WS}/tftpboot/uInitrd
```

**参数精讲**：
- `cpio --format=newc --owner root:root`：Linux 内核内置的 `initramfs` 解压器仅支持 SVR4 `newc` 格式！`--owner root:root` 让你无需在宿主机动用 `sudo chown`，就能让压缩包内所有文件在开发板内存里天然归属 `root` 用户！
- `mkimage -T ramdisk`：如果不加这层头，U-Boot 的 `booti` 无法知道压缩内存盘的确切字节边界。

现在，在开发板 U-Boot 串口 `[U-Boot]=>` 下执行这 4 行引导命令（或更新进 `boot.scr`）：
```text
[U-Boot]=> setenv ipaddr 192.168.10.100; setenv serverip 192.168.10.1
[U-Boot]=> tftp 0x02080000 Image
[U-Boot]=> tftp 0x0a100000 rk3568-kickpi-k1-mini.dtb
[U-Boot]=> tftp 0x0a200000 uInitrd
[U-Boot]=> setenv bootargs "earlycon=uart8250,mmio32,0xfe660000 console=ttyS2,1500000n8 rdinit=/sbin/init"
[U-Boot]=> booti 0x02080000 0x0a200000 0x0a100000
```
*(注意：`rdinit=/sbin/init` 明确指示内核解压 `uInitrd` 后执行 `/sbin/init` 进入 BusyBox `inittab` 流程；`booti` 中间的第二个参数现在填入了 `0x0a200000`！)*

### 见证奇迹的预期输出！
按下回车后仅仅 **2.5 秒**，串口刷出：
```text
[    1.410234] Trying to unpack rootfs image as initramfs...
[    1.452108] Freeing initrd memory: 2684K
[    1.461092] Run /sbin/init as init process
--------------------------------------------------------
 [PID 1 -> rcS] Mounting Linux Virtual Filesystems ...  
--------------------------------------------------------
========================================================
 Welcome to KickPi K1 Mini (RK3568B2) Handcrafted Linux!
 Kernel : 6.12.x | Arch : aarch64             
========================================================

Please press Enter to activate this console. 
[root@kickpi-k1-mini /]# 
```

敲一下回车，输入以下命令尽情检阅您的杰作吧：
```bash
[Board-RK3568]# ps
[Board-RK3568]# lsblk
[Board-RK3568]# cat /proc/cpuinfo
[Board-RK3568]# free -m
```
看！`PID 1` 正是 `/sbin/init`！`/dev/mmcblk0`（板载 eMMC 各分区）和 `/dev/mmcblk1`（TF 卡）也已赫然在列！从 DDR 引导、TF-A 安全固件、主线 U-Boot、主线 Linux 6.12 内核到用户态 `PID 1`，**没有任何一行代码来自黑盒脚本，100% 出自您的双手！**

---

## 7.6 常见踩坑与排错指南

| 故障现象 | 根本原因剖析 | 精准解决步骤 |
| :--- | :--- | :--- |
| 打印出 `Welcome to KickPi...` 横幅后卡住，敲键盘没反应无 `#` 提示符 | `/etc/inittab` 中控制台设备名写错（如写成了 `console::` 或 `ttyS0::`），或 `picocom` 未加 `-f n` 开启了硬件流控 | 确保 `inittab` 写为 `ttyS2::respawn:-/bin/sh`，且 `picocom` 使用 `-f n` 参数 |
| 启动报错 `can't open /dev/ttyS2: No such file or directory` | 内核未开启 `CONFIG_DEVTMPFS_MOUNT=y`，导致在执行 `rcS` 挂载 `/dev` 之前 `init` 就去寻找 `/dev/ttyS2` 失败 | 确保合并了第 6 章配置片段中的 `CONFIG_DEVTMPFS=y` 与 `CONFIG_DEVTMPFS_MOUNT=y` |

最小系统闭环已彻底跑通！下一章，我们将火力全开，把 KickPi K1 Mini 板载的**千兆以太网（含 NFS 模式激活）、USB 2.0/3.0、GPIO 心跳灯、温控传感器与工业控制总线**全部调通并满速压测！
