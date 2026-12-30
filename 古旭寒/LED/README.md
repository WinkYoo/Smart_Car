# 龙芯 2K0301 核心板 GPIO 外接 LED 点灯练习

**使用核心板GPIO88控制一个外接LED。** 运行后亮0.5秒、灭0.5秒，闪烁5次后熄灭并退出。

本例在已安装LoongOS/Linux的核心板上运行。**可以通过MobaXterm的SSH会话直接在板上编辑代码；板上有可用GCC及开发头文件时，也可以直接编译、运行。** 优先尝试下面第三节；电脑交叉编译是另一种方式。

## 一、先接线

准备一只普通红色LED和一只 **1kΩ限流电阻**，连接：

```text
核心板 GPIO88 ── 1kΩ电阻 ── LED正极（长脚）
                            LED负极（短脚）── 核心板GND
```

先断电接线，确认后再给核心板供电。电阻必须串联，不能省略。LED若已剪脚，用器件标记或万用表确认极性。接上述方式时，高电平点亮、低电平熄灭，不需要把LED接到5V。

`88` 指核心板引脚图上印刷的GPIO编号，**不是连接器的第88脚**。按资料里的 `芯片资料/4、核心板引脚图/龙芯301核心板引脚图.jpg`，将VCP/OTG接口朝下，标记88的焊盘在板子右侧外排、84下方、73上方。地线接明确标记 `GND` 的焊盘。

程序只配置GPIO88，不控制核心板自带的三色灯。测试期间GPIO88应只连接这组LED、电阻，不与其他外设共用。

## 二、文件放在哪里

都在 `D:/智能车/参考代码/LED/`：

- `led_blink.c`：独立C源码，不依赖OpenCV、原SDK库或Motor4。
- `build.sh`：在Ubuntu/WSL里执行的编译脚本。
- `README.md`：本操作说明。

GPIO地址、方向寄存器和引脚复用规则依据本地SDK的 `Libraries/Driver/inc/LQ_HW_GPIO.hpp`、`LQ_HW_GPIO.cpp`、`LQ_MAP_ADDR.cpp`；GPIO88引出位置依据核心板引脚图。

## 三、优先尝试：通过MobaXterm SSH在板上编译

《双龙MINI派初级使用手册》第8～9页说明，SSH连接后的右侧终端可以执行板卡上的文件编辑、程序调试等命令。在这个终端输入的命令由核心板执行。这里使用的是SSH连接到板卡的终端，不是MobaXterm的本地终端。

先按第五节建立SSH连接，再检查板上是否有编译器：

```bash
gcc --version
```

本地资料没有明确列出出厂系统是否预装GCC，应以这条命令的实际输出为准。若能显示版本，可以继续尝试下面的编译；编译还需要匹配的C库开发头文件。

将本目录的 `led_blink.c` 源码上传到板卡 `/root`，或在板卡终端直接创建、编辑它：

```bash
cd /root
vi led_blink.c
```

使用vi时按 `i` 进入编辑，粘贴本目录 `led_blink.c` 的完整内容，按 `Esc`，输入 `:wq` 后回车保存。源码已经上传时，也可用同一命令打开修改。

接好外接LED后，在同一个SSH终端执行：

```bash
cd /root
gcc -std=c11 -O2 -Wall -Wextra -Werror led_blink.c -o led_blink
./led_blink
```

**此流程的编辑、编译、运行全部发生在核心板上，不需要电脑上的Ubuntu/WSL，也不需要再上传编译结果。** 编译出新程序后，直接运行即可验证。

若 `gcc` 提示 `not found`，只能说明当前板卡没有这个可用命令，SSH文件编辑仍然可用。这时可以按板厂对应固件的方法安装开发工具，或者使用下一节的电脑交叉编译方式。若报告缺少 `stdio.h` 等头文件，则需要补齐该固件对应的开发环境。

## 四、备用：在电脑的Ubuntu/WSL里编译

这一节的命令在**电脑的Ubuntu/WSL终端**执行，需要先安装板厂配套的LoongArch交叉编译工具链。

使用WSL时：

```bash
cd '/mnt/d/智能车/参考代码/LED'
bash build.sh
```

使用Ubuntu虚拟机时，把整个LED文件夹放进虚拟机，`cd` 到其实际位置，再执行 `bash build.sh`。

脚本默认查找SDK配置里的编译器：

```text
/opt/loongson-gnu-toolchain-8.3-x86_64-loongarch64-linux-gnu-rc1.3-1/bin/loongarch64-linux-gnu-gcc
```

如果编译器安装在其他目录，使用自己的实际路径：

```bash
CC=/实际工具链目录/bin/loongarch64-linux-gnu-gcc bash build.sh
```

脚本实际上执行的编译命令是：

```bash
/opt/loongson-gnu-toolchain-8.3-x86_64-loongarch64-linux-gnu-rc1.3-1/bin/loongarch64-linux-gnu-gcc \
  -std=c11 -O2 -Wall -Wextra -Werror led_blink.c -o led_blink
```

成功后，当前文件夹会出现一个没有扩展名的 `led_blink` 文件。`file led_blink` 应显示LoongArch架构的ELF文件。**上传这个文件，不是只上传 `.c` 源码，也不是Windows的 `.exe`。**

第三节的板上编译与本节的电脑交叉编译是两条可选路径，不需要同时完成。

## 五、连接核心板并上传

按照你指定的《双龙MINI派初级使用手册》第5～9页：

1. Type-C数据线连接核心板调试口与电脑，安装CH340驱动。
2. MobaXterm新建 `Serial` 会话，选择实际COM号、波特率 `115200`。
3. 出现 `LoongOS login:` 时按手册登录 `root`，若账户配置已修改则使用实际配置。
4. 按手册配好Wi-Fi，执行 `ifconfig` 查看板卡 `wlan0` 的IP。
5. 电脑和板卡处于同一局域网，MobaXterm新建SSH会话，输入板卡IP、用户名 `root`、端口 `22`。
6. 在SSH左侧文件面板进入 `/root`。若按第三节在板上编译，上传 `led_blink.c` 源码；若按第四节在电脑编译，上传编译得到的 `led_blink` 可执行文件。

也可以在**电脑的Ubuntu/WSL终端**执行SCP；示例IP需换为实际板卡IP：

```bash
scp led_blink root@192.168.1.100:/root/led_blink
```

若提示板端不支持SFTP，可尝试 `scp -O`。

## 六、在核心板运行

下面命令在**MobaXterm连接到核心板后的root终端**执行：

```bash
cd /root
chmod 755 led_blink
./led_blink
```

预期：终端打印 `GPIO88 HIGH, LED ON` / `GPIO LOW, LED OFF`，同时外接LED闪烁5次，约5秒后打印 `Done. External LED off.` 并退出。看到终端提示说明程序已运行，灯是否按预期闪烁还需同时观察实物。

仅查看配置或帮助，不操作硬件：

```bash
./led_blink --dry-run
./led_blink --help
```

按Ctrl+C会请求结束闪烁并将GPIO88输出拉低。本例没有设置开机自启；重新启动后需要再次执行 `./led_blink`，保存的程序文件无需每次重新上传。

## 七、想换一个GPIO

在 `led_blink.c` 文件开头找到：

```c
#define LED_GPIO 88U
```

改为你确认空闲且已引出的GPIO编号，重新编译、上传，再将LED接到对应引脚。程序会计算对应的方向、输出和复用寄存器。选择新引脚前应查引脚图和外设用途；本次直接按GPIO88测试即可。

## 八、遇到问题

| 提示或现象 | 处理方法 |
|---|---|
| 板卡上 `gcc: not found` | 当前系统未提供可用的gcc命令，可安装配套开发工具，或使用电脑交叉编译 |
| 电脑找不到编译器 | 安装板厂工具链或用 `CC=... bash build.sh` 指定实际路径 |
| `Exec format error` | 文件架构不对，检查是否用LoongArch编译器编译 |
| `Permission denied` | 先执行 `chmod 755 led_blink`，硬件访问使用root账户 |
| `open /dev/mem` / `mmap` 失败 | 核对root权限及板上固件是否支持SDK所用的寄存器访问方式 |
| 文件存在却提示 `not found` 或库版本不匹配 | 核对工具链与板厂固件的动态加载器、C库是否配套 |
| `Hardware access requires LoongArch Linux` | 当前程序运行在非LoongArch机器上，应上传到龙芯板再运行 |
| 终端打印正常，灯不闪 | 核对GPIO88接线、LED正负极、串联电阻、共地，以及引脚是否被其他程序占用 |
| 脚本出现回车符错误 | 用编辑器将 `build.sh` 行尾设为LF后重试 |

本例依据本地SDK和引脚图编写，当前环境没有可用LoongArch工具链、没有连接目标板，因此尚未完成LoongArch编译及实物点灯验证。
