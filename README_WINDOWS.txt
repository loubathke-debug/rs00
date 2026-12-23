========================================================================
       RobStride 00 (RS00 CAN 2.0) 电机 Windows 测试详细使用说明书
       适用电机: RobStride 00 (RSQDD-PG-05-14-01A, CAN 2.0, 1 Mbps)
========================================================================

【一、CAN 模块适配定版清单（什么可用、什么不可用、为什么！）】

>>> ✅ 可用模块（仅限以下 2 类）<<<
1. [唯一主推 / 已实机验证] 紫色 隔离PCAN (PEAK PCAN-USB 兼容, VID 0C72 / PID 000C)
   - Windows 上位机设置 : 后端选 pcan, 接口选 PCAN_USBBUS1
   - Ubuntu  上位机设置 : 后端选 socketcan, 接口选 can0
   - 驱动要求           : Windows 装一次 PEAK 官方驱动；Ubuntu 原生免驱。

2. [可用] 已刷 gs_usb / candleLight 开源固件的 CAN 卡 (VID 1D50 / PID 606F)
   - Windows 上位机设置 : 后端选 gs_usb, 接口选 0
   - Ubuntu  上位机设置 : 后端选 socketcan, 接口选 can0
   - 驱动要求           : Ubuntu 免驱；Windows 需用 Zadig 将驱动替换为 WinUSB。

>>> ❌ 不可用模块（请务必避坑，不要浪费时间！）<<<
1. ❌ 灵足新版黑色 CAN_FDV01 (USB-CAN FD, 2026/3/3, CH340, VID 1A86 / PID 7523)
   - 不可用原因: 该模块是给新版 5 Mbps RS00-CANFD 电机配套的 CAN-FD 转接板，
     而本电机是 1 Mbps 经典 CAN 2.0 版。实机对测证实该模块无法向本电机正常发送指令
     （连灵足官方 MotorStudio 实测同样报"读取参数超时: 0X0000"）。

2. ❌ 达妙科技原厂固件 USB转CAN (未刷 gs_usb, VID 2E88 / PID 4603, 串口 COMx)
   - 不可用原因: 达妙原厂固件为私有串口透传协议，专为达妙自家 11 位标准帧 MIT 电机设计，
     对 RobStride 私有协议必需的 29 位扩展帧不兼容/无法正常收发。
     (仅将其重刷为 gs_usb / candleLight 开源固件，VID:PID 变为 1D50:606F 后方可用。)

3. ❌ 普通 USB-TTL 串口 / 仅支持 11 位标准帧或低于 1 Mbps 的廉价 CAN 盒
   - 不可用原因: RobStride 私有协议硬性要求 1 Mbps 经典 CAN 2.0 + 29 位扩展帧。


【二、官方驱动下载地址与 Windows 安装步骤（只装一次）】

--- 1. 紫色 隔离PCAN (PEAK PCAN-USB) 驱动下载与安装（主推） ---
  官方驱动页面 (免费):
    https://www.peak-system.com/Drivers.523.0.html?&L=1
    -> 下载【PEAK-System Driver Setup】(PEAK-System_Driver-Setup.exe)
  备用 PCAN-Basic 运行库 (若提示缺 PCANBasic.dll):
    https://www.peak-system.com/PCAN-Basic.239.0.html?&L=1
    -> 解压后将 x64\PCANBasic.dll 复制到 C:\Windows\System32\ 或 RS00_Tool.exe 同目录。
  安装步骤:
    1) 右键 PEAK-System_Driver-Setup.exe -> 以管理员身份运行 -> 一路下一步
       (组件界面务必勾选 PCAN-USB 和 PCAN-Basic)。
    2) 插上紫色 隔离PCAN -> 右键开始菜单 -> 打开【设备管理器】-> 展开【CAN-Hardware】:
       看到 "PCAN-USB" 且无黄色感叹号即安装成功！

--- 2. 已刷 gs_usb / candleLight 的 CAN 卡 (1D50:606F) ---
  Zadig 官方下载地址 (免费):
    https://zadig.akeo.ie/
  安装步骤:
    插上 CAN 卡 -> 管理员运行 Zadig -> 菜单 Options -> List All Devices ->
    选中 Geschwister Schneider CAN adapter / candleLight -> 目标选 WinUSB -> 点 Replace Driver。


【三、安全红线与紫色隔离 PCAN 接线】
⚠️ 安全红线:
  1. 必须先固定电机底座再通电，防止转动反作用力甩飞缠线！
  2. RS00 支持 24V ~ 60V DC（24V/5A 以上或 48V 均可），严禁电源正负极反接！
  3. 运行中随时敲键盘【空格键 SPACE】或点右上角红色【急停/失能】立即断力矩！
  4. 用 24V 电源时，务必保持顶部绿色【24V/6.25A 安全保护】勾选。

紫色 隔离PCAN 接线（看橙色端子旁丝印 H - CAN - L）:
  - 下端子 H (靠近红色 120R 拨码侧) ---> 接电机 CAN_H
  - 上端子 L (靠近 POW 指示灯侧)    ---> 接电机 CAN_L
  - 红色 120R 拨码开关              ---> 拨到【ON】侧（接入 120 欧终端电阻）
  - 无需共地（已电气隔离）。
  * 提示: CAN_H 与 CAN_L 接反不会烧坏，只是扫不到电机，对调两根线即可。


【四、Windows 启动上位机（两种方式）】
方式 A: 零 Python 免安装 .exe 版 (RS00_Tool_Windows.zip，最推荐发给别人)
  1) 必须先将压缩包【完整解压】到文件夹（切勿在压缩包内直接双击！）。
  2) 进入 RS00_Tool 文件夹，双击【RS00_Tool.exe】启动。
  3) 若 Windows 安全中心拦截提示"已保护你的电脑"，点【更多信息】->【仍要运行】。

方式 B: 源码一键启动版 (RS00_Windows_Pack.zip，需电脑已装 Python 3.10+)
  1) 解压后双击【run_windows.bat】（首次自动建 .venv 并走清华源装依赖，以后秒开）。
  2) 如需打包成免安装 .exe，双击【build_windows_exe.bat】，把生成的 dist\RS00_Tool\ 发给对方。


【五、上位机 5 步完成电机测试】
1. 选口连接:
   - 紫色 PCAN : 后端选 pcan, 接口选 PCAN_USBBUS1 (Ubuntu 选 socketcan / can0)
   - gs_usb 卡 : 后端选 gs_usb, 接口选 0 (Ubuntu 选 socketcan / can0)
   确认左侧显示绿色【已连接】（未连接则点顶部【连接 CAN】）。

2. 一键扫描 (零运动，最安全):
   点顶部蓝色【一键扫描协议 & ID (零运动)】。
   正常自动识别: 协议=Private、ID=127、VBUS≈23.8~24.5V (绿色)、故障状态=无故障(OK)。

3. 静态体检 (零运动):
   点左侧蓝色【① 一键 24V 静态体检】-> 日志出现 [PASS]、驱动温度显示室温即正常。

4. 微动综合测试 (验定位、转矩与供电):
   确认电机已固定牢！切到【实时波形 & 数据记录】（可点"开始录制 CSV"保存数据）->
   点紫色【② 一键 24V 微动综合测试】-> 弹窗点 Yes。
   电机柔和正反微动 ±28.6° 后自动回位失能，日志打印 [PASS] 即完全合格！

5. 手动测试 4 种控制模式 (切到【全模式控制测试】):
   统一顺序: 选模式 -> 点【切换模式并应用 24V 限幅】-> 点绿色【使能电机】-> 发指令
   - 位置模式(1-PP)  : 点 +30° / -30° / +90° 测试定位。
   - 速度模式(2-Vel) : 先发 2.0 rad/s (24V建议 ≤12 rad/s)，测完先点【速度归零】再失能。
   - 运控/MIT(0)     : 务必【先点使能电机】，再点【正弦跟踪测试 (±0.5rad, 0.5Hz)】。
   - 电流模式(3-Cur) : 空载切勿给大电流！只填 0.1~0.3A 轻捏感受力矩，测完立刻归零。

* 测试收尾: 点【失能停止】->【断开 CAN】-> 关闭软件 -> 最后关闭直流电源。


【六、常见故障速查】
1. PCAN 报缺 PCANBasic.dll  -> 重装 PEAK-System_Driver-Setup.exe 并勾选 PCAN-Basic。
2. PCAN 打不开/被占用        -> 关闭 PCAN-View 等其他 CAN 软件后重试。
3. gs_usb 报找不到设备       -> 用 Zadig 替换为 WinUSB，并确认设备是 1D50:606F。
4. 连上了但扫不到电机        -> (1)确认是可用模块 (2)24V开了吗 (3)对调 CANH/CANL (4)120R ON。
5. 运动中触发欠压急停        -> 24V 电源电流过小(<3A)或线太细，换 >=5A 电源。
========================================================================
