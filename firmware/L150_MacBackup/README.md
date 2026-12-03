# L150 Mac 固件源码备份

这个分支只保留自写的 GCC 配置、本地网页查看器、离线轨迹、LAV 脱困逻辑及测试；需要自己的匹配厂家源码。没有上传厂家源码、固件文件、Flash 备份或本机串口设备标识。

- `baseline`：用自己解压的原厂工程作为输入，只恢复 GCC 编译版。
- `trace` / `escape`：先用同分支 `firmware/L150_GridMap/` 内的原有建图接入脚本，把建图合入自己的厂家工程。用那个工程作为输入，在独立输出目录恢复带轨迹 / 带轨迹和自动脱困的版本。
- 运行 `python3 restore_mac_build.py <输入工程> <新目录> --mode escape`，然后进入新目录运行 `python3 build_gcc.py`。
- 查看器使用 pyserial。运行 `python3 l150_trace_viewer.py --port /dev/cu.usbserial-XXXX`，用本机的真实设备名，网页数据只在本机使用。旧版仅建图时用 `l150_browser_viewer.py`。
- 轨迹版已通过实车静态/移动显示验证。脱困版以模拟及编译校验为准，烧录前需确认主控和备份，先在平地开阔场地测试，不保证狭窄死角一定能退出。
