# MazeLab AMR

STM32F446RE 车载迷宫导航，构建号 `0x26121117`，适用于 C1 雷达零度朝向车尾的本组车辆。

小车进入新格时提前观测出口。若下一圈雷达确认同一出口，小车可在接近格心时连续过格。固件已在本车烧录并通过回读校验。在每圈扫描耗时 300 毫秒的公布布局仿真中，去程为 27.31 秒，返程为 26.08 秒。新版的实车去程及往返用时待测。

下载 [v26121117 完整 ZIP](https://github.com/PureTeacher/mazelab-amr/releases/download/v26121117/MazeLab-AMR-26121117.zip) 后，按 [烧录与运行](AMR/烧录与运行.md) 使用预编译 HEX。源码构建入口是 `AMR/build.ps1`。双击 `AMR-Console/启动控制台.cmd` 打开本地控制台，需要 Python 3 及支持 Web Bluetooth 的浏览器。
