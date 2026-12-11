# MazeLab AMR

STM32F446RE 车载迷宫导航，构建号 `0x26121112`，适用于 C1 雷达零度朝向车尾的本组车辆。

本版在直道使用雷达侧墙修正航向和横向位置，并在折返前复扫未确认的出口。已完成实车烧录与启动版本核验。公布迷宫含轮速滞后的仿真从启动到返程停车为 46.43 秒，实车往返用时待测。

下载 [v26121112 完整 ZIP](https://github.com/PureTeacher/mazelab-amr/releases/download/v26121112/MazeLab-AMR-26121112.zip) 后，按 [烧录与运行](AMR/烧录与运行.md) 使用预编译 HEX。源码构建入口是 `AMR/build.ps1`。双击 `AMR-Console/启动控制台.cmd` 打开本地控制台，需要 Python 3 及支持 Web Bluetooth 的浏览器。
