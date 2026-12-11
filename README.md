# MazeLab AMR

STM32F446RE 车载迷宫导航，构建号 `0x26121115`，适用于 C1 雷达零度朝向车尾的本组车辆。

本版在雷达连续两圈确认出口后支持连续直角转弯，以减少内轮反转的等待。固件已在本车烧录并通过回读校验。公布验收路线的滞后模型仿真从启动到停车用时 42.20 秒。实车测试反馈仍未达到 50 秒目标。

下载 [v26121115 完整 ZIP](https://github.com/PureTeacher/mazelab-amr/releases/download/v26121115/MazeLab-AMR-26121115.zip) 后，按 [烧录与运行](AMR/烧录与运行.md) 使用预编译 HEX。源码构建入口是 `AMR/build.ps1`。双击 `AMR-Console/启动控制台.cmd` 打开本地控制台，需要 Python 3 及支持 Web Bluetooth 的浏览器。
