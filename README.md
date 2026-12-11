# MazeLab AMR

STM32F446RE 车载迷宫导航，构建号 `0x26121114`，适用于 C1 雷达零度朝向车尾的本组车辆。

本版根据实际施加的 PWM 和编码器反馈调整直行纠偏，目的是减小左右摆动。固件已在本车烧录，写入校验和复位后的构建号核验均通过。上一版 0x26121113 最近一次实车往返用时 62.744 秒。本版的实车摆幅和往返用时待测。

下载 [v26121114 完整 ZIP](https://github.com/PureTeacher/mazelab-amr/releases/download/v26121114/MazeLab-AMR-26121114.zip) 后，按 [烧录与运行](AMR/烧录与运行.md) 使用预编译 HEX。源码构建入口是 `AMR/build.ps1`。双击 `AMR-Console/启动控制台.cmd` 打开本地控制台，需要 Python 3 及支持 Web Bluetooth 的浏览器。
