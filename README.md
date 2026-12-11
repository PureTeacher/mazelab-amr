# MazeLab AMR

STM32F446RE 车载迷宫导航，构建号 `0x26121113`，适用于 C1 雷达零度朝向车尾的本组车辆。

本版用当前编码器读数和滤波轮速共同修正直行时的左右轮速差。固件已在本车烧录，写入校验和复位版本核验均通过。上一版 0x26121112 的实车去程和返程合计为 57.417 秒；本版实车往返用时待测。

下载 [v26121113 完整 ZIP](https://github.com/PureTeacher/mazelab-amr/releases/download/v26121113/MazeLab-AMR-26121113.zip) 后，按 [烧录与运行](AMR/烧录与运行.md) 使用预编译 HEX。源码构建入口是 `AMR/build.ps1`。双击 `AMR-Console/启动控制台.cmd` 打开本地控制台，需要 Python 3 及支持 Web Bluetooth 的浏览器。
