"""Read C1 calibration scans over the course car's ST-LINK, in hot-plug mode."""
import argparse
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import time

from check_lidar_mount import UID, board_bearing

PROBE = "0673FF554857847167232520"
# Build-specific (maze, g_motor) symbols from the linked release maps.
STATE_ADDRESSES = {
    0x26121102: (0x2000A438, 0x2000A524),
    0x26121103: (0x2000A438, 0x2000A524),
    0x26121113: (0x2000A468, 0x2000A5D0),
    0x26121114: (0x2000A468, 0x2000A5D0),
    0x26121115: (0x2000A468, 0x2000A5D0),
    0x26121116: (0x2000A468, 0x2000A5D0),
    0x26121117: (0x2000A46C, 0x2000A5D4),
    0x26121112: (0x2000A468, 0x2000A5D0),
    0x26121111: (0x2000A450, 0x2000A5B8),
    0x26121110: (0x2000A450, 0x2000A5B8),
    0x26121109: (0x2000A450, 0x2000A5B8),
    0x26121108: (0x2000A450, 0x2000A53C),
    0x26121107: (0x2000A450, 0x2000A53C),
    0x26121106: (0x2000A450, 0x2000A53C),
    0x26121105: (0x2000A444, 0x2000A530),
    0x26121104: (0x2000A444, 0x2000A530),
}
BOOT = 0x20000618
LIDAR = 0x2000A0DC
GENERATION = LIDAR + 368


def programmer():
    cli = shutil.which("STM32_Programmer_CLI.exe")
    if cli:
        return cli
    matches = sorted(Path("D:/STM32CubeIDE_1.17.0/STM32CubeIDE/plugins").glob(
        "com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*/tools/bin/STM32_Programmer_CLI.exe"))
    if not matches:
        raise RuntimeError("找不到 STM32CubeProgrammer CLI")
    return str(matches[-1])


class Reader:
    def __init__(self, folder):
        self.cli = programmer()
        self.folder = Path(folder)

    def blocks(self, *regions):
        args = [self.cli, "-c", "port=SWD", "sn="+PROBE, "mode=HOTPLUG"]
        files = []
        for i,(address,size) in enumerate(regions):
            path = self.folder / f"part{i}.bin"
            path.unlink(missing_ok=True)
            args.extend(["-u", hex(address), hex(size), str(path)])
            files.append(path)
        result = subprocess.run(args, capture_output=True, timeout=12)
        if result.returncode or not all(p.exists() for p in files):
            detail = (result.stdout+result.stderr).decode(errors="replace").strip().splitlines()
            raise RuntimeError("无法读取本组 ST-LINK。"+(detail[-1] if detail else "请检查 USB 和主控供电。"))
        blocks = [p.read_bytes() for p in files]
        if any(len(b)!=size for b,(_,size) in zip(blocks,regions)):
            raise RuntimeError("ST-LINK 读取长度异常")
        return blocks

    def identity(self):
        uid,boot = self.blocks((0x1FFF7A10,12),(BOOT,8))
        version,build = struct.unpack("<II",boot)
        if struct.unpack("<III",uid)!=UID or version!=0x30001 or build not in STATE_ADDRESSES:
            raise RuntimeError("主控身份或构建不匹配，停止采集")
        self.maze, self.motor = STATE_ADDRESSES[build]
        return build

    def capture(self, count):
        scans, previous = [], None
        end = time.monotonic()+25
        while len(scans)<count and time.monotonic()<end:
            motor,state,before,snapshot,after = self.blocks(
                (self.motor,4),(self.maze+120,4),(GENERATION,4),(LIDAR,376),(GENERATION,4))
            if int.from_bytes(motor,"little") or state[1] in (1,2):
                raise RuntimeError("请等待车端任务结束并断开电机动力，再进行静态测量")
            generation = int.from_bytes(after,"little")
            if before!=snapshot[368:372] or before!=after or not generation:
                continue
            # Observe a new completed revolution after beginning each capture.
            if previous is None:
                previous = generation
                continue
            if generation==previous:
                continue
            previous=generation
            distances=struct.unpack_from("<180H",snapshot)
            valid=struct.unpack_from("<H",snapshot,362)[0]
            if valid>=32 and valid==sum(v>0 for v in distances):
                scans.append(distances)
        if len(scans)!=count:
            raise RuntimeError(f"读到 {len(scans)}/{count} 圈有效新扫描。请检查雷达供电、旋转和数据线。")
        return scans


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--probe",action="store_true",help="只验证主控与实时扫描")
    args=ap.parse_args()
    with tempfile.TemporaryDirectory() as folder:
        reader=Reader(folder)
        print(f"主控已验证，构建 0x{reader.identity():08X}",flush=True)
        reader.capture(1)
        print("雷达正在输出新扫描。",flush=True)
        if args.probe:
            return
        input("保持车身静止，正前方 0.8～2 m 处有固定背景；先不放纸板，按回车：")
        background=reader.capture(8)
        input("在扫描平面内，距雷达中心约 35 cm 的车头正前方居中放约 20 cm 宽的平板，按回车：")
        angle=board_bearing(background,reader.capture(8))
        print(f"车头正前方对应 C1 原始顺时针角 {angle:.1f}°")
        print("与 180° 安装版匹配。" if abs(angle-180)<=6 else "请按测量角度重新核对安装版。")


if __name__=="__main__":
    try:
        main()
    except (OSError,RuntimeError,ValueError,subprocess.TimeoutExpired) as exc:
        raise SystemExit(str(exc))
