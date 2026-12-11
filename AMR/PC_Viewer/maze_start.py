"""Start one onboard maze mission and display read-only progress over BLE."""
import argparse
import asyncio
import secrets
import struct
import time
from bleak import BleakScanner
from ble_serial import BleSerial
from lidarDecoder import Frame, Parser, BOOT, BOOT_STRUCT

VERSION = 0x00030001
STATES = {1: "扫描", 2: "行驶", 3: "完成", 4: "故障停车"}


def frames(link, parser):
    return parser.feed(link.read(2048))


def run(args):
    address = args.address
    if not address:
        devices = asyncio.run(BleakScanner.discover(timeout=5, return_adv=True))
        matches = [d.address for d, adv in devices.values()
                   if (adv.local_name or d.name) == args.name]
        if len(matches) != 1:
            raise RuntimeError(f"找到 {len(matches)} 台 {args.name}：{matches}。用 --address 指定本组设备。")
        address = matches[0]
    link = BleSerial(device_name=args.name, address=address)
    try:
        parser = Parser()
        end = time.monotonic() + 10
        while time.monotonic() < end:
            boot = next((f for f in frames(link, parser)
                         if f.kind == BOOT and len(f.payload) == BOOT_STRUCT.size), None)
            if boot:
                version = BOOT_STRUCT.unpack(boot.payload)[2]
                if version != VERSION:
                    raise RuntimeError(f"连接到固件 0x{version:08x}，需要 0x{VERSION:08x}")
                break
        else:
            raise RuntimeError("10 秒内未收到有效 BOOT 帧。请检查蓝牙串口和主控供电。")
        ident = secrets.randbelow(0xffffffff) + 1
        packet = Frame(0x87, 0, 0, 0, struct.pack("<I4B", ident, *args.coords)).encode()
        for pos in range(0, len(packet), 20):
            link.write(packet[pos:pos + 20])
        print(f"已发送起终点 {args.coords}，等待车端确认。", flush=True)
        deadline = time.monotonic() + 6
        previous = None
        while time.monotonic() < deadline:
            for f in frames(link, parser):
                if f.kind != 7 or len(f.payload) != 138:
                    continue
                job, state, cell, nxt, returning, fault, out, back = struct.unpack_from("<I5BII", f.payload)
                if job != ident:
                    continue
                deadline = time.monotonic() + 6
                values = state, cell, nxt, returning, fault
                if previous != values:
                    print(f"{'返程' if returning else '去程'} {STATES.get(state,state)} "
                          f"格 ({cell%5},{cell//5}) → ({nxt%5},{nxt//5})  "
                          f"去程 {out/1000:.2f}s  回程 {back/1000:.2f}s", flush=True)
                    previous = values
                if state in (3, 4):
                    grid = struct.unpack_from("121b", f.payload, 17)
                    for row in range(10, -1, -1):
                        print("".join("#" if v>=2 else "." if v<=-2 else "?"
                                      for v in grid[11*row:11*row+11]))
                    if fault:
                        raise RuntimeError(f"车端故障码 {fault}")
                    return
        raise RuntimeError("未收到本次任务状态或遥测已中断。请观察车辆，确认静止后再开始新尝试。")
    finally:
        link.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("coords", nargs=4, type=int, choices=range(5), metavar="N",
                    help="依次输入起点 x y 和终点 x y，各 0 至 4")
    ap.add_argument("--address", help="本组 HC-04BLE 的蓝牙地址")
    ap.add_argument("--name", default="HC-04BLE")
    run(ap.parse_args())
