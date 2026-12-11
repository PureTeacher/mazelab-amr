"""Stationary C1 mounting check using the course car's raw BLE scan frames."""
import argparse
import asyncio
import math
import secrets
import statistics
import struct
import time
from collections import deque

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError
from lidarDecoder import ACK, BOOT, CONTROL, HELLO, SCAN, Frame, Parser, decode

CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"
UID = (0x2F0003, 0x56325009, 0x20313935)


def board_bearing(empty, board):
    """Find one board-width, wraparound-safe cluster of new, close returns."""
    if len(empty) < 5 or len(board) < 5:
        raise ValueError("有效扫描不足")
    bins = len(empty[0])
    if bins not in (180, 360) or any(len(s) != bins for s in empty + board):
        raise ValueError("扫描角度分辨率不一致")
    changed = []
    for i in range(bins):
        before = [s[i] for s in empty if s[i]]
        after = [s[i] for s in board if s[i]]
        changed.append(len(before) >= len(empty)*.75 and len(after) >= len(board)*.75
                       and 270 <= statistics.median(after) <= 460
                       and statistics.median(before) - statistics.median(after) > 200)
    # Start at a gap so a board crossing 359/0 degrees forms a single group.
    if all(changed):
        raise ValueError("场景变化过大")
    start = changed.index(False)
    groups, group = [], []
    for k in range(1, bins+1):
        i = (start+k) % bins
        if changed[i]:
            group.append(i)
        elif group:
            groups.append(group)
            group = []
    groups = [g for g in groups if len(g)*360/bins >= 8]
    if len(groups) != 1 or not 18 <= len(groups[0])*360/bins <= 44:
        raise ValueError("未分离出单块正前方纸板，请确认宽度、距离、背景和车身静止")
    angles = [math.radians((i+.5)*360/bins) for i in groups[0]]
    return math.degrees(math.atan2(sum(map(math.sin, angles)), sum(map(math.cos, angles)))) % 360


async def advertised():
    devices = await BleakScanner.discover(timeout=8, return_adv=True)
    return {d.address.upper(): d for d, adv in devices.values()
            if (adv.local_name or d.name) == "HC-04BLE"}


def restored_address(before, off1, off2, after):
    # Only the candidate must follow the complete on/off/off/on sequence.
    candidates = (before & after) - (off1 | off2)
    return next(iter(candidates)) if len(candidates) == 1 else None


async def identify():
    async def sample(prompt):
        await asyncio.to_thread(input, prompt)
        result = set(await advertised())
        print("广播地址：", ", ".join(sorted(result)) or "无")
        return result
    before = await sample("等任务结束，断开网页蓝牙，保持本车主控和蓝牙通电；准备好后按回车：")
    if not before:
        raise RuntimeError("未发现 HC-04BLE 广播；请检查模块供电和其他上位机连接。")
    off1 = await sample("仅关闭自己小车的蓝牙模块或整车电源，确认模块灯灭，再按回车：")
    off2 = set(await advertised())
    after = await sample("重新给本车主控、蓝牙和雷达供电，电机动力保持断开；等模块广播后按回车：")
    address = restored_address(before, off1, off2, after)
    if not address:
        raise RuntimeError("未找到唯一、稳定的断电消失再上电恢复的地址。请核对本车模块标签或重新识别。")
    print("本车电源切换对应的地址：", address)
    return address


async def run(address, probe=False):
    if not address:
        address = await identify()
    device = await BleakScanner.find_device_by_address(address, timeout=18)
    if not device:
        raise RuntimeError(f"看不到已指定的 {address}；请检查本车模块供电并断开网页蓝牙，再重试。")
    print("正在核对本车主控：", address)
    async with BleakClient(device, winrt={"use_cached_services": False}) as client:
        characteristic = client.services.get_characteristic(CHAR)
        if characteristic is None:
            services = ", ".join(service.uuid for service in client.services) or "无"
            raise RuntimeError(f"{address} 已连接，但缺少 FFE1 透传特征；设备报告的服务：{services}")
        queue = deque(maxlen=512)
        rx_bytes = 0
        await client.start_notify(characteristic, lambda _, data: queue.append(bytes(data)))
        parser = Parser()
        session = secrets.randbelow(0xffffffff)+1

        async def write(kind, payload):
            frame = Frame(kind, 0, 0, 0, payload).encode()
            response = "write-without-response" not in characteristic.properties
            for i in range(0, len(frame), 20):
                await client.write_gatt_char(CHAR, frame[i:i+20], response=response)

        def read():
            nonlocal rx_bytes
            while queue:
                chunk = queue.popleft()
                rx_bytes += len(chunk)
                for frame in parser.feed(chunk):
                    if frame.kind == 7 and len(frame.payload) == 138 and frame.payload[4] in (1, 2):
                        raise RuntimeError("车端任务正在运行，请在任务结束后标定")
                    if frame.kind == CONTROL and (decode(frame)["motor_active"] or not decode(frame)["outputs_idle"]):
                        raise RuntimeError("电机输出未处于静止状态")
                    yield frame

        build = None
        verified = idle = False
        deadline = time.monotonic()+8
        while time.monotonic()<deadline:
            for f in read():
                if f.kind == BOOT:
                    b = decode(f)
                    if tuple(b[k] for k in ("uid0","uid1","uid2")) != UID or b["fw_version"] != 0x30001:
                        raise RuntimeError("设备身份或固件版本不匹配")
                    build = b["build_id"]
                    verified = True
                if f.kind == CONTROL:
                    idle = True
            if verified and idle:
                break
            await asyncio.sleep(.03)
        if not verified or not idle:
            if not rx_bytes:
                raise RuntimeError("BLE 已连接，8 秒内收到 0 字节通知。请检查主控供电、主控 TX 到蓝牙 RX 的接线与共地。")
            raise RuntimeError(f"收到 {rx_bytes} 字节，BOOT 身份确认={verified}，空闲 CONTROL={idle}，CRC 错误={parser.crc_errors}。请保留此行。")
        await write(HELLO, struct.pack("<I",session))

        async def capture(prompt):
            if prompt:
                await asyncio.to_thread(input, prompt)
            queue.clear()
            parser.reset()
            scans, ids = [], set()
            deadline = time.monotonic()+15
            ack_at = 0
            while time.monotonic() < deadline:
                if time.monotonic() >= ack_at:
                    await write(ACK, bytes(12))
                    ack_at = time.monotonic()+.8
                for f in read():
                    if f.kind != SCAN:
                        continue
                    s = decode(f)
                    if s["start"] or s["scan_id"] in ids or s["valid"] < 32:
                        continue
                    ids.add(s["scan_id"])
                    if len(ids)>2:
                        scans.append(s["distances"])
                    if len(scans)==8:
                        return scans
                await asyncio.sleep(.02)
            raise RuntimeError("未收到足够的新鲜扫描，请检查 C1、供电和蓝牙")
        if probe:
            print(f"主控已验证，构建 0x{build:08X}，电机空闲。", flush=True)
            scans = await capture(None)
            valid_bins = [sum(v > 0 for v in scan) for scan in scans]
            print(f"收到 {len(scans)} 圈不同编号的新扫描，每圈 {min(valid_bins)}～{max(valid_bins)} 个有效角度。")
            return
        background = await capture("断开电机动力，保持雷达供电和车身静止。车头前方 0.8～2 m 处放固定背景，按回车：")
        target = await capture("保持车身与背景不动。在扫描平面、距雷达中心约 35 cm 的车头正前方，居中竖放约 20 cm 宽的平板。人退开，按回车：")
        angle = board_bearing(background, target)
        print(f"车头正前方对应 C1 原始顺时针角 {angle:.1f}°")
        if abs(angle-180) <= 6:
            print("与 180° 安装版 0x26121103 匹配。")
        else:
            print("结果与 180° 安装版不符，请保留测量值并重新核对安装角。")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--address")
    ap.add_argument("--probe", action="store_true", help="仅核对主控与实时雷达扫描，无需纸板")
    try:
        args = ap.parse_args()
        asyncio.run(run(args.address, args.probe))
    except (RuntimeError, ValueError, OSError, BleakError) as exc:
        raise SystemExit(str(exc))
