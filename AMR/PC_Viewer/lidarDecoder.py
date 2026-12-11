"""Week3 binary wire protocol. No GUI or third-party dependencies."""
from dataclasses import dataclass
import binascii
import struct

MAGIC = b'\xa5\x5a'
VERSION = 1
MAX_PAYLOAD = 768
SCAN, IMU, STATUS, ENCODER = 1, 2, 3, 4
BOOT, CONTROL = 5, 6
NAV_COMMAND = 0x85
ARM_NAV = 0x86
BOOT_STRUCT = struct.Struct('<12I')
BOOT_KEYS = ('schema session fw_version uid0 uid1 uid2 boot_seq retained_valid '
             'raw_rcc_csr previous_fatal startup_outputs_idle build_id').split()
CONTROL_STRUCT = struct.Struct('<10I13i5I')
CONTROL_KEYS = ('schema session fw_version boot_seq sample_seq epoch state fault dt_us imu_age_us '
                'left_delta right_delta left_mmps right_mmps target_left_mmps target_right_mmps '
                'pwm_left_permille pwm_right_permille x_mm y_mm theta_mrad goal_x_mm goal_y_mm '
                'motor_active outputs_idle nav_inhibited path_remaining points_reached').split()
HELLO, ACK, ZERO, CALIBRATE, RETRY = 0x80, 0x81, 0x82, 0x83, 0x84
HEADER = struct.Struct('<2sBBHHIH')
IMU_STRUCT = struct.Struct('<6hiIHH')
STATUS_STRUCT = struct.Struct('<16I')
ENCODER_STRUCT = struct.Struct('<IIIiiii8I')
ENCODER_KEYS = ('session', 'fw_version', 'samples', 'left_total', 'right_total',
                'left_delta', 'right_delta', 'motor_active', 'outputs_idle',
                'nav_inhibited', 'stops', 'epoch', 'uid0', 'uid1', 'uid2')
STATUS_KEYS = ('fw_version', 'session', 'uptime_ms', 'lidar_bytes', 'lidar_ht',
               'lidar_tc', 'lidar_overwrite', 'lidar_resync', 'imu_reads',
               'imu_fresh', 'imu_errors', 'tx_frames', 'tx_bytes', 'tx_errors',
               'scan_coalesced', 'error_flags')


def crc16(data: bytes) -> int:
    return binascii.crc_hqx(data, 0xffff)


@dataclass(frozen=True)
class Frame:
    kind: int
    seq: int
    timestamp_ms: int
    flags: int
    payload: bytes

    def encode(self) -> bytes:
        if len(self.payload) > MAX_PAYLOAD:
            raise ValueError('payload exceeds 768 bytes')
        packet = HEADER.pack(MAGIC, VERSION, self.kind, len(self.payload),
                             self.seq & 0xffff, self.timestamp_ms & 0xffffffff,
                             self.flags) + self.payload
        return packet + struct.pack('<H', crc16(packet[2:]))


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.crc_errors = 0
        self.header_errors = 0
        self.discarded_bytes = 0

    def reset(self):
        self.discarded_bytes += len(self.buffer)
        self.buffer.clear()

    def feed(self, data: bytes):
        # Even an arbitrarily large caller chunk never creates an unbounded buffer.
        for offset in range(0, len(data), 1024):
            self.buffer.extend(data[offset:offset + 1024])
            while True:
                pos = self.buffer.find(MAGIC)
                if pos < 0:
                    keep = 1 if self.buffer.endswith(MAGIC[:1]) else 0
                    self.discarded_bytes += len(self.buffer) - keep
                    if keep:
                        self.buffer[:] = MAGIC[:1]
                    else:
                        self.buffer.clear()
                    break
                if pos:
                    self.discarded_bytes += pos
                    del self.buffer[:pos]
                if len(self.buffer) < HEADER.size:
                    break
                _, version, kind, length, seq, timestamp, flags = HEADER.unpack_from(self.buffer)
                if version != VERSION or length > MAX_PAYLOAD:
                    self.header_errors += 1
                    self.discarded_bytes += 1
                    del self.buffer[0]
                    continue
                total = HEADER.size + length + 2
                if len(self.buffer) < total:
                    break
                raw = bytes(self.buffer[:total])
                if crc16(raw[2:-2]) != struct.unpack_from('<H', raw, total - 2)[0]:
                    self.crc_errors += 1
                    self.discarded_bytes += 1
                    del self.buffer[0]
                    continue
                del self.buffer[:total]
                yield Frame(kind, seq, timestamp, flags, raw[HEADER.size:-2])


def decode(frame: Frame) -> dict:
    p = frame.payload
    if frame.kind in (BOOT, CONTROL):
        layout, keys = (BOOT_STRUCT, BOOT_KEYS) if frame.kind == BOOT else (CONTROL_STRUCT, CONTROL_KEYS)
        if len(p) != layout.size:
            raise ValueError('invalid BOOT/CONTROL length')
        data = dict(zip(keys, layout.unpack(p)))
        if data['schema'] != 1:
            raise ValueError('unsupported commissioning schema')
        boolean = ('retained_valid', 'startup_outputs_idle') if frame.kind == BOOT else ('motor_active', 'outputs_idle', 'nav_inhibited')
        if any(data[key] not in (0, 1) for key in boolean):
            raise ValueError('invalid commissioning state flags')
        if frame.kind == CONTROL and (data['motor_active'] and data['outputs_idle']):
            raise ValueError('inconsistent CONTROL output state')
        return data
    if frame.kind == SCAN:
        if len(p) < 12:
            raise ValueError('short SCAN')
        scan_id, count, start, step, span, valid = struct.unpack_from('<6H', p)
        if count not in (180, 360) or len(p) != 12 + count * 2:
            raise ValueError('SCAN count/length mismatch')
        if step == 0 or count * step != 36000 or start >= 36000:
            raise ValueError('invalid SCAN angles')
        distances = struct.unpack_from(f'<{count}H', p, 12)
        if valid != sum(d > 0 for d in distances):
            raise ValueError('SCAN valid count mismatch')
        return dict(scan_id=scan_id, count=count, start=start, step=step,
                    span_ms=span, valid=valid, distances=distances)
    if frame.kind == IMU:
        if len(p) != IMU_STRUCT.size:
            raise ValueError('invalid IMU length')
        v = IMU_STRUCT.unpack(p)
        return dict(accel_mg=v[:3], gyro_dps=tuple(n / 10.0 for n in v[3:6]),
                    heading_deg=v[6] / 1000.0, sample_seq=v[7], age_ms=v[8], state=v[9])
    if frame.kind == STATUS:
        if len(p) != STATUS_STRUCT.size:
            raise ValueError('invalid STATUS length')
        return dict(zip(STATUS_KEYS, STATUS_STRUCT.unpack(p)))
    if frame.kind == ENCODER:
        if len(p) != ENCODER_STRUCT.size:
            raise ValueError('invalid ENCODER length')
        data = dict(zip(ENCODER_KEYS, ENCODER_STRUCT.unpack(p)))
        if any(data[k] not in (0, 1) for k in ('motor_active', 'outputs_idle', 'nav_inhibited')):
            raise ValueError('invalid ENCODER state flags')
        if data['motor_active'] and data['outputs_idle']:
            raise ValueError('inconsistent ENCODER output state')
        return data
    raise ValueError(f'unknown telemetry type: {frame.kind}')

