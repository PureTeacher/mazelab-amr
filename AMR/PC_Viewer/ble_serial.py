"""Synchronous BLE UART adapter for the Week4 PC worker.

HC-04BLE exposes an FFE1 transparent serial characteristic.  The existing
viewer expects a small synchronous serial-like object, so this adapter runs
asyncio/bleak on a private thread and presents bounded read/write methods.
"""
from __future__ import annotations

import asyncio
import threading
import time


class BleSerial:
    def __init__(
        self,
        device_name: str = "HC-04BLE",
        address: str | None = None,
        service_uuid: str = "0000ffe0-0000-1000-8000-00805f9b34fb",
        characteristic_uuid: str = "0000ffe1-0000-1000-8000-00805f9b34fb",
        connect_timeout: float = 15.0,
    ) -> None:
        self.device_name = device_name
        self.address = address.upper() if address else None
        self.service_uuid = service_uuid
        self.characteristic_uuid = characteristic_uuid
        self.connect_timeout = connect_timeout

        self._buffer = bytearray()
        self._condition = threading.Condition()
        self._ready = threading.Event()
        self._closed = threading.Event()
        self._error: Exception | None = None
        self._client = None
        self._device = None
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(
            target=self._thread_main,
            name="hc04ble-transport",
            daemon=True,
        )
        self._thread.start()
        if not self._ready.wait(connect_timeout):
            self.close()
            raise TimeoutError("HC-04BLE connection timed out")
        if self._error:
            self.close()
            raise self._error

    @property
    def device(self) -> dict:
        device = self._device
        if device is None:
            return {"name": self.device_name, "address": self.address, "transport": "ble"}
        return {
            "name": device.name or self.device_name,
            "address": device.address,
            "service_uuid": self.service_uuid,
            "characteristic_uuid": self.characteristic_uuid,
            "transport": "ble",
        }

    def _thread_main(self) -> None:
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._connect())
            self._ready.set()
            self._loop.run_forever()
        except Exception as exc:
            self._error = exc
            self._ready.set()
        finally:
            client, self._client = self._client, None
            if client is not None:
                try:
                    self._loop.run_until_complete(client.disconnect())
                except Exception:
                    pass
            try:
                self._loop.run_until_complete(self._loop.shutdown_asyncgens())
            except Exception:
                pass
            self._loop.close()
            with self._condition:
                self._condition.notify_all()

    async def _connect(self) -> None:
        from bleak import BleakClient, BleakScanner

        def match(device, advertisement) -> bool:
            name = advertisement.local_name or device.name
            if name != self.device_name:
                return False
            return self.address is None or device.address.upper() == self.address

        if self.address is None:
            candidates = {}

            def on_detection(device, advertisement) -> None:
                if match(device, advertisement):
                    previous = candidates.get(device.address)
                    rssi = advertisement.rssi or -999
                    if previous is None or rssi > (previous[1].rssi or -999):
                        candidates[device.address] = (device, advertisement)

            scanner = BleakScanner(detection_callback=on_detection)
            await scanner.start()
            try:
                deadline = self._loop.time() + min(8.0, self.connect_timeout)
                while self._loop.time() < deadline:
                    await asyncio.sleep(0.25)
            finally:
                await scanner.stop()
            device = (
                max(candidates.values(), key=lambda item: item[1].rssi or -999)[0]
                if candidates
                else None
            )
        else:
            device = await BleakScanner.find_device_by_filter(
                match,
                timeout=self.connect_timeout,
            )
        if device is None:
            target = self.address or self.device_name
            raise TimeoutError(f"BLE device not found: {target}")

        client = BleakClient(device, disconnected_callback=self._on_disconnect)
        await client.connect()
        await client.start_notify(self.characteristic_uuid, self._on_notify)
        self._device = device
        self._client = client

    def _on_notify(self, _sender: int, data: bytearray) -> None:
        if data:
            with self._condition:
                self._buffer.extend(data)
                self._condition.notify_all()

    def _on_disconnect(self, _client) -> None:
        with self._condition:
            if not self._closed.is_set() and self._error is None:
                self._error = ConnectionError("HC-04BLE disconnected")
            self._condition.notify_all()

    @property
    def in_waiting(self) -> int:
        with self._condition:
            return len(self._buffer)

    def read(self, size: int = 1) -> bytes:
        deadline = time.monotonic() + 0.02
        with self._condition:
            while not self._buffer and not self._closed.is_set() and self._error is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return b""
                self._condition.wait(remaining)
            if self._error is not None and not self._buffer:
                raise self._error
            count = min(max(0, size), len(self._buffer))
            result = bytes(self._buffer[:count])
            del self._buffer[:count]
            return result

    async def _write(self, data: bytes) -> None:
        if self._client is None or not self._client.is_connected:
            raise ConnectionError("HC-04BLE is not connected")
        try:
            await self._client.write_gatt_char(
                self.characteristic_uuid,
                data,
                response=False,
            )
        except Exception:
            # Some BLE UART modules only accept acknowledged writes.
            await self._client.write_gatt_char(
                self.characteristic_uuid,
                data,
                response=True,
            )

    def write(self, data: bytes) -> int:
        if self._error is not None:
            raise self._error
        if self._closed.is_set():
            raise ConnectionError("HC-04BLE transport is closed")
        future = asyncio.run_coroutine_threadsafe(self._write(bytes(data)), self._loop)
        future.result(timeout=3.0)
        return len(data)

    def close(self) -> None:
        if self._closed.is_set():
            return
        self._closed.set()
        client = self._client
        if client is not None:
            try:
                future = asyncio.run_coroutine_threadsafe(client.disconnect(), self._loop)
                future.result(timeout=2.0)
            except Exception:
                pass
        if self._loop.is_running():
            self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=2.0)
        with self._condition:
            self._condition.notify_all()
