import asyncio
import sys
import types
import unittest
from unittest import mock


try:
    import bleak  # noqa: F401
except ModuleNotFoundError:
    bleak_module = types.ModuleType("bleak")
    bleak_module.BleakClient = object
    bleak_module.BleakScanner = object
    sys.modules["bleak"] = bleak_module


from orphe_insole import (  # noqa: E402
    ACQUISITION_MODE_REALTIME,
    CHARACTERISTIC_DEVICE_INFORMATION_UUID,
    CHARACTERISTIC_SENSOR_VALUES_UUID,
    REQUEST_CONTROL_HEADER,
    REQUEST_RESPONSE_HEADER,
    REQUEST_SENSOR_DATA_HEADER,
    REQUEST_SUB_CURRENT_SERIAL,
    REQUEST_SUB_GET_DATA,
    Orphe,
    Range,
    SensorValuesData,
)


def make_device_information():
    data = bytearray(20)
    data[8] = 0
    data[9] = 0
    data[18] = 1
    return data


def make_200hz_packet(header, serial_number=10):
    data = bytearray(104)
    data[0] = header
    data[1:3] = serial_number.to_bytes(2, "big")
    data[3:8] = bytes([12, 34, 56, 0, 100])
    return data


class CallbackOwner:
    def __init__(self):
        self.acc_values = []
        self.got_acc_callback = self.acc_values.append


class FakeBleClient:
    def __init__(self):
        self.is_connected = True
        self.writes = []
        self.notify_callback = None
        self.stopped_notify = []

    async def read_gatt_char(self, uuid):
        self.last_read_uuid = uuid
        return make_device_information()

    async def write_gatt_char(self, uuid, data):
        self.writes.append((uuid, bytes(data)))

    async def start_notify(self, uuid, callback):
        self.notify_uuid = uuid
        self.notify_callback = callback

    async def stop_notify(self, uuid):
        self.stopped_notify.append(uuid)

    async def disconnect(self):
        self.is_connected = False


class RequestFakeBleClient(FakeBleClient):
    def __init__(
        self,
        orphe,
        current_serial=12,
        accumulated_count=3,
        drop_once=None,
    ):
        super().__init__()
        self.orphe = orphe
        self.current_serial = current_serial
        self.accumulated_count = accumulated_count
        self.drop_once = set(drop_once or [])

    async def write_gatt_char(self, uuid, data):
        await super().write_gatt_char(uuid, data)
        if uuid != CHARACTERISTIC_DEVICE_INFORMATION_UUID or len(data) < 2:
            return
        if data[0] != REQUEST_CONTROL_HEADER:
            return
        if data[1] == REQUEST_SUB_CURRENT_SERIAL:
            response = bytearray(
                [
                    REQUEST_RESPONSE_HEADER,
                    REQUEST_SUB_CURRENT_SERIAL,
                    self.current_serial >> 8,
                    self.current_serial & 0xFF,
                    0,
                    self.accumulated_count >> 8,
                    self.accumulated_count & 0xFF,
                ]
            )
            await self.orphe.sensor_values_notification_handler(None, response)
        elif data[1] == REQUEST_SUB_GET_DATA:
            for index in range(30):
                offset = 2 + index * 4
                start = int.from_bytes(data[offset:offset + 2], "big")
                count = int.from_bytes(data[offset + 2:offset + 4], "big")
                if count == 0:
                    continue
                for serial_offset in range(count):
                    serial_number = (start + serial_offset) % 65536
                    if serial_number in self.drop_once:
                        self.drop_once.remove(serial_number)
                        continue
                    packet = make_200hz_packet(
                        REQUEST_SENSOR_DATA_HEADER,
                        serial_number,
                    )
                    await self.orphe.sensor_values_notification_handler(
                        None, packet
                    )


class ControlFakeBleClient(FakeBleClient):
    def __init__(self, orphe):
        super().__init__()
        self.orphe = orphe

    async def write_gatt_char(self, uuid, data):
        await super().write_gatt_char(uuid, data)
        if (
            uuid == CHARACTERISTIC_DEVICE_INFORMATION_UUID
            and len(data) == 2
            and data[0] == REQUEST_CONTROL_HEADER
        ):
            await self.orphe.sensor_values_notification_handler(
                None,
                bytearray([REQUEST_RESPONSE_HEADER, data[1]]),
            )


class ConstructorTest(unittest.TestCase):
    def test_defaults(self):
        orphe = Orphe()
        self.assertEqual("request", orphe.acquisition_mode)
        self.assertEqual(100, orphe.sampling_rate)

    def test_all_supported_options(self):
        for acquisition_mode in ("request", "realtime"):
            for sampling_rate in (100, 200):
                orphe = Orphe(acquisition_mode, sampling_rate)
                self.assertEqual(acquisition_mode, orphe.acquisition_mode)
                self.assertEqual(sampling_rate, orphe.sampling_rate)

    def test_invalid_options(self):
        with self.assertRaises(ValueError):
            Orphe("invalid", 100)
        with self.assertRaises(ValueError):
            Orphe("request", 50)


class PacketTest(unittest.TestCase):
    def test_request_packet_is_fixed_length_and_padded_to_30_ranges(self):
        packet = Orphe._build_request_packet([(0x1234, 0x0003)])
        self.assertEqual(122, len(packet))
        self.assertEqual(
            bytes([0x0B, 0x02, 0x12, 0x34, 0x00, 0x03]),
            bytes(packet[:6]),
        )
        self.assertEqual(bytes(116), bytes(packet[6:]))

    def test_request_packet_rejects_more_than_30_ranges(self):
        with self.assertRaises(ValueError):
            Orphe._build_request_packet([(index, 1) for index in range(31)])

    def test_serial_distance_wraps_at_uint16(self):
        self.assertEqual(3, Orphe._serial_distance(65534, 1))

    def test_request_100hz_downsamples_200hz_packet(self):
        owner = CallbackOwner()
        sensor_range = Range()
        SensorValuesData(
            owner,
            make_200hz_packet(REQUEST_SENSOR_DATA_HEADER),
            sensor_range,
            sampling_rate=100,
        )
        self.assertEqual(2, len(owner.acc_values))
        timestamps = [value.timestamp for value in owner.acc_values]
        self.assertEqual([0, 10], [value - timestamps[0] for value in timestamps])

    def test_request_200hz_delivers_all_samples(self):
        owner = CallbackOwner()
        sensor_range = Range()
        SensorValuesData(
            owner,
            make_200hz_packet(REQUEST_SENSOR_DATA_HEADER),
            sensor_range,
            sampling_rate=200,
        )
        self.assertEqual(4, len(owner.acc_values))
        timestamps = [value.timestamp for value in owner.acc_values]
        self.assertEqual(
            [0, 5, 10, 15],
            [value - timestamps[0] for value in timestamps],
        )


class AcquisitionTest(unittest.IsolatedAsyncioTestCase):
    async def test_realtime_start_selects_100hz_command(self):
        orphe = Orphe(ACQUISITION_MODE_REALTIME, 100)
        client = FakeBleClient()
        orphe.client = client

        await orphe.start_sensor_values_notification()

        self.assertEqual(CHARACTERISTIC_SENSOR_VALUES_UUID, client.notify_uuid)
        self.assertIn(
            (CHARACTERISTIC_DEVICE_INFORMATION_UUID, bytes([0x0D, 0x04])),
            client.writes,
        )
        await orphe.stop_sensor_values_notification()

    async def test_realtime_start_selects_200hz_command(self):
        orphe = Orphe(ACQUISITION_MODE_REALTIME, 200)
        client = FakeBleClient()
        orphe.client = client

        await orphe.start_sensor_values_notification()

        self.assertIn(
            (CHARACTERISTIC_DEVICE_INFORMATION_UUID, bytes([0x0D, 0x03])),
            client.writes,
        )
        await orphe.stop_sensor_values_notification()

    async def test_legacy_streaming_mode_selects_realtime(self):
        orphe = Orphe()
        client = FakeBleClient()
        orphe.client = client

        await orphe.set_data_streaming_mode(4)

        self.assertEqual("realtime", orphe.acquisition_mode)
        self.assertEqual(100, orphe.sampling_rate)

    async def test_request_poll_delivers_requested_packets(self):
        orphe = Orphe("request", 100)
        orphe.device_information = type(
            "DeviceInformationStub",
            (),
            {"range": Range()},
        )()
        received = []
        orphe.set_got_acc_callback(received.append)
        client = RequestFakeBleClient(orphe)
        orphe.client = client

        collected = await orphe._poll_request_once()

        self.assertTrue(collected)
        self.assertEqual(6, len(received))
        request_writes = [
            data
            for uuid, data in client.writes
            if uuid == CHARACTERISTIC_DEVICE_INFORMATION_UUID
            and data[:2] == bytes([0x0B, 0x02])
        ]
        self.assertEqual(1, len(request_writes))
        self.assertEqual(122, len(request_writes[0]))

    async def test_request_prepare_stops_clears_and_starts_monitor(self):
        orphe = Orphe("request", 100)
        client = ControlFakeBleClient(orphe)
        orphe.client = client

        with mock.patch(
            "orphe_insole.asyncio.sleep",
            new=mock.AsyncMock(),
        ):
            await orphe._prepare_request_collection()

        commands = [data for _uuid, data in client.writes]
        self.assertEqual(
            [bytes([0x0B, 0x06]), bytes([0x0B, 0x03]), bytes([0x0B, 0x04])],
            commands,
        )

    async def test_request_notification_is_queued_not_delivered_directly(self):
        orphe = Orphe("request", 100)
        orphe.client = FakeBleClient()
        packet = make_200hz_packet(REQUEST_SENSOR_DATA_HEADER)

        await orphe.sensor_values_notification_handler(None, packet)

        queued = orphe._request_queue.get_nowait()
        self.assertEqual(bytes(packet), queued)

    async def test_request_retries_ble_loss_on_next_poll(self):
        orphe = Orphe("request", 100)
        orphe.device_information = type(
            "DeviceInformationStub",
            (),
            {"range": Range()},
        )()
        received = []
        orphe.set_got_acc_callback(received.append)
        client = RequestFakeBleClient(orphe, drop_once={11})
        orphe.client = client

        with mock.patch(
            "orphe_insole.REQUEST_ONE_SHOT_TIMEOUT_SEC",
            0.01,
        ):
            await orphe._poll_request_once()
        self.assertEqual([(11, 1)], orphe._request_carry_over)

        client.current_serial = 13
        client.accumulated_count = 4
        await orphe._poll_request_once()

        self.assertEqual([], orphe._request_carry_over)
        received_serials = {value.serial_number for value in received}
        self.assertEqual({10, 11, 12, 13}, received_serials)

    async def test_request_poll_handles_serial_wraparound(self):
        orphe = Orphe("request", 100)
        orphe.device_information = type(
            "DeviceInformationStub",
            (),
            {"range": Range()},
        )()
        received = []
        orphe.set_got_acc_callback(received.append)
        client = RequestFakeBleClient(
            orphe,
            current_serial=1,
            accumulated_count=3,
        )
        orphe.client = client

        await orphe._poll_request_once()

        self.assertEqual(1, orphe._request_last_serial)
        self.assertEqual(
            {65535, 0, 1},
            {value.serial_number for value in received},
        )

    async def test_disconnect_cancels_request_task_after_physical_disconnect(self):
        orphe = Orphe("request", 100)
        client = FakeBleClient()
        client.is_connected = False
        orphe.client = client
        orphe._sensor_notification_started = True
        orphe._request_running = True
        orphe._request_task = asyncio.create_task(asyncio.sleep(60))

        await orphe.disconnect()

        self.assertIsNone(orphe._request_task)
        self.assertFalse(orphe._request_running)
        self.assertFalse(orphe._sensor_notification_started)


if __name__ == "__main__":
    unittest.main()
