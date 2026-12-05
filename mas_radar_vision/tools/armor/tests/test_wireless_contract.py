"""检查 B 机业务解码与 A 机无线补点使用相同的重装字段。"""

from pathlib import Path
import struct
import sys
import unittest

from radar.core.types import RadioSnapshot, RefereeRx
from radar.core.world_state import WorldState

# B 机有独立运行环境，协议编解码模块可直接在本机验证。
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'mas_radar_wireless'))
from rmuc.coder import BusinessDecoder, SerialFrame


class WirelessContractTests(unittest.TestCase):
    def test_heavy_position_reaches_world_state(self):
        payload = struct.pack('<12h', 120, 340, 0, 0, 130, 350, 0, 0, 0, 0, 0, 0)
        packet = BusinessDecoder.decode(SerialFrame(0x0A01, payload, 0, b''))
        self.assertEqual(packet['positions']['Heavy'], {'x': 120, 'y': 340})
        radio = RadioSnapshot(
            ok=True, link_alive=True,
            packets={'0x0A01': packet}, received_at={'0x0A01': 10.0},
        )
        world = WorldState('B').snapshot(radio, RefereeRx(), now=10.1)
        self.assertEqual(world.positions['R1'], (120, 340))
        self.assertEqual(world.positions['R3'], (130, 350))


if __name__ == '__main__':
    unittest.main()
