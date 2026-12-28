import sys
from unittest import TestCase, main
from unittest.mock import patch
import lamp

class LampTest(TestCase):
    def run_lamp(self, *args):
        with patch.object(sys, "argv", ["lamp", *args]), \
             patch.object(lamp.os, "open", return_value=15), \
             patch.object(lamp.os, "close"), patch.object(lamp.fcntl, "flock"), \
             patch.object(lamp.signal, "signal"), patch.object(lamp.time, "sleep"), \
             patch.object(lamp.os, "write", side_effect=lambda fd, frame: len(frame)) as write:
            lamp.main()
            return [call.args[1] for call in write.call_args_list]

    def test_grb(self):
        self.assertEqual(self.run_lamp("112233", "-b", "100", "-n", "2"),
                         [bytes.fromhex("221133221133")])

    def test_cycle(self):
        self.assertEqual(self.run_lamp("test", "-n", "1"),
                         [bytes(v) for v in [(0,13,0), (13,0,0), (0,0,13), (8,13,3), (0,0,0)]])

    def test_off(self):
        self.assertEqual(self.run_lamp("off"), [bytes(105)])

    def test_timed(self):
        self.assertEqual(self.run_lamp("blue", "-n", "1", "-t", "2"),
                         [bytes([0,0,13]), bytes(3)])

    def test_partial(self):
        with patch.object(lamp.os, "write", return_value=2), self.assertRaises(OSError):
            lamp.send(15, bytes(3))

if __name__ == "__main__":
    main()
