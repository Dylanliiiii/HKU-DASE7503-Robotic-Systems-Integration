import os
import pty
import unittest
from dase7503_chassis_bridge.serial_transport import SerialTransport


class SerialTests(unittest.TestCase):
    def setUp(self):
        self.master,self.slave=pty.openpty();self.path=os.ttyname(self.slave)
        self.transport=SerialTransport(self.path)

    def tearDown(self):
        self.transport.close()
        if self.master is not None:os.close(self.master)
        os.close(self.slave)

    def test_fragmented_uart_frames_and_complete_transmit(self):
        os.write(self.master,b'STATE mv=7400')
        import time
        time.sleep(.01)
        self.assertEqual(self.transport.read_lines(),[])
        os.write(self.master,b' active=0\nID\n');time.sleep(.01)
        self.assertEqual(self.transport.read_lines(),['STATE mv=7400 active=0','ID'])
        self.transport.send('V 60 0 0')
        self.assertEqual(os.read(self.master,100),b'V 60 0 0\n')

    def test_port_is_exclusive(self):
        with self.assertRaises(OSError):SerialTransport(self.path)

    def test_unplug_detected(self):
        os.close(self.master);self.master=None
        with self.assertRaises(OSError):self.transport.read_lines()


if __name__=='__main__':unittest.main()
