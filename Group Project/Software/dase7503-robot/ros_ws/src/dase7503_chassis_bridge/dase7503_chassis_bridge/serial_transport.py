"""Exclusive nonblocking 115200 UART, compatible with the handed-off CP2102 bridge."""
import fcntl
import glob
import os
import select
import termios
import tty


def find_port():
    ports={os.path.realpath(p) for p in glob.glob('/dev/serial/by-id/*')
           if 'cp210' in p.lower() or 'silicon_labs' in p.lower()}
    if not ports:ports=set(glob.glob('/dev/ttyUSB*'))
    if len(ports)!=1:raise OSError(f'Expected one chassis UART, found {sorted(ports)}; specify port explicitly')
    return ports.pop()


class SerialTransport:
    def __init__(self,path):
        self.fd=None;self.exclusive=False;self.buffer=bytearray()
        self.fd=os.open(path,os.O_RDWR|os.O_NONBLOCK|os.O_NOCTTY)
        try:
            fcntl.flock(self.fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            fcntl.ioctl(self.fd,termios.TIOCEXCL);self.exclusive=True
            tty.setraw(self.fd)
            attr=termios.tcgetattr(self.fd)
            attr[2]=(attr[2]|termios.CLOCAL|termios.CREAD)&~(termios.CRTSCTS|termios.HUPCL)
            attr[4]=attr[5]=termios.B115200
            termios.tcsetattr(self.fd,termios.TCSANOW,attr)
            termios.tcflush(self.fd,termios.TCIFLUSH)
        except BaseException:
            self.close();raise

    def send(self,line):
        packet=(line+'\n').encode('ascii')
        if os.write(self.fd,packet)!=len(packet):raise OSError('Incomplete serial write')

    def read_lines(self):
        if not select.select([self.fd],[],[],0)[0]:return []
        data=os.read(self.fd,8192)
        if not data:raise OSError('Chassis UART disconnected')
        self.buffer.extend(data)
        if len(self.buffer)>16384:raise OSError('Serial receive buffer exceeded')
        rows=self.buffer.split(b'\n');self.buffer=bytearray(rows.pop())
        if len(rows)>64:raise OSError('Unexpected UART message flood')
        return [row.decode('ascii',errors='strict').strip() for row in rows]

    def close(self):
        if self.fd is None:return
        try:
            if self.exclusive:
                try:fcntl.ioctl(self.fd,termios.TIOCNXCL)
                except OSError:pass
        finally:
            os.close(self.fd);self.fd=None
