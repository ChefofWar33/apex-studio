"""Loss-tolerant Studio display frames on a session-local loopback socket."""
import socket
import struct

LEGACY_FRAME=struct.Struct('<Q6di')
FRAME=struct.Struct('<Q6di3d')
SLIP_FRAME=struct.Struct('<Q6di7d')
LATERAL_SLIP_FRAME=struct.Struct('<Q6di11d')


def open_receiver():
    receiver=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:
        receiver.bind(('127.0.0.1',0))
        receiver.setblocking(False)
        return receiver
    except OSError:
        receiver.close()
        raise


def newest_frame(receiver):
    latest=None
    for _ in range(256):
        try:data=receiver.recv(256)
        except OSError:break
        codec=LATERAL_SLIP_FRAME if len(data)==LATERAL_SLIP_FRAME.size else SLIP_FRAME if len(data)==SLIP_FRAME.size else FRAME if len(data)==FRAME.size else LEGACY_FRAME if len(data)==LEGACY_FRAME.size else None
        if codec is not None:
            frame=codec.unpack(data)
            if latest is None or frame[0]>latest[0]:latest=frame
    return latest
