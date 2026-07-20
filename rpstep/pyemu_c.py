#!/usr/bin/env python3
import socket
import struct
import threading
import time

# =========================
# CONFIG (MUST MATCH C)
# =========================
MAX_STEPGEN  = 4
MAX_OUTPUTS  = 4
MAX_INPUTS   = 4

UDP_PORT = 5000
UDP_IP   = "10.10.10.11"

# =========================
# PROTOCOL CONSTANTS
# =========================
CMD_REQUEST_SEND = 0xfa0001fa
CMD_REQUEST_RECV = 0xfa0002fa

RESPONSE_DATA  = 0xaf0001af
RESPONSE_ACK   = 0xaf0002af
RESPONSE_ESTOP = 0xaf0003af

# =========================
# STRUCT FORMATS
# =========================
# int32_t cmd
# int32_t frequency[MAX_STEPGEN]
# uint32_t outputs
SEND_REQ_FMT = "<II" + "i" * MAX_STEPGEN + "I"

# int32_t response
SEND_RESP_FMT = "<I"

# int32_t cmd
RECV_REQ_FMT = "<II"

# int32_t response
# int32_t position_feedback[MAX_STEPGEN]
# uint32_t inputs
RECV_RESP_FMT = "<I" + "i" * MAX_STEPGEN + "I"


# =========================
# RT CLIENT SIDE
# =========================
class RTClient:
    def __init__(self, ip=UDP_IP, port=UDP_PORT):
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.2)

    def rt_send(self, frequencies, outputs):
        seq = 123
        pkt = struct.pack(
            SEND_REQ_FMT,
            CMD_REQUEST_SEND,
            seq,
            *frequencies,
            0
        )
        self.sock.sendto(pkt, self.addr)
        return self._try_recv(SEND_RESP_FMT)

    def rt_recv(self):
        seq = 123
        pkt = struct.pack(RECV_REQ_FMT, CMD_REQUEST_RECV, seq)
        self.sock.sendto(pkt, self.addr)
        return self._try_recv(RECV_RESP_FMT)

    def _try_recv(self, fmt):
        t_start = time.time()
        accumulated_errors = 0

        while True:
            try:
                data, _ = self.sock.recvfrom(1024)
                return struct.unpack(fmt, data)
            except socket.timeout:
                accumulated_errors += 1
                if time.time() - t_start > 0.2:
                    raise TimeoutError("UDP communication failing")

# =========================
# DEMO / TEST
# =========================
if __name__ == "__main__":
    # Start simulated device

    time.sleep(0.1)

    # RT-side client
    client = RTClient()

    freqs = [1000, 2000, 3000, 0]#, 0, 0, 0, 0]
    outputs = 0b10101

    while 1:
        pass
        resp, = client.rt_send(freqs, outputs)
        print("[RT] SEND response:", hex(resp))

        resp, *pos, inputs = client.rt_recv()
        print("[RT] RECV response:", hex(resp))
        print("[RT] Positions:", pos)
        print("[RT] Inputs:", inputs)

        #time.sleep(0.5)
        break
    
