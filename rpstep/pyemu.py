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

UDP_PORT = 10000
UDP_IP   = "127.0.0.1"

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
SEND_REQ_FMT = "<I" + "i" * MAX_STEPGEN + "I"

# int32_t response
SEND_RESP_FMT = "<I"

# int32_t cmd
RECV_REQ_FMT = "<I"

# int32_t response
# int32_t position_feedback[MAX_STEPGEN]
# uint32_t inputs
RECV_RESP_FMT = "<I" + "i" * MAX_STEPGEN + "I"

# =========================
# DEVICE / SERVER SIDE
# =========================
class StepperDeviceUDP(threading.Thread):
    def __init__(self, bind_ip="0.0.0.0", port=UDP_PORT):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind_ip, port))

        self.position = [0] * MAX_STEPGEN
        self.inputs = 1
        self.last_time=time.time()
        self.freqs = [0] * MAX_STEPGEN
        self.idx = 0

        print(f"[DEVICE] Listening on {bind_ip}:{port}")

    def run(self):
        while True:
            data, addr = self.sock.recvfrom(1024)
            cmd = struct.unpack_from("<I", data, 0)[0]
            if cmd == CMD_REQUEST_SEND:
                self.handle_send(data, addr)

            elif cmd == CMD_REQUEST_RECV:
                self.handle_recv(addr)

            else:
                print("[DEVICE] Unknown CMD:", hex(cmd))

    def handle_send(self, data, addr):
        #print(data)
        unpacked = struct.unpack(SEND_REQ_FMT, data)
        _, *self.freqs, outputs = unpacked
        #print(freqs)
        # Fake motion integration
        self.outputs = outputs
        
        # Send ACK
        resp = struct.pack(SEND_RESP_FMT, RESPONSE_ACK)
        self.sock.sendto(resp, addr)

    def handle_recv(self, addr):
        self.idx += 1
        curr_time =time.time()
        secs = curr_time - self.last_time
        for i in range(MAX_STEPGEN):
            self.position[i] += self.freqs[i] * secs
        self.last_time = curr_time
        if self.idx % 100 == 0:
            print("freq ", secs, self.freqs, self.position)

        resp = struct.pack(
            RECV_RESP_FMT,
            RESPONSE_DATA,
            *(map(int, self.position)),
            self.inputs
        )
        self.inputs ^= 8
        #print("self.inputs ", self.inputs)
        self.sock.sendto(resp, addr)

# =========================
# RT CLIENT SIDE
# =========================
class RTClient:
    def __init__(self, ip=UDP_IP, port=UDP_PORT):
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.2)

    def rt_send(self, frequencies, outputs):
        pkt = struct.pack(
            SEND_REQ_FMT,
            CMD_REQUEST_SEND,
            *frequencies,
            outputs
        )
        self.sock.sendto(pkt, self.addr)
        return self._try_recv(SEND_RESP_FMT)

    def rt_recv(self):
        pkt = struct.pack(RECV_REQ_FMT, CMD_REQUEST_RECV)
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
    device = StepperDeviceUDP()
    device.start()

    time.sleep(0.1)

    # RT-side client
    #client = RTClient()

    #freqs = [1000, 2000, 3000, 0, 0, 0, 0, 0]
    #outputs = 0b10101

    while 1:
        pass
        #resp, = client.rt_send(freqs, outputs)
        #print("[RT] SEND response:", hex(resp))

        #resp, *pos, inputs = client.rt_recv()
        #print("[RT] RECV response:", hex(resp))
        #rint("[RT] Positions:", pos)
        #print("[RT] Outputs:", bin(device.outputs))

        #time.sleep(0.5)
    
