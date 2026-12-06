#!/usr/bin/env python3
"""pp_send.py - send Pat Pat commands from a laptop joined to the PatPat-Satellite Wi-Fi.

Uses: (1) test the satellite before the remote is built,
      (2) base for a gesture bridge: call send(CMD_...) from whatever receives
          Neural Band / hand-tracking events.

    python3 pp_send.py            interactive: l r a d s, rate <cdps>, q
    python3 pp_send.py --bench    send 1000 heartbeats, report loss and RTT

Note: the satellite only obeys one controller session at a time. Turn the
handheld remote off (and wait 2 s) before using this, or you'll see NOT_OWNER.
"""
import random, socket, struct, sys, threading, time

SAT = ("192.168.4.1", 5000)
TLM_PORT = 5001
CMD = dict(STOP=0, LEFT=1, RIGHT=2, AUTO=3, DANCE=4, SET_RATE=5, HEARTBEAT=6)
MODES = ["IDLE", "MANUAL", "AUTO", "DANCE", "NUDGE", "SAFE"]
RESULTS = ["OK", "BAD_LEN", "BAD_MAGIC", "BAD_VERSION", "BAD_CRC", "BAD_CMD",
           "BAD_VALUE", "STALE_SEQ", "NOT_OWNER", "SAFE_MODE"]

def crc16(data: bytes) -> int:            # CRC-16/CCITT-FALSE, same as protocol.c
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def encode(cmd: int, session: int, seq: int, value: int = 0) -> bytes:
    body = struct.pack(">BBBBIIh", 0x50, 0x50, 1, cmd, session, seq, value)
    return body + struct.pack(">H", crc16(body))

def decode_tlm(pkt: bytes):
    if len(pkt) != 18 or pkt[:2] != b"PT" or struct.unpack(">H", pkt[16:])[0] != crc16(pkt[:16]):
        return None
    _, _, ver, mode, session, ack, rate, flags, result = struct.unpack(">BBBBIIhBB", pkt[:16])
    return dict(mode=mode, session=session, ack=ack, rate=rate, flags=flags, result=result)

class Link:
    def __init__(self):
        self.session = random.getrandbits(32) or 1
        self.seq = 0
        self.sent = {}
        self.rtts = []
        self.last = None
        self.lock = threading.Lock()
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("", TLM_PORT))
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()

    def send(self, cmd: int, value: int = 0):
        with self.lock:
            self.seq += 1
            self.sent[self.seq] = time.perf_counter()
            self.tx.sendto(encode(cmd, self.session, self.seq, value), SAT)
            return self.seq

    def _rx_loop(self):
        while True:
            t = decode_tlm(self.rx.recv(64))
            if not t:
                continue
            sent = self.sent.pop(t["ack"], None)
            if sent and t["result"] == 0:
                self.rtts.append((time.perf_counter() - sent) * 1000)
            if t["result"] != 0:
                print(f"  satellite rejected seq {t['ack']}: {RESULTS[t['result']]}")
            prev = self.last
            if prev is None or (prev["mode"], prev["rate"]) != (t["mode"], t["rate"]):
                # print every change as it happens (e.g. each dance step, then IDLE)
                print(f"  [sat] mode={MODES[t['mode']]:<6} rate={t['rate']:>5}"
                      f"  {'<- you own it' if t['session'] == self.session else 'owned by ANOTHER remote'}")
            if t["flags"] & 0x04 and not (prev and prev["flags"] & 0x04):
                print("  [sat] being patted!")
            self.last = t

    def _heartbeat(self):                 # keeps link_ok true on the satellite
        while True:
            self.send(CMD["HEARTBEAT"])
            time.sleep(0.05)

def bench(link: Link, n=1000):
    link.rtts.clear()
    for _ in range(n):
        link.send(CMD["HEARTBEAT"])
        time.sleep(0.02)
    time.sleep(0.5)
    r = sorted(link.rtts)
    if not r:
        print("no ACKs: are you on the PatPat-Satellite Wi-Fi?"); return
    print(f"sent {n}, acked {len(r)} -> loss {100*(n-len(r))/n:.2f}%  (bench packets only)")
    print(f"RTT ms: mean {sum(r)/len(r):.1f}  median {r[len(r)//2]:.1f}  "
          f"p95 {r[int(len(r)*0.95)-1]:.1f}  max {r[-1]:.1f}")

def main():
    link = Link()
    print(f"session {link.session:08x} -> {SAT[0]}:{SAT[1]}")
    if "--bench" in sys.argv:
        bench(link); return
    keys = dict(l="LEFT", r="RIGHT", a="AUTO", d="DANCE", s="STOP")
    print("commands: l=left r=right a=auto d=dance s=stop | rate <centi-deg/s> | q")
    while True:
        line = input("> ").strip().lower()
        if line == "q":
            link.send(CMD["STOP"]); break
        if line in keys:
            link.send(CMD[keys[line]])
        elif line.startswith("rate"):
            v = int(line.split()[1])
            for _ in range(20):           # 1 s of manual control, then it times out
                link.send(CMD["SET_RATE"], v); time.sleep(0.05)

if __name__ == "__main__":
    main()
