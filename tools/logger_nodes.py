# Log serial keempat node ke node-comX.log selama DURASI detik (default 2100 = 35 menit)
import serial, time, threading, sys
DUR = int(sys.argv[1]) if len(sys.argv) > 1 else 2100
def run(port):
    f = open(f'node-{port.lower()}.log', 'a', encoding='utf-8', buffering=1)
    s = None; buf = b''; end = time.time() + DUR
    while time.time() < end:
        try:
            if s is None: s = serial.Serial(port, 115200, timeout=0.5)
            d = s.read(512)
        except Exception as e:
            f.write(time.strftime('%H:%M:%S ') + f'[logger] port error: {e}\n'); s = None; time.sleep(2); continue
        if d:
            buf += d
            while b'\n' in buf:
                l, buf = buf.split(b'\n', 1)
                f.write(time.strftime('%H:%M:%S ') + l.decode('utf-8', 'replace').rstrip() + '\n')
ths = [threading.Thread(target=run, args=(p,)) for p in ('COM7', 'COM11', 'COM36', 'COM8')]
[t.start() for t in ths]; [t.join() for t in ths]
