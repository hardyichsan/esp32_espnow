# Baca serial COM6 -> tulis ke gateway-com6.log (satu-satunya proses yang memegang port)
import serial, time, sys, os
s = serial.Serial('COM6', 115200, timeout=0.5)
f = open('gateway-com6.log', 'a', encoding='utf-8', buffering=1)
buf = b''
while True:
    try:
        if os.path.exists('gw_cmd.log'):          # kirim perintah serial tanpa membuka ulang port (membuka = reset board)
            cmd = open('gw_cmd.log', encoding='utf-8').read().strip(); os.remove('gw_cmd.log')
            s.write((cmd + '\n').encode())
        d = s.read(512)
    except Exception as e:
        f.write(f'[logger] port error: {e}\n'); time.sleep(1)
        try: s = serial.Serial('COM6', 115200, timeout=0.5)
        except Exception: pass
        continue
    if d:
        buf += d
        while b'\n' in buf:
            l, buf = buf.split(b'\n', 1)
            f.write(time.strftime('%H:%M:%S ') + l.decode('utf-8', 'replace').rstrip() + '\n')
